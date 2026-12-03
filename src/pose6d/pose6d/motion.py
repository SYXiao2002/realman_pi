"""Server-owned suction motion. Robot operations are supplied by a ROS port.

Only successful Action completion AND a fresh, settled TCP readback commit x.
The task lease spans preparation and all jogs. Unknown outcomes retain the lease
until the driver confirms it can be released; no command is automatically retried.
"""

import math
import threading
import time
import uuid

import numpy as np

from .geometry import configured_transform, rigid, suction_pose
from .jog import JogSession


def positive(config, key):
    value = config.get(key)
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"configure a positive {key}")
    return float(value)


def _known_ik_failure(ik):
    if not isinstance(ik, dict) or ik.get("checked") is not True or ik.get("reachable") is not False:
        return None
    if ik.get("reason") == "ALL_SOLUTIONS_OUT_OF_JOINT_LIMITS":
        return "all SDK IK branches exceed the configured joint limits"
    return "the SDK reports no joint-limit-valid IK branch"


def validate_config(config, suction):
    if config.get("enabled") is not True:
        raise ValueError("suction motion is disabled in pose6d_bridge.yaml")
    if not isinstance(config.get("tool_name"), str) or not config["tool_name"]:
        raise ValueError("configure the controller suction tool_name")
    configured_transform(config.get("T_contact_tcp"))
    lo, hi = config.get("min_distance_m"), config.get("max_distance_m")
    contact_offset = config.get("contact_offset_m", 0.0)
    prepare_distance = config.get("prepare_distance_m")
    if (type(lo) not in (int, float) or type(hi) not in (int, float)
            or not math.isfinite(lo) or not math.isfinite(hi) or not lo < 0
            or type(prepare_distance) not in (int, float) or not math.isfinite(prepare_distance)
            or not 0 < prepare_distance <= hi):
        raise ValueError("configure signed min_distance_m < 0 and max_distance_m >= prepare_distance_m")
    if (type(contact_offset) not in (int, float) or not math.isfinite(contact_offset)
            or not 0 <= contact_offset <= -lo):
        raise ValueError("configure contact_offset_m between 0 and -min_distance_m")
    for key in ("max_step_m", "timeout_sec", "position_tolerance_m", "angular_tolerance_rad",
                "cartesian_sample_step_m", "angular_sample_step_rad",
                "collision_margin_m",
                "lease_ttl_sec", "service_timeout_sec"):
        positive(config, key)
    if "read_service_timeout_sec" in config:
        positive(config, "read_service_timeout_sec")
    if "lift_position_tolerance_m" in config:
        positive(config, "lift_position_tolerance_m")
    for key in ("velocity_percent", "prepare_velocity_percent", "approach_velocity_percent",
                "contact_velocity_percent", "lift_velocity_percent",
                "home_velocity_percent", "place_velocity_percent", "return_velocity_percent"):
        if type(config.get(key)) is not int or not 1 <= config[key] <= 100:
            raise ValueError(f"configure {key} in 1..100")
    approach_blend = config.get("approach_blend_radius_percent", 100)
    if type(approach_blend) is not int or not 0 <= approach_blend <= 100:
        raise ValueError("configure approach_blend_radius_percent in 0..100")
    second_prepare = config.get("second_prepare_distance_m")
    if (type(second_prepare) not in (int, float) or not math.isfinite(second_prepare)
            or not 0 <= second_prepare < prepare_distance):
        raise ValueError("configure second_prepare_distance_m between zero and prepare_distance_m")
    lift_height = positive(config, "lift_height_m")
    minimum_lift_height = positive(config, "minimum_lift_height_m")
    if minimum_lift_height > lift_height:
        raise ValueError("configure minimum_lift_height_m no greater than lift_height_m")
    blend_radius = config.get("home_place_blend_radius_percent")
    if type(blend_radius) is not int or not 0 <= blend_radius <= 100:
        raise ValueError("configure home_place_blend_radius_percent in 0..100")
    via_joints = config.get("home_place_via_joint_degrees")
    if via_joints is not None:
        via = np.asarray(via_joints, dtype=float)
        if via.shape != (6,) or not np.isfinite(via).all():
            raise ValueError("configure home_place_via_joint_degrees as null or six finite joint angles")
        via_blend = config.get("home_place_via_blend_radius_percent")
        if type(via_blend) is not int or not 0 <= via_blend <= 100:
            raise ValueError("configure home_place_via_blend_radius_percent in 0..100")
    lift_blend_radius = config.get("lift_home_blend_radius_percent")
    if type(lift_blend_radius) is not int or not 0 <= lift_blend_radius <= 100:
        raise ValueError("configure lift_home_blend_radius_percent in 0..100")
    joint_tolerance = config.get("joint_tolerance_deg", .25)
    if (type(joint_tolerance) not in (int, float) or not math.isfinite(joint_tolerance)
            or joint_tolerance <= 0):
        raise ValueError("configure a positive joint_tolerance_deg")
    vacuum_timeout = config.get("vacuum_confirm_timeout_sec", 1.5)
    if (type(vacuum_timeout) not in (int, float) or not math.isfinite(vacuum_timeout)
            or vacuum_timeout <= 0):
        raise ValueError("configure a positive vacuum_confirm_timeout_sec")
    bounds = np.asarray(config.get("workspace_m"), dtype=float)
    if bounds.shape != (2, 3) or not np.isfinite(bounds).all() or not np.all(bounds[0] < bounds[1]):
        raise ValueError("configure measured workspace_m bounds")
    place = np.asarray(config.get("place_joint_degrees"), dtype=float)
    if place.shape != (6,) or not np.isfinite(place).all():
        raise ValueError("configure six finite place_joint_degrees")
    if config.get("home_joint_degrees") is not None:
        home = np.asarray(config["home_joint_degrees"], dtype=float)
        if home.shape != (6,) or not np.isfinite(home).all():
            raise ValueError("configure home_joint_degrees as null or six finite joint angles")
    for key in ("cup_diameter_m", "body_radius_m", "body_length_m"):
        positive(suction, key)
    if suction["body_radius_m"] < suction["cup_diameter_m"] / 2:
        raise ValueError("body cylinder must enclose the suction cup")
    if config.get("allow_partial_scene") is not True:
        raise ValueError("no path collision detection requires explicit scene review configuration")


class MotionController:
    def __init__(self, port, config, suction, *, clock=time.monotonic):
        self.port, self.config, self.suction, self.clock = port, config, suction, clock
        self.lock = threading.RLock()
        self.inflight = threading.Lock()
        self.cancel = threading.Event()
        self.cancel_reason = ""
        self.review = None
        self.session = None
        self.renew_at = 0
        self.reason = "select and review a pose"
        self.interrupted_session = None

    def load(self, owner, observation, grasps, result_id):
        with self.lock:
            if self.session is not None:
                raise ValueError("close the existing motion session before replacing a result")
            context = None
            if self.config.get("enabled") is True:
                try:
                    validate_config(self.config, self.suction)
                    context = self.port.context()
                except Exception:
                    # Inference and visualization remain available when motion
                    # parameters or live controller state are incomplete.
                    context = None
            self.review = (owner, observation, grasps, result_id, context)
            self.reason = "review pose and warnings before preparation"
        return self.readiness()

    def invalidate_review(self, owner):
        with self.lock:
            if self.session is not None:
                raise ValueError("close the active motion session before replacing a review")
            if self.review is not None and self.review[0] != owner:
                raise ValueError("pose review belongs to a different client")
            self.review = None
            self.reason = "select and review a pose"

    def select_tool(self, owner, tool_name, allowed_tool_names):
        if not self.inflight.acquire(False):
            raise ValueError("motion busy; tool selection refused")
        try:
            with self.lock:
                if self.session is not None:
                    raise ValueError("close the active motion session before changing tools")
                if not isinstance(owner, str) or not owner:
                    raise ValueError("client identity is required")
                if tool_name not in allowed_tool_names:
                    raise ValueError("tool is not available in this arm's coordinate profile")
                if self.review is not None and self.review[0] != owner:
                    raise ValueError("pose review belongs to a different client")
                self.review = None
                self.reason = f"selecting controller tool {tool_name}"
            result = self.port.select_tool(tool_name)
            with self.lock:
                self.reason = f"controller tool {tool_name} verified; capture a new frame"
            return {"type": "pose6d_tool_selected", "tool_name": tool_name, **result,
                    "message": self.reason}
        finally:
            self.inflight.release()

    def readiness(self):
        try:
            validate_config(self.config, self.suction)
            if self.review is None:
                raise ValueError("a current pose result is required")
            _, obs, _, _, frozen_context = self.review
            if obs.get("T_base_camera") is None:
                raise ValueError("capture-time hand-eye transform is unavailable")
            if self.port.context() != frozen_context:
                raise ValueError("robot coordinate/tool context changed; capture and infer again")
            return True, self.reason
        except Exception as exc:
            return False, str(exc)

    def _owned(self, owner, session_id):
        if (self.session is None or self.session["owner"] != owner
                or self.session["id"] != session_id):
            raise ValueError("motion session identity mismatch")
        return self.session

    def status(self):
        with self.lock:
            session = self.session
            jog = session["jog"] if session else None
            return {"type": "pose6d_motion", "session_id": session["id"] if session else "",
                    "state": jog.state if jog else "review", "busy": self.inflight.locked(),
                    "confirmed_mm": jog.confirmed_m * 1000 if jog and jog.confirmed_m is not None else None,
                    "pending_mm": jog.pending_m * 1000 if jog and jog.pending_m is not None else None,
                    "auto_suction_ready": bool(jog and jog.state == "ready" and math.isclose(
                        jog.confirmed_m, self.config.get("prepare_distance_m", math.nan),
                        rel_tol=0, abs_tol=1e-9)),
                    "lease_retained": bool(session and session.get("token")) or bool(
                        getattr(self.port, "lease_uncertain", lambda: False)()),
                    "tool_power": session.get("tool_power") if session else None,
                    "cancel_reason": self.cancel_reason,
                    "message": self.reason}

    def automatic_timing_snapshot(self):
        """Return completed automatic-suction phase durations for the active session."""
        with self.lock:
            if self.session is None:
                return {}
            return dict(self.session.get("automatic_timings_ms") or {})

    def prepare(self, command, feedback, *, automatic=False):
        if not self.inflight.acquire(False):
            raise ValueError("motion busy; commands are not queued")
        created_id = None
        try:
            with self.lock:
                if self.session is not None:
                    raise ValueError("close the existing motion session first")
                ready, reason = self.readiness()
                if not ready:
                    raise ValueError(reason)
                owner, obs, grasps, result_id, frozen_context = self.review
                if (command["client_id"] != owner or command["observation_id"] != obs["observation_id"]
                        or command["result_id"] != result_id):
                    raise ValueError("current observation and result are required")
                screening = obs["result"].get("screening", {})
                if not automatic:
                    if command.get("review_confirmed") is not True:
                        raise ValueError("explicit scene/pose review is required")
                    if screening.get("status") != "pass_screening" and command.get("warning_confirmed") is not True:
                        raise ValueError("pose screening warning requires explicit review confirmation")
                grasp = next((g for g in grasps if g["grasp_id"] == command["grasp_id"]), None)
                if grasp is None or grasp.get("status") == "deprecated":
                    raise ValueError("unknown suction grasp")
                if automatic and grasp.get("pose_reliable") is False:
                    raise ValueError("automatic suction requires a reliable WAPR pose")
                ik_reason = _known_ik_failure(grasp.get("pregrasp_ik"))
                if ik_reason:
                    raise ValueError(f"preparation target has no executable IK solution: {ik_reason}")
                screened_contact = grasp.get("T_camera_contact")
                if screened_contact is not None:
                    # Keep the exact screened orientation, including the
                    # selected local-Z roll. Rebuilding from contact_region
                    # here would silently restore the annotation tangent.
                    T_base_camera = rigid(obs["T_base_camera"])
                    contact = rigid(T_base_camera @ rigid(screened_contact))
                    normal = -contact[:3, 2].copy()
                else:
                    contact, normal = suction_pose(
                        obs["T_base_camera"] @ rigid(obs["result"]["T_camera_object"]),
                        grasp["contact_region"])
                c = self.config
                jog = JogSession(contact, normal, configured_transform(c["T_contact_tcp"]), min_m=c["min_distance_m"],
                                 max_m=c["max_distance_m"], max_step_m=c["max_step_m"],
                                 position_tolerance_m=c["position_tolerance_m"], angular_tolerance_rad=c["angular_tolerance_rad"],
                                 prepare_distance_m=c["prepare_distance_m"],
                                 contact_offset_m=c.get("contact_offset_m", 0.0),
                                 lift_position_tolerance_m=c.get("lift_position_tolerance_m"),
                                 minimum_lift_height_m=c["minimum_lift_height_m"])
                self.cancel.clear()
                self.cancel_reason = ""
                self.session = {"id": uuid.uuid4().hex, "owner": owner, "jog": jog, "token": "",
                                "observation": obs, "grasp_id": grasp["grasp_id"],
                                "grasp": grasp,
                                "context": frozen_context, "automatic_timings_ms": {}}
                created_id = self.session["id"]
                self.reason = "acquiring arm task lease"
            feedback(self.status())
            token = self.port.acquire(owner, self.config["lease_ttl_sec"])
            with self.lock:
                self.session["token"] = token
                self.renew_at = self.clock()
            actual = self.port.current()
            self._execute(actual, jog.prepare(), feedback, command="movej_p",
                          velocity_percent=self.config["prepare_velocity_percent"])
        except Exception as exc:
            # A rejected/stale command must never invalidate another session.
            if created_id is not None:
                self._fail(created_id, exc)
            raise
        finally:
            self.inflight.release()
            if created_id is not None and self._is_blocked(created_id):
                self._release_if_drained(created_id)
        return self.status()

    def jog(self, command, feedback):
        if not self.inflight.acquire(False):
            raise ValueError("motion busy; commands are not queued")
        session_id = None
        uncertain = False
        try:
            with self.lock:
                session = self._owned(command["client_id"], command["session_id"])
                session_id = session["id"]
                step_mm = command.get("step_mm")
                if type(step_mm) not in (int, float) or not math.isfinite(step_mm) or step_mm == 0:
                    raise ValueError("jog step must be a finite non-zero number")
                step_m = step_mm / 1000
                jog = session["jog"]
                if abs(step_m) > jog.max_step_m:
                    raise ValueError("jog step exceeds the configured single-step limit")
                target_m = jog.confirmed_m + step_m if jog.confirmed_m is not None else math.nan
                if jog.state != "ready" or not jog.min_m <= target_m <= jog.max_m:
                    raise ValueError("jog target outside the configured signed travel range")
            # From this point onward, failures may indicate stale state or an
            # uncertain physical outcome, so the session must be quarantined.
            uncertain = True
            self._guard()
            actual = self.port.current()
            target = session["jog"].jog(step_m, actual)
            self._execute(actual, target, feedback, velocity_percent=self.config["velocity_percent"])
        except Exception as exc:
            if uncertain and session_id is not None:
                self._fail(session_id, exc)
            raise
        finally:
            self.inflight.release()
            if session_id is not None and self._is_blocked(session_id):
                self._release_if_drained(session_id)
        return self.status()

    def auto_suction(self, command, feedback):
        if not self.inflight.acquire(False):
            raise ValueError("motion busy; commands are not queued")
        session_id = None
        uncertain = False
        automatic_timings = {}

        def record_phase(name, started):
            automatic_timings[name] = round((time.perf_counter() - started) * 1000.0, 2)
            with self.lock:
                if self.session is not None and self.session["id"] == session_id:
                    self.session["automatic_timings_ms"] = dict(automatic_timings)

        try:
            with self.lock:
                session = self._owned(command["client_id"], command["session_id"])
                session_id = session["id"]
                session["automatic_timings_ms"] = {}
                jog = session["jog"]
                if jog.state != "ready" or not math.isclose(
                        jog.confirmed_m, self.config["prepare_distance_m"], rel_tol=0, abs_tol=1e-9):
                    raise ValueError("automatic suction can start only at the preparation position")
                ik_reason = _known_ik_failure(session.get("grasp", {}).get("analytic_ik"))
                if ik_reason:
                    raise ValueError(f"suction target has no executable IK solution: {ik_reason}")

            self._guard()
            actual = self.port.current()
            approach_target, contact_target = jog.begin_blended_auto_approach(
                actual, self.config["second_prepare_distance_m"])
            uncertain = True
            self.reason = "正在开启吸盘，确认工具端 24 V"
            feedback(self.status())
            phase_started = time.perf_counter()
            try:
                self._auto_tool_power(session_id, True, feedback)
            finally:
                record_phase("vacuum_enable_ms", phase_started)
            self.reason = "连接 MOVEL 经过第二准备位，减速到吸取接触位"
            feedback(self.status())
            phase_started = time.perf_counter()
            try:
                self._guard()
                session = self.session
                self.port.check_path(actual, approach_target, session, self._guard)
                self.port.check_path(approach_target, contact_target, session, self._guard)
                self._guard()
                actual = self.port.execute_approach_contact_trajectory(
                    approach_target, contact_target, session["token"], self.cancel, feedback,
                    approach_velocity_percent=self.config["approach_velocity_percent"],
                    approach_blend_radius_percent=self.config.get("approach_blend_radius_percent", 100),
                    contact_velocity_percent=self.config["contact_velocity_percent"],
                )
                self._guard()
                jog.finish_blended_auto_approach(actual)
            finally:
                record_phase("approach_contact_ms", phase_started)

            phase_started = time.perf_counter()
            try:
                target = jog.begin_lift(actual, self.config["lift_height_m"])
                configured_home = self.config.get("home_joint_degrees")
                home_joints = (self.port.initial_joints() if configured_home is None else
                               np.asarray(configured_home, dtype=float).copy())
                home_pose = self.port.forward_kinematics(home_joints)
                place_joints = np.asarray(self.config["place_joint_degrees"], dtype=float)
                place_pose = self.port.forward_kinematics(place_joints)
                jog.begin_blended_transfer(home_pose, place_pose)
                transfer_route = ("home→via→place" if self.config.get(
                    "home_place_via_joint_degrees") is not None else "home→place")
                self.reason = (f"提升过程中监测真空；确认吸住后连接 {transfer_route}，"
                               "未吸住则只回 home 停稳")
                feedback(self.status())
                holding, actual = self._execute_lift_home_place_stream(
                    actual, target, home_joints, place_joints, feedback)
            finally:
                record_phase("lift_home_place_ms", phase_started)
            if holding is True:
                jog.finish_place(actual)
                self.reason = "已到达放置位，正在关闭吸盘，确认工具端 0 V"
            else:
                jog.finish_home_without_place(actual)
                if holding is None:
                    raise ValueError("提升后真空状态仍未知；已回 home，保持吸盘开启")
                self.reason = "未吸住，已回 home，正在关闭吸盘，确认工具端 0 V"
            feedback(self.status())
            phase_started = time.perf_counter()
            try:
                self._auto_tool_power(session_id, False, feedback)
            finally:
                record_phase("vacuum_disable_ms", phase_started)
            if holding:
                phase_started = time.perf_counter()
                try:
                    actual = self.port.current()
                    jog.begin_return_after_place(actual)
                    self.reason = "吸盘已关闭（0 V），正在 MOVEJ 返回初始姿态"
                    feedback(self.status())
                    actual = self._execute(actual, home_joints, feedback, command="movej",
                                           velocity_percent=self.config["return_velocity_percent"],
                                           check_path=False, finish=False)
                    jog.finish_return_after_place(actual)
                finally:
                    record_phase("return_home_ms", phase_started)
            else:
                jog.finish_missed_pick()
            self.reason = ("自动运动完成；物体已放置、吸盘已关闭（0 V），已回到初始姿态" if holding else
                           "自动运动完成；未吸到物体，吸盘已关闭（0 V），已回到初始姿态")
            feedback(self.status())
        except Exception as exc:
            if uncertain and session_id is not None:
                self._fail(session_id, exc)
            raise
        finally:
            self.inflight.release()
            if session_id is not None and self._is_blocked(session_id):
                self._release_if_drained(session_id)
        return self.status()

    def close_completed(self, owner, session_id):
        """Release a finished automatic cycle without interrupting the robot."""
        with self.lock:
            session = self._owned(owner, session_id)
            if session["jog"].state not in ("completed", "missed"):
                raise ValueError("only a completed automatic suction cycle can be closed safely")
            if self.inflight.locked():
                raise ValueError("motion busy; cannot close the session yet")
            session_id = session["id"]
            session["closing"] = True
        if not self._release_if_drained(session_id):
            with self.lock:
                if self.session is session:
                    session["closing"] = False
            raise ValueError("motion lease release is not confirmed")
        with self.lock:
            if self.session is None or self.session["id"] != session_id:
                raise ValueError("motion session changed while closing")
            self.session = None
            self.review = None
            self.interrupted_session = None
            self.reason = "automatic cycle closed; ready for a fresh observation"
        return self.status()

    def _auto_tool_power(self, session_id, enabled, feedback):
        self._guard()
        with self.lock:
            session = self.session
            if session is None or session["id"] != session_id:
                raise ValueError("motion session identity mismatch")
            token = session["token"]
            session["tool_power"] = {"available": False, "message": "工具电源切换中，等待回读"}
        try:
            power = self.port.set_tool_power(enabled, token)
        except Exception as exc:
            with self.lock:
                session["tool_power"] = {"available": False, "success": False,
                                         "message": f"工具电源切换未确认：{exc}"}
            feedback(self.status())
            raise
        with self.lock:
            session["tool_power"] = {**power, "success": True}
        feedback(self.status())

    def _guard(self, expected_session=None):
        with self.lock:
            session = self.session
            if expected_session is not None and (session is not expected_session or session.get("closing")):
                return False
        if self.cancel.is_set():
            with self.lock:
                cancel_reason = self.cancel_reason
            suffix = f": {cancel_reason}" if cancel_reason else ""
            raise ValueError(f"session stopped; infer again{suffix}")
        context = self.port.context()
        with self.lock:
            if expected_session is not None and (self.session is not session or session.get("closing")):
                return False
        if session and context != session.get("context"):
            raise ValueError("robot coordinate/tool context changed during motion; session blocked")
        if session and session.get("token"):
            self.port.validate(session["token"])
        return True

    def _execute_home_place_trajectory(self, home_joints, place_joints, feedback):
        self._guard()
        self.reason = "连接 MOVEJ 经过初始姿态，前往放置位并停稳"
        feedback(self.status())
        session = self.session
        self.port.execute_home_place_trajectory(
            home_joints, place_joints, session["token"], self.cancel, feedback,
            home_velocity_percent=self.config["home_velocity_percent"],
            place_velocity_percent=self.config["place_velocity_percent"],
            home_blend_radius_percent=self.config["home_place_blend_radius_percent"],
        )
        self._guard()
        return self.port.current()

    def _execute_lift_home_place_stream(self, actual, lift_target, home_joints, place_joints, feedback):
        self._guard()
        session = self.session
        self.reason = "检查竖直提升通道"
        feedback(self.status())
        self.port.check_path(actual, lift_target, session, self._guard)
        self._guard()
        self.reason = "BASE +Z blending 提升；到达最低高度后按真空状态追加 home/place"
        feedback(self.status())
        holding, confirmed = self.port.execute_lift_home_place_stream(
            lift_target, actual[2, 3], home_joints, place_joints, session["token"],
            self.cancel, feedback,
            lift_velocity_percent=self.config["lift_velocity_percent"],
            lift_blend_radius_percent=self.config["lift_home_blend_radius_percent"],
            home_velocity_percent=self.config["home_velocity_percent"],
            place_velocity_percent=self.config["place_velocity_percent"],
            home_blend_radius_percent=self.config["home_place_blend_radius_percent"],
            minimum_lift_height_m=self.config["minimum_lift_height_m"],
            vacuum_confirm_timeout_sec=self.config.get("vacuum_confirm_timeout_sec", 1.5),
        )
        self._guard()
        return holding, confirmed

    def _execute(self, actual, target, feedback, command="movel", velocity_percent=None,
                 finish=True, check_path=True):
        self._guard()
        session = self.session
        if check_path:
            self.reason = "checking workspace"
            feedback(self.status())
            self.port.check_path(actual, target, session, self._guard)
        self._guard()
        self.reason = f"{command.upper()} in progress"
        feedback(self.status())
        # Port must require ROS SUCCEEDED plus driver success and terminal_state.
        self.port.execute(target, session["token"], self.cancel, feedback, command=command,
                          velocity_percent=velocity_percent)
        self._guard()
        confirmed = self.port.current()
        if finish:
            session["jog"].finish(True, confirmed)
            self.reason = "TCP readback confirmed; + moves outward, − moves inward"
        return confirmed

    def _is_blocked(self, session_id):
        with self.lock:
            return bool(self.session and self.session["id"] == session_id
                        and self.session["jog"].state == "blocked")

    @staticmethod
    def _exception_detail(exc):
        return f"{type(exc).__name__}: {exc}"

    def _fail(self, session_id, exc=None):
        with self.lock:
            if self.session is None or self.session["id"] != session_id:
                return
            if not self.cancel_reason and exc is not None:
                self.cancel_reason = (
                    f"motion operation failed: {self._exception_detail(exc)}"
                )
            self.session["jog"].invalidate()
            self.review = None
            self.reason = self.cancel_reason or (
                "motion session blocked; stop/close and infer again"
            )
        self.cancel.set()

    def _release_if_drained(self, session_id):
        with self.lock:
            if self.session is None or self.session["id"] != session_id:
                return False
            # A pending client call means action completion is not yet known.
            if self.inflight.locked():
                return False
            token = self.session.get("token") or ""
        if not token and getattr(self.port, "lease_uncertain", lambda: False)():
            return False
        if token:
            try:
                self.port.release(token)
            except Exception:
                # Unknown driver state: retain the token and prohibit takeover.
                return False
            with self.lock:
                if self.session and self.session["id"] == session_id:
                    self.session["token"] = ""
        return True

    def detach(self, owner):
        """Let an in-flight command finish, then release its orphaned session."""
        with self.lock:
            if self.session is not None and self.session["owner"] == owner:
                self.session["detached"] = True
                self.reason = "browser disconnected; waiting for current motion to finish"
            if self.review is not None and self.review[0] == owner:
                self.review = None

    def _close_detached(self):
        with self.lock:
            session = self.session
            if session is None or not session.get("detached") or self.inflight.locked():
                return False
            session_id = session["id"]
        if self._release_if_drained(session_id):
            with self.lock:
                if self.session is not None and self.session["id"] == session_id:
                    self.session = None
                    self.interrupted_session = None
                    self.reason = "disconnected session closed; infer again"
            return True
        return False

    def stop(self, owner, session_id=None, *, reason=None):
        with self.lock:
            if self.session is None:
                if self.review and self.review[0] == owner:
                    self.review = None
                return self.status()
            if self.session["owner"] != owner or (session_id and session_id != self.session["id"]):
                raise ValueError("motion session belongs to another client")
            if not self.cancel_reason:
                self.cancel_reason = reason or "stop command received"
            self.cancel.set()
            self.session["jog"].invalidate()
            self.review = None
            self.reason = "stopped; waiting for driver to confirm release"
            session_key = self.session["id"]
            token = bool(self.session.get("token"))
            uncertain_action = bool(getattr(self.port, "action_uncertain", lambda: False)())
            should_interrupt = (token or uncertain_action) and self.interrupted_session != session_key
            if should_interrupt:
                self.interrupted_session = session_key
        if should_interrupt:
            try:
                self.port.interrupt()
            except Exception:
                with self.lock:
                    if self.session and self.session["id"] == session_key:
                        self.interrupted_session = None
                raise
        if not self.inflight.locked() and self._release_if_drained(session_key):
            with self.lock:
                if self.session and self.session["id"] == session_key:
                    self.session = None
                    self.interrupted_session = None
                    self.reason = "session closed; infer again before preparing"
        return self.status()

    def tick(self):
        """Run on a worker thread, independently of the ROS executor."""
        if self.cancel.is_set():
            return None
        if self._close_detached():
            return None
        with self.lock:
            session = self.session
            # A newly created session has no token while ACQUIRE is in flight.
            # Do not query/reconcile it from the watchdog or inspect a closing lease.
            if session is None or not session.get("token") or session.get("closing"):
                return None
            token = session["token"]
        try:
            # Renew before a potentially slow read-only STATUS consumes the
            # remaining TTL. Service deadlines stay unchanged and commands are not retried.
            if self.clock() - self.renew_at >= self.config["lease_ttl_sec"] / 3:
                self.port.renew(token, self.config["lease_ttl_sec"])
                with self.lock:
                    if self.session is not session or session.get("closing") or session.get("token") != token:
                        return None
                    self.renew_at = self.clock()
            if not self._guard(expected_session=session):
                return None
        except Exception as exc:
            if self.cancel.is_set():
                return None
            detail = "watchdog validation failed: " + self._exception_detail(exc)
            with self.lock:
                # Remote replies can arrive after close/release and even after
                # the next cycle starts. Only the session/token checked may fail.
                if (self.session is not session or session.get("closing")
                        or session.get("token") != token):
                    return None
                if self.cancel.is_set():
                    return None
                if not self.cancel_reason:
                    self.cancel_reason = detail
                self.reason = self.cancel_reason
            try:
                self.stop(session["owner"], session["id"], reason=detail)
            except Exception as stop_exc:
                # Preserve both the trigger and any failure to interrupt/release.
                with self.lock:
                    if self.session is session:
                        self.reason = (
                            f"{self.cancel_reason}; stopping motion failed: "
                            f"{self._exception_detail(stop_exc)}"
                        )
            return exc
        return None

