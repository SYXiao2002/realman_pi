"""ROS 2 adapter for the server-owned, leased suction motion state machine."""

import json
import threading
import time

import numpy as np
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from realman_msgs.action import ExecuteMotion, ExecuteTrajectory
from realman_msgs.msg import MotionWaypoint
from realman_msgs.srv import (
    AppendTrajectoryWaypoints,
    ForwardKinematics,
    GetCurrentPose,
    GetJointLimits,
    SelectFrame,
    SetToolPower,
    TaskControl,
)
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

from grasp_bridge.geometry import from_pose, to_pose
from pose6d.geometry import rigid
from pose6d.feedback import settled_joints
from pose6d.path import samples, screen_workspace


class MotionExecutionError(ValueError):
    """A submitted motion command never reached a confirmed success terminal state.

    Carries the controller/SDK API2 status code (``api2_status``) and the command
    label so callers can surface the precise failure reason — for example the
    inverse-kinematics error returned while executing ``rm_movej_p`` — instead of
    only a generic message. Subclasses ``ValueError`` so existing ``except
    ValueError`` handlers keep working unchanged.
    """

    def __init__(self, message, *, api2_status=0, command=""):
        super().__init__(message)
        self.api2_status = int(api2_status)
        self.command = command


class MotionRosPort:
    """ROS calls used by MotionController. All waits run on its worker thread."""

    def __init__(self, node, arm, config, suction, *, state_timeout_sec=.6,
                 settle_sec=.3, max_joint_velocity_rad_sec=.01, selectable_tool_names=()):
        self.node, self.arm = node, arm
        self.config, self.suction = config, suction
        self.selectable_tool_names = set(selectable_tool_names) or {config.get("tool_name")}
        self.state_timeout_sec = float(state_timeout_sec)
        self.settle_sec = float(settle_sec)
        self.max_joint_velocity_rad_sec = float(max_joint_velocity_rad_sec)
        self.group = ReentrantCallbackGroup()
        self.pose = node.create_client(GetCurrentPose, f"/{arm}/get_current_pose", callback_group=self.group)
        self.joint_limits = node.create_client(GetJointLimits, f"/{arm}/get_joint_limits", callback_group=self.group)
        self.init_pose = node.create_client(Trigger, f"/{arm}/get_init_pose", callback_group=self.group)
        self.fk = node.create_client(ForwardKinematics, f"/{arm}/forward_kinematics", callback_group=self.group)
        self.task = node.create_client(TaskControl, f"/{arm}/task_control", callback_group=self.group)
        self.append_trajectory = node.create_client(
            AppendTrajectoryWaypoints, f"/{arm}/append_trajectory_waypoints", callback_group=self.group)
        self.tool_power = node.create_client(SetToolPower, f"/{arm}/tool_power_control", callback_group=self.group)
        self.tool_power_status = node.create_client(Trigger, f"/{arm}/tool_power_status", callback_group=self.group)
        self.select_tool_client = node.create_client(SelectFrame, f"/{arm}/coordinates/select_tool", callback_group=self.group)
        self.stop_client = node.create_client(Trigger, f"/{arm}/stop", callback_group=self.group)
        self.action = ActionClient(node, ExecuteMotion, f"/{arm}/execute_motion", callback_group=self.group)
        self.trajectory_action = ActionClient(
            node, ExecuteTrajectory, f"/{arm}/execute_trajectory", callback_group=self.group)
        self.coordinates = None
        self.coordinates_at = 0.0
        self.coordinate_lock = threading.Lock()
        self.vacuum_state = None
        self.vacuum_state_at = 0.0
        self.vacuum_lock = threading.Lock()
        self.joint_samples = []
        self.joint_lock = threading.Lock()
        self.pose_state = None
        self.pose_state_at = 0.0
        self.pose_lock = threading.Lock()
        self.active_goal = None
        self.goal_lock = threading.Lock()
        self.unknown_lease = False
        self.unknown_action = False
        self.lease_lock = threading.Lock()
        self.subscriptions = [
            node.create_subscription(
                String, f"/{arm}/coordinates/state", self._coordinates,
                QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                           reliability=QoSReliabilityPolicy.RELIABLE,
                           durability=QoSDurabilityPolicy.TRANSIENT_LOCAL),
                callback_group=self.group),
            node.create_subscription(JointState, f"/{arm}/joint_states", self._joints, 10,
                                     callback_group=self.group),
            node.create_subscription(PoseStamped, f"/{arm}/current_pose", self._current_pose_state, 10,
                                     callback_group=self.group),
            node.create_subscription(
                String, f"/{arm}/vacuum/state", self._vacuum_state_event,
                QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                           reliability=QoSReliabilityPolicy.RELIABLE,
                           durability=QoSDurabilityPolicy.TRANSIENT_LOCAL),
                callback_group=self.group),
        ]

    def _coordinates(self, message):
        try:
            value = json.loads(message.data)
            if value.get("type") != "coordinate_state" or value.get("arm") != self.arm:
                return
            with self.coordinate_lock:
                self.coordinates, self.coordinates_at = value, time.monotonic()
        except (TypeError, ValueError):
            return

    def _vacuum_state_event(self, message):
        try:
            value = json.loads(message.data)
            if not isinstance(value, dict) or value.get("type") != "vacuum_state" or value.get("arm") != self.arm:
                return
            with self.vacuum_lock:
                self.vacuum_state, self.vacuum_state_at = value, time.monotonic()
        except (TypeError, ValueError):
            return

    def _current_pose_state(self, message):
        pose = message.pose.position
        stamp_ns = int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nanosec)
        z = float(pose.z)
        if (message.header.frame_id != f"{self.arm}/base_link" or stamp_ns <= 0
                or not np.isfinite(z)):
            return
        with self.pose_lock:
            self.pose_state = (stamp_ns, z)
            self.pose_state_at = time.monotonic()

    def vacuum_holding(self):
        with self.vacuum_lock:
            state, received_at = self.vacuum_state, self.vacuum_state_at
        return self._vacuum_holding(state, received_at)

    def _vacuum_holding(self, state, received_at):
        if not state or state.get("enabled") is not True or state.get("available") is not True:
            return None
        holding = state.get("holding")
        ttl = state.get("stale_after_sec")
        stamp_ns = state.get("stamp_ns")
        if (type(holding) is not bool or type(ttl) not in (int, float)
                or not np.isfinite(ttl) or ttl <= 0 or type(stamp_ns) is not int or stamp_ns <= 0):
            return None
        if time.monotonic() - received_at >= ttl:
            return None
        try:
            age_sec = (self.node.get_clock().now().nanoseconds - stamp_ns) / 1e9
        except Exception:
            return None
        if age_sec < -0.01 or age_sec >= ttl:
            return None
        return holding

    def wait_vacuum_holding(self, cancel):
        """Confirm new post-lift samples; allow delayed suction before declaring empty."""
        started = time.monotonic()
        started_ns = self.node.get_clock().now().nanoseconds
        deadline = started + self.config.get("vacuum_confirm_timeout_sec", 1.5)
        last_stamp = started_ns
        previous = None
        consecutive = 0
        sample_count = 0
        result = None
        state = None
        while True:
            if cancel.is_set():
                raise ValueError("session stopped during vacuum confirmation")
            with self.vacuum_lock:
                state, received_at = self.vacuum_state, self.vacuum_state_at
            stamp = state.get("stamp_ns") if state else None
            holding = self._vacuum_holding(state, received_at)
            if type(stamp) is not int or stamp <= started_ns or received_at < started:
                holding = None
            if holding is None:
                previous, consecutive = None, 0
            elif stamp > last_stamp:
                sample_count += 1
                consecutive = consecutive + 1 if holding is previous else 1
                previous, last_stamp = holding, stamp
            elif stamp < last_stamp:
                previous, consecutive = None, 0
            if holding is True and consecutive >= 2:
                result = True
                break
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                # A single empty sample must never switch off a potentially loaded cup.
                result = False if holding is False and consecutive >= 2 else None
                break
            cancel.wait(min(.02, remaining))
        details = {key: state.get(key) for key in
                   ("io", "raw_input", "active_level", "available", "holding", "stamp_ns",
                    "tool_power_voltage_v", "message")} if state else {}
        self.node.get_logger().info(
            f"post-lift vacuum confirmation: result={result} samples={sample_count} "
            f"elapsed_sec={time.monotonic() - started:.3f} state={json.dumps(details, ensure_ascii=False)}")
        return result

    def lease_uncertain(self):
        with self.lease_lock, self.goal_lock:
            return self.unknown_lease or self.unknown_action

    def action_uncertain(self):
        with self.goal_lock:
            return self.unknown_action

    def _joints(self, message):
        names = [f"joint_{index}" for index in range(1, 7)]
        positions = dict(zip(message.name, message.position))
        if len(message.name) != 6 or set(positions) != set(names) or len(positions) != 6:
            return
        stamp = int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nanosec)
        now_ns = self.node.get_clock().now().nanoseconds
        if stamp <= 0 or stamp > now_ns + 10_000_000 or now_ns - stamp > self.state_timeout_sec * 1e9:
            return
        radians = np.asarray([positions[name] for name in names], dtype=float)
        if not np.isfinite(radians).all():
            return
        velocity = None
        if len(message.velocity) == 6:
            raw_velocity = dict(zip(message.name, message.velocity))
            velocity = [raw_velocity[name] for name in names]
        if velocity is not None and not np.isfinite(velocity).all():
            return
        with self.joint_lock:
            self.joint_samples.append((time.monotonic(), radians,
                                       np.asarray(velocity, dtype=float) if velocity else None, stamp))
            cutoff = time.monotonic() - max(2.0, self.settle_sec * 4)
            self.joint_samples = [sample for sample in self.joint_samples if sample[0] >= cutoff][-4096:]

    def _wait_future(self, future, timeout, *, on_late=None, operation="ROS call", read_only=False):
        started = time.monotonic()
        deadline = started + timeout
        while time.monotonic() < deadline:
            if future.done():
                return future.result()
            time.sleep(.005)
        if future.done():
            return future.result()
        if on_late is not None:
            future.add_done_callback(on_late)
        elapsed = time.monotonic() - started
        detail = ("read-only response unavailable; no motion was submitted by this query"
                  if read_only else "outcome is unknown")
        raise TimeoutError(f"{operation} timed out after {timeout:g}s (elapsed {elapsed:.3f}s); {detail}")

    def _service(self, client, request, *, on_late=None, read_only=False, timeout_sec=None):
        control_timeout = float(self.config["service_timeout_sec"])
        name = getattr(client, "srv_name", None)
        if not name:
            name = next((f"/{self.arm}/{suffix}" for attr, suffix in (
                ("pose", "get_current_pose"), ("fk", "forward_kinematics"), ("init_pose", "get_init_pose"),
                ("joint_limits", "get_joint_limits"),
                ("task", "task_control"), ("append_trajectory", "append_trajectory_waypoints"),
                ("tool_power", "tool_power_control"),
                ("tool_power_status", "tool_power_status"),
                ("select_tool_client", "coordinates/select_tool"), ("stop_client", "stop"))
                if client is getattr(self, attr, None)), "ROS service")
        operation = f"ROS service {name}"
        status_query = False
        if client is self.task:
            task_operation = next((label for label in ("ACQUIRE", "RENEW", "RELEASE", "STATUS")
                                   if request.operation == getattr(TaskControl.Request, label)), "OTHER")
            operation += f" ({task_operation})"
            status_query = request.operation == TaskControl.Request.STATUS
        timeout = control_timeout
        if timeout_sec is not None:
            timeout = float(timeout_sec)
        elif read_only or status_query:
            timeout = float(
                self.config.get("read_service_timeout_sec", control_timeout)
            )
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(
                f"{operation} unavailable after {timeout:g}s waiting for service discovery"
            )
        trace_task = client is self.task and not status_query
        if trace_task:
            self.node.get_logger().info(f"{operation} phase=send response_budget_sec={timeout:g}")
        future = client.call_async(request)
        started = time.monotonic()

        def wait():
            try:
                response = self._wait_future(
                    future, timeout, operation=operation,
                    read_only=read_only or status_query,
                )
            except TimeoutError:
                if trace_task:
                    self.node.get_logger().warning(
                        f"{operation} phase=timeout response_ready={future.done()} "
                        f"elapsed_ms={(time.monotonic() - started) * 1000:.1f}; no automatic resend")
                raise
            elapsed = time.monotonic() - started
            if trace_task:
                self.node.get_logger().info(
                    f"{operation} phase=reply elapsed_ms={elapsed * 1000:.1f} "
                    f"success={response.success} leased={getattr(response, 'leased', None)} "
                    f"busy={getattr(response, 'command_busy', None)}")
            if (read_only or status_query) and elapsed > control_timeout:
                self.node.get_logger().warning(
                    f"slow {operation}: response received after {elapsed:.3f}s"
                )
            return response

        if on_late is not None:
            timed_out = {"value": False}
            lock = threading.Lock()

            def completed(done):
                with lock:
                    late = timed_out["value"]
                if late:
                    self.node.get_logger().warning(
                        f"{operation} phase=late_reply elapsed_ms={(time.monotonic() - started) * 1000:.1f}; "
                        "reconciling the original request, no resend")
                    on_late(done)

            try:
                return wait()
            except TimeoutError:
                if future.done():
                    return future.result()
                with lock:
                    timed_out["value"] = True
                future.add_done_callback(completed)
                raise
        return wait()

    def _poll_motion_pose(self):
        request = GetCurrentPose.Request()
        request.reference_type, request.reference_name = GetCurrentPose.Request.BASE, "base"
        response = self._service(
            self.pose, request, read_only=True,
            timeout_sec=min(.5, self.state_timeout_sec),
        )
        position = np.asarray(response.pose_position_m, dtype=float)
        if (not response.success or response.api2_status != 0 or position.shape != (3,)
                or not np.isfinite(position).all()):
            raise ValueError("live BASE TCP pose query returned invalid feedback")
        stamp_ns = self.node.get_clock().now().nanoseconds
        with self.pose_lock:
            self.pose_state = (stamp_ns, float(position[2]))
            self.pose_state_at = time.monotonic()

    def context(self):
        with self.lease_lock:
            if self.unknown_lease:
                request = TaskControl.Request()
                request.operation = TaskControl.Request.STATUS
                response = self._service(self.task, request)
                if not response.success or response.leased or response.command_busy:
                    raise ValueError("an earlier task lease outcome is unresolved; arm remains locked")
                self.unknown_lease = False
        with self.coordinate_lock:
            coordinates, received = self.coordinates, self.coordinates_at
        if coordinates is None or time.monotonic() - received > 2.5:
            raise ValueError("active robot coordinate/tool state is missing or stale")
        expected = self.config.get("tool_name")
        if (coordinates.get("motion_allowed") is not True or coordinates.get("matched") is not True
                or coordinates.get("tool_matched") is not True or coordinates.get("current_tool") != expected):
            raise ValueError("controller tool is not verified as the configured suction tool")
        return {key: coordinates.get(key) for key in
                ("arm", "current_tool", "current_work", "motion_allowed", "matched", "tool_matched", "tool")}

    def controller_joint_limits(self):
        """Return the live controller's soft joint limits in degrees."""
        response = self._service(self.joint_limits, GetJointLimits.Request(), read_only=True)
        if not response.success or response.api2_status != 0:
            raise ValueError("controller-configured joint soft limits are unavailable: " + response.message)
        minimum = np.asarray(response.minimum_joint_degrees, dtype=np.float64)
        maximum = np.asarray(response.maximum_joint_degrees, dtype=np.float64)
        if (minimum.shape != (6,) or maximum.shape != (6,) or not np.isfinite(minimum).all()
                or not np.isfinite(maximum).all() or np.any(minimum >= maximum)):
            raise ValueError("controller returned invalid six-joint soft limits")
        return minimum.tolist(), maximum.tolist()

    def _task_status(self, token=""):
        request = TaskControl.Request()
        request.operation, request.task_token = TaskControl.Request.STATUS, token
        response = self._service(self.task, request)
        if not response.success:
            raise ValueError("driver task lease status is not valid: " + response.message)
        return response

    def select_tool(self, name):
        if name not in self.selectable_tool_names:
            raise ValueError("tool is not available in this arm's coordinate profile")
        status = self._task_status()
        if status.leased or status.command_busy:
            raise ValueError("arm is busy; controller tool selection refused")
        expected = name
        with self.coordinate_lock:
            state = self.coordinates
            received = self.coordinates_at
        if state is None or time.monotonic() - received > 2.5:
            raise ValueError("active robot coordinate/tool state is missing or stale")
        if (state.get("current_tool") == expected and state.get("expected_tool") == expected
                and state.get("tool_matched") is True and state.get("matched") is True
                and state.get("motion_allowed") is True):
            return {"current_tool": expected, "motion_allowed": state.get("motion_allowed") is True}

        request = SelectFrame.Request()
        request.name = name
        response = self._service(self.select_tool_client, request)
        if (not response.success or response.api2_status != 0 or response.active_name != expected):
            raise ValueError("controller tool selection was not verified: " + response.message)

        deadline = time.monotonic() + float(self.config["service_timeout_sec"])
        while time.monotonic() < deadline:
            with self.coordinate_lock:
                state = self.coordinates
                received = self.coordinates_at
            if (state is not None and time.monotonic() - received <= 2.5
                    and state.get("current_tool") == expected
                    and state.get("expected_tool") == expected
                    and state.get("tool_matched") is True
                    and state.get("matched") is True
                    and state.get("motion_allowed") is True):
                return {"current_tool": expected, "motion_allowed": True}
            time.sleep(.01)
        raise TimeoutError("tool selection completed but matching coordinate state was not observed")

    def acquire(self, owner, ttl):
        with self.lease_lock:
            if self.unknown_lease:
                raise ValueError("previous task lease outcome is unresolved")
            request = TaskControl.Request()
            request.operation, request.owner_id, request.ttl_sec = TaskControl.Request.ACQUIRE, owner, float(ttl)

            def release_late(done):
                try:
                    response = done.result()
                    if not response.success or not response.task_token:
                        return
                    release = TaskControl.Request()
                    release.operation, release.task_token = TaskControl.Request.RELEASE, response.task_token
                    pending = self.task.call_async(release)

                    def confirmed(released):
                        try:
                            result = released.result()
                            with self.lease_lock:
                                if result.success and not result.command_busy:
                                    self.unknown_lease = False
                        except Exception:
                            pass
                    pending.add_done_callback(confirmed)
                except Exception:
                    pass

            self.unknown_lease = True
            try:
                response = self._service(self.task, request, on_late=release_late)
            except Exception:
                # A timeout may leave a lease behind; only STATUS can clear it.
                raise
            if not response.success or not response.task_token or not response.leased:
                self.unknown_lease = False
                raise ValueError("driver refused task lease: " + response.message)
            self.unknown_lease = False
            return response.task_token

    def renew(self, token, ttl):
        request = TaskControl.Request()
        request.operation, request.task_token, request.ttl_sec = TaskControl.Request.RENEW, token, float(ttl)
        response = self._service(self.task, request)
        if not response.success or not response.leased or response.expired:
            raise ValueError("driver refused task lease renewal: " + response.message)

    def validate(self, token):
        response = self._task_status(token)
        if not response.leased or response.expired:
            raise ValueError("driver task lease was revoked or expired")

    def set_tool_power(self, enabled, task_token):
        request = SetToolPower.Request()
        request.enabled = bool(enabled)
        request.task_token = task_token
        expected_voltage = 24 if enabled else 0
        try:
            response = self._service(self.tool_power, request)
        except TimeoutError as error:
            # A timed-out ROS service call is not cancelled. The controller may
            # already have changed voltage, so reconcile with the driver's
            # read-only voltage endpoint before failing the automatic sequence.
            if "timed out after" not in str(error):
                raise
            try:
                readback = self._service(self.tool_power_status, Trigger.Request(), read_only=True)
                state = json.loads(readback.message)
            except Exception as read_error:
                raise TimeoutError(
                    f"{error}; tool voltage readback failed: {read_error}"
                ) from error
            if (readback.success and isinstance(state, dict)
                    and state.get("available") is True
                    and state.get("voltage_v") == expected_voltage):
                self.node.get_logger().warning(
                    f"{error}; tool voltage readback confirmed {expected_voltage} V"
                )
                return state
            actual_voltage = state.get("voltage_v") if isinstance(state, dict) else None
            raise TimeoutError(
                f"{error}; tool voltage readback did not confirm {expected_voltage} V "
                f"(reported {actual_voltage!r} V)"
            ) from error
        try:
            state = json.loads(response.message)
        except (TypeError, ValueError):
            state = {}
        if (not response.success or not isinstance(state, dict) or state.get("available") is not True
                or state.get("voltage_v") != expected_voltage):
            detail = state.get("message") if isinstance(state, dict) else None
            raise ValueError(str(detail or "tool voltage change was not verified"))
        return state

    def release(self, token):
        with self.goal_lock:
            if self.unknown_action:
                raise ValueError("motion action terminal state is unknown; retaining task lease")
        # STATUS without a token reports busy/expired state without rejecting an
        # expired token; RELEASE itself is the driver's authoritative token check.
        response = self._task_status("")
        if response.command_busy:
            raise ValueError("driver command has not drained; retaining task lease")
        if not response.leased:
            return
        request = TaskControl.Request()
        request.operation, request.task_token = TaskControl.Request.RELEASE, token
        released = self._service(self.task, request)
        if not released.success or released.command_busy:
            raise ValueError("driver did not confirm lease release: " + released.message)

    def _settled_joints(self, cancel=None):
        deadline = time.monotonic() + float(self.config["timeout_sec"])
        problem = "no valid joint feedback"
        while time.monotonic() < deadline:
            if cancel is not None and cancel.is_set():
                raise InterruptedError("运动已停止")
            with self.joint_lock:
                samples_now = list(self.joint_samples)
            try:
                return settled_joints(samples_now, now=time.monotonic(),
                                      now_ns=self.node.get_clock().now().nanoseconds,
                                      freshness_sec=self.state_timeout_sec, settle_sec=self.settle_sec,
                                      max_speed=self.max_joint_velocity_rad_sec)
            except ValueError as exc:
                problem = str(exc)
            if cancel is None:
                time.sleep(.02)
            else:
                cancel.wait(.02)
        raise TimeoutError("fresh, stationary six-joint feedback is unavailable: " + problem)

    def current(self, cancel=None):
        self.context()
        self._settled_joints() if cancel is None else self._settled_joints(cancel)
        request = GetCurrentPose.Request()
        request.reference_type, request.reference_name = GetCurrentPose.Request.BASE, "base"
        response = self._service(self.pose, request, read_only=True)
        if not response.success or response.api2_status != 0:
            raise ValueError("BASE TCP readback failed: " + response.message)
        joints = np.asarray(response.current_joint_degrees, dtype=float)
        settled = self._settled_joints() if cancel is None else self._settled_joints(cancel)
        expected_degrees = np.rad2deg(settled)
        if (joints.shape != (6,) or not np.isfinite(joints).all()
                or np.max(np.abs(joints - expected_degrees)) > 1.0):
            raise ValueError("TCP readback does not match fresh stationary joint feedback")
        return rigid(from_pose(response.pose_position_m, response.pose_quaternion_wxyz))

    def assert_feeder_clear(self):
        """Read-only guard while the caller owns the arm's task lease."""
        self.context()
        configured_home = self.config.get("home_joint_degrees")
        home = self.initial_joints() if configured_home is None else self._joint_vector(configured_home)
        actual = np.rad2deg(self._settled_joints())
        if np.max(np.abs(actual - home)) > self.config.get("joint_tolerance_deg", .25):
            raise ValueError("柔振前机械臂必须停稳在初始姿态；未自动移动机械臂")
        response = self._service(self.tool_power_status, Trigger.Request(), read_only=True)
        try:
            state = json.loads(response.message)
        except (TypeError, ValueError) as error:
            raise ValueError("柔振前无法确认吸盘关闭") from error
        if (not response.success or not isinstance(state, dict)
                or state.get("available") is not True or state.get("voltage_v") != 0):
            raise ValueError("柔振前必须确认吸盘关闭（0 V）")

    @staticmethod
    def _joint_vector(values):
        joints = np.asarray(values, dtype=float)
        if joints.shape != (6,) or not np.isfinite(joints).all():
            raise ValueError("expected six finite joint angles in degrees")
        return joints

    def initial_joints(self):
        response = self._service(self.init_pose, Trigger.Request(), read_only=True)
        try:
            data = json.loads(response.message)
        except (TypeError, ValueError) as exc:
            raise ValueError("controller initial posture response is invalid") from exc
        if not response.success or not isinstance(data, dict) or data.get("api2_status") != 0:
            raise ValueError("controller initial posture query failed: " + response.message)
        return self._joint_vector(data.get("joint_degrees"))

    def forward_kinematics(self, joints):
        request = ForwardKinematics.Request()
        request.reference_type, request.reference_name = request.BASE, "base"
        request.joint_degrees = self._joint_vector(joints).tolist()
        response = self._service(self.fk, request, read_only=True)
        if not response.success or response.api2_status != 0:
            raise ValueError("joint target forward kinematics failed: " + response.message)
        return rigid(from_pose(response.pose_position_m, response.pose_quaternion_wxyz))

    def check_path(self, actual, target, session, guard):
        poses = list(samples(actual, target, self.config))
        screen_workspace(poses, self.config, self.suction, guard)

    def execute(self, target, token, cancel, feedback, *, command="movel", velocity_percent=None):
        commands = {"movej": ExecuteMotion.Goal.MOVEJ,
                    "movel": ExecuteMotion.Goal.MOVEL, "movej_p": ExecuteMotion.Goal.MOVEJ_P}
        if command not in commands:
            raise ValueError("unsupported motion command")
        label = command.upper()
        if not self.action.wait_for_server(timeout_sec=self.config["service_timeout_sec"]):
            raise TimeoutError(f"ROS action /{self.arm}/execute_motion ({label}) unavailable after "
                               f"{self.config['service_timeout_sec']:g}s waiting for action discovery")
        goal = ExecuteMotion.Goal()
        goal.command = commands[command]
        goal.reference_type, goal.reference_name = ExecuteMotion.Goal.BASE, "base"
        joints = self._joint_vector(target) if command == "movej" else None
        if joints is not None:
            goal.joint_degrees = joints.tolist()
        else:
            goal.pose_position_m, goal.pose_quaternion_wxyz = to_pose(target)
        goal.velocity_percent = self.config["velocity_percent"] if velocity_percent is None else velocity_percent
        goal.blend_radius_percent, goal.connect = 0, False
        goal.timeout_sec, goal.task_token = float(self.config["timeout_sec"]), token
        with self.goal_lock:
            self.unknown_action = True
        future = self.action.send_goal_async(goal)
        try:
            handle = self._wait_future(future, self.config["service_timeout_sec"],
                                       operation=f"ROS action /{self.arm}/execute_motion ({label}) goal acceptance")
        except Exception:
            if not future.done():
                future.add_done_callback(self._cancel_late_goal)
            try:
                self.interrupt()
            except Exception:
                pass
            raise
        if not handle.accepted:
            with self.goal_lock:
                self.unknown_action = False
            raise ValueError(f"driver rejected the {label} action")
        with self.goal_lock:
            self.active_goal = handle
        try:
            result_future = handle.get_result_async()
        except Exception:
            self.interrupt()
            raise
        result_started = time.monotonic()
        deadline = result_started + self.config["timeout_sec"] + self.config["service_timeout_sec"]
        cancel_sent = False
        try:
            while time.monotonic() < deadline:
                if cancel.is_set() and not cancel_sent:
                    cancel_sent = True
                    handle.cancel_goal_async()
                if result_future.done():
                    try:
                        wrapped = result_future.result()
                    except Exception:
                        self.interrupt()
                        raise
                    result = wrapped.result
                    if (wrapped.status != GoalStatus.STATUS_SUCCEEDED or not result.success
                            or result.terminal_state != ExecuteMotion.Result.SUCCEEDED or result.api2_status != 0):
                        with self.goal_lock:
                            self.unknown_action = False
                        api2_detail = (f" (API2 status {result.api2_status})"
                                       if result.api2_status != 0 else "")
                        raise MotionExecutionError(
                            f"{label} did not reach a confirmed success terminal state"
                            f"{api2_detail}: {result.message}",
                            api2_status=result.api2_status, command=label)
                    with self.goal_lock:
                        self.unknown_action = False
                    if joints is not None:
                        actual_joints = np.rad2deg(self._settled_joints())
                        if np.max(np.abs(actual_joints - joints)) > self.config.get("joint_tolerance_deg", .25):
                            raise ValueError("MOVEJ joint readback does not match the target")
                    return
                time.sleep(.01)
            if not cancel_sent:
                handle.cancel_goal_async()
            result_future.add_done_callback(self._observe_late_result)
            elapsed = time.monotonic() - result_started
            self.interrupt()
            raise TimeoutError(f"ROS action /{self.arm}/execute_motion ({label}) result timed out after "
                               f"{self.config['timeout_sec'] + self.config['service_timeout_sec']:g}s "
                               f"(elapsed {elapsed:.3f}s); "
                               "terminal outcome is unknown; retaining task lease")
        finally:
            with self.goal_lock:
                self.active_goal = None

    def execute_home_place_trajectory(
            self, home_joints, place_joints, token, cancel, feedback, *,
            home_velocity_percent, place_velocity_percent, home_blend_radius_percent):
        """Blend through home and stop at the exact place joint target."""
        home = self._joint_vector(home_joints)
        place = self._joint_vector(place_joints)
        if not 0 <= home_blend_radius_percent <= 100:
            raise ValueError("home blend radius must be in 0..100 percent")
        if not self.trajectory_action.wait_for_server(timeout_sec=self.config["service_timeout_sec"]):
            raise TimeoutError(
                f"ROS action /{self.arm}/execute_trajectory unavailable after "
                f"{self.config['service_timeout_sec']:g}s waiting for action discovery")

        trajectory_timeout = 2.0 * float(self.config["timeout_sec"])
        goal = ExecuteTrajectory.Goal()
        goal.reference_type, goal.reference_name = ExecuteTrajectory.Goal.BASE, "base"
        goal.timeout_sec = trajectory_timeout
        goal.task_token = token
        home_waypoint = MotionWaypoint()
        home_waypoint.command = ExecuteTrajectory.Goal.MOVEJ
        home_waypoint.joint_degrees = home.tolist()
        home_waypoint.velocity_percent = home_velocity_percent
        home_waypoint.blend_radius_percent = home_blend_radius_percent
        place_waypoint = MotionWaypoint()
        place_waypoint.command = ExecuteTrajectory.Goal.MOVEJ
        place_waypoint.joint_degrees = place.tolist()
        place_waypoint.velocity_percent = place_velocity_percent
        place_waypoint.blend_radius_percent = 0
        goal.waypoints = [home_waypoint, place_waypoint]

        with self.goal_lock:
            self.unknown_action = True
        future = self.trajectory_action.send_goal_async(goal)
        try:
            handle = self._wait_future(
                future, self.config["service_timeout_sec"],
                operation=f"ROS action /{self.arm}/execute_trajectory goal acceptance")
        except Exception:
            if not future.done():
                future.add_done_callback(self._cancel_late_goal)
            try:
                self.interrupt()
            except Exception:
                pass
            raise
        if not handle.accepted:
            with self.goal_lock:
                self.unknown_action = False
            raise ValueError("driver rejected the home-to-place trajectory")
        with self.goal_lock:
            self.active_goal = handle
        try:
            result_future = handle.get_result_async()
        except Exception:
            self.interrupt()
            raise

        started = time.monotonic()
        deadline = started + trajectory_timeout + self.config["service_timeout_sec"]
        cancel_sent = False
        try:
            while time.monotonic() < deadline:
                if cancel.is_set() and not cancel_sent:
                    cancel_sent = True
                    handle.cancel_goal_async()
                if result_future.done():
                    try:
                        wrapped = result_future.result()
                    except Exception:
                        self.interrupt()
                        raise
                    result = wrapped.result
                    if (wrapped.status != GoalStatus.STATUS_SUCCEEDED or not result.success
                            or result.terminal_state != ExecuteTrajectory.Result.SUCCEEDED
                            or result.api2_status != 0 or result.completed_waypoints != 2):
                        with self.goal_lock:
                            self.unknown_action = False
                        api2_detail = (f" (API2 status {result.api2_status})"
                                       if result.api2_status != 0 else "")
                        raise MotionExecutionError(
                            "home-to-place trajectory did not complete both waypoints"
                            f"{api2_detail}: {result.message}",
                            api2_status=result.api2_status, command="EXECUTE_TRAJECTORY")
                    with self.goal_lock:
                        self.unknown_action = False
                    actual_joints = np.rad2deg(self._settled_joints())
                    if np.max(np.abs(actual_joints - place)) > self.config.get("joint_tolerance_deg", .25):
                        raise ValueError("trajectory final joint readback does not match the place target")
                    return
                time.sleep(.01)

            if not cancel_sent:
                handle.cancel_goal_async()
            result_future.add_done_callback(self._observe_late_result)
            elapsed = time.monotonic() - started
            self.interrupt()
            raise TimeoutError(
                f"ROS action /{self.arm}/execute_trajectory result timed out after "
                f"{trajectory_timeout + self.config['service_timeout_sec']:g}s "
                f"(elapsed {elapsed:.3f}s); terminal outcome is unknown; retaining task lease")
        finally:
            with self.goal_lock:
                self.active_goal = None

    def execute_approach_contact_trajectory(
            self, approach_target, contact_target, token, cancel, feedback, *,
            approach_velocity_percent, approach_blend_radius_percent, contact_velocity_percent):
        """Blend through the second preparation pose and stop at suction contact."""
        approach = rigid(approach_target)
        contact = rigid(contact_target)
        if not 0 <= approach_blend_radius_percent <= 100:
            raise ValueError("approach blend radius must be in 0..100 percent")
        if not self.trajectory_action.wait_for_server(timeout_sec=self.config["service_timeout_sec"]):
            raise TimeoutError(f"ROS action /{self.arm}/execute_trajectory unavailable")

        trajectory_timeout = 2.0 * float(self.config["timeout_sec"])
        goal = ExecuteTrajectory.Goal()
        goal.reference_type, goal.reference_name = ExecuteTrajectory.Goal.BASE, "base"
        goal.timeout_sec, goal.task_token = trajectory_timeout, token
        for target, velocity, blend in (
                (approach, approach_velocity_percent, approach_blend_radius_percent),
                (contact, contact_velocity_percent, 0)):
            waypoint = MotionWaypoint()
            waypoint.command = ExecuteTrajectory.Goal.MOVEL
            waypoint.pose_position_m, waypoint.pose_quaternion_wxyz = to_pose(target)
            waypoint.velocity_percent = velocity
            waypoint.blend_radius_percent = blend
            goal.waypoints.append(waypoint)

        with self.goal_lock:
            self.unknown_action = True
        future = self.trajectory_action.send_goal_async(goal)
        try:
            handle = self._wait_future(
                future, self.config["service_timeout_sec"],
                operation=f"ROS action /{self.arm}/execute_trajectory approach/contact goal acceptance")
        except Exception:
            if not future.done():
                future.add_done_callback(self._cancel_late_goal)
            try:
                self.interrupt()
            except Exception:
                pass
            raise
        if not handle.accepted:
            with self.goal_lock:
                self.unknown_action = False
            raise ValueError("driver rejected the approach-to-contact trajectory")
        with self.goal_lock:
            self.active_goal = handle
        try:
            result_future = handle.get_result_async()
        except Exception:
            self.interrupt()
            raise

        started = time.monotonic()
        deadline = started + trajectory_timeout + self.config["service_timeout_sec"]
        cancel_sent = False
        try:
            while time.monotonic() < deadline:
                if cancel.is_set() and not cancel_sent:
                    cancel_sent = True
                    handle.cancel_goal_async()
                if result_future.done():
                    wrapped = result_future.result()
                    result = wrapped.result
                    if (wrapped.status != GoalStatus.STATUS_SUCCEEDED or not result.success
                            or result.terminal_state != ExecuteTrajectory.Result.SUCCEEDED
                            or result.api2_status != 0 or result.completed_waypoints != 2):
                        with self.goal_lock:
                            self.unknown_action = False
                        api2_detail = (f" (API2 status {result.api2_status})"
                                       if result.api2_status != 0 else "")
                        raise MotionExecutionError(
                            "approach-to-contact trajectory did not complete both waypoints"
                            f"{api2_detail}: {result.message}",
                            api2_status=result.api2_status, command="EXECUTE_TRAJECTORY")
                    with self.goal_lock:
                        self.unknown_action = False
                    return self.current()
                time.sleep(.01)

            elapsed = time.monotonic() - started
            raise TimeoutError(
                f"ROS action /{self.arm}/execute_trajectory approach/contact result timed out after "
                f"{trajectory_timeout + self.config['service_timeout_sec']:g}s "
                f"(elapsed {elapsed:.3f}s); terminal outcome is unknown; retaining task lease")
        except Exception:
            if not result_future.done():
                cancel.set()
                try:
                    self.interrupt()
                except Exception:
                    pass
                result_future.add_done_callback(self._observe_late_result)
            raise
        finally:
            with self.goal_lock:
                self.active_goal = None

    def execute_lift_home_place_stream(
            self, lift_target, lift_start_z, home_joints, place_joints, token, cancel, feedback, *,
            lift_velocity_percent, lift_blend_radius_percent, home_velocity_percent,
            place_velocity_percent, home_blend_radius_percent, minimum_lift_height_m,
            vacuum_confirm_timeout_sec):
        """Lift while sensing, then append a home-only or home/via/place branch."""
        home = self._joint_vector(home_joints)
        place = self._joint_vector(place_joints)
        via_config = self.config.get("home_place_via_joint_degrees")
        via = self._joint_vector(via_config) if via_config is not None else None
        via_blend = self.config.get(
            "home_place_via_blend_radius_percent", home_blend_radius_percent
        )
        if not 0 <= lift_blend_radius_percent <= 100 or not 0 <= home_blend_radius_percent <= 100:
            raise ValueError("lift/home blend radii must be in 0..100 percent")
        if via is not None and (type(via_blend) is not int or not 0 <= via_blend <= 100):
            raise ValueError("home/place via blend radius must be in 0..100 percent")
        if not self.action.wait_for_server(timeout_sec=self.config["service_timeout_sec"]):
            raise TimeoutError(f"ROS action /{self.arm}/execute_trajectory unavailable")
        if not self.append_trajectory.wait_for_service(timeout_sec=self.config["service_timeout_sec"]):
            raise TimeoutError(f"ROS service /{self.arm}/append_trajectory_waypoints unavailable")

        trajectory_timeout = 3.0 * float(self.config["timeout_sec"])
        target_lift_m = float(lift_target[2, 3]) - float(lift_start_z)
        if not np.isfinite(target_lift_m) or target_lift_m <= 0:
            raise ValueError("BASE +Z lift target must be above the measured starting pose")
        launch_segment_m = min(.02, minimum_lift_height_m / 2, target_lift_m / 4)
        launch_target = rigid(lift_target).copy()
        launch_target[2, 3] = lift_start_z + launch_segment_m
        goal = ExecuteTrajectory.Goal()
        goal.reference_type, goal.reference_name = ExecuteTrajectory.Goal.BASE, "base"
        goal.timeout_sec, goal.task_token, goal.allow_append = trajectory_timeout, token, True
        for target in (launch_target, lift_target):
            waypoint = MotionWaypoint()
            waypoint.command = ExecuteTrajectory.Goal.MOVEL
            waypoint.pose_position_m, waypoint.pose_quaternion_wxyz = to_pose(target)
            waypoint.velocity_percent = lift_velocity_percent
            waypoint.blend_radius_percent = lift_blend_radius_percent
            goal.waypoints.append(waypoint)

        with self.goal_lock:
            self.unknown_action = True
        future = self.trajectory_action.send_goal_async(goal)
        try:
            handle = self._wait_future(
                future, self.config["service_timeout_sec"],
                operation=f"ROS action /{self.arm}/execute_trajectory goal acceptance")
        except Exception:
            if not future.done():
                future.add_done_callback(self._cancel_late_goal)
            try:
                self.interrupt()
            except Exception:
                pass
            raise
        if not handle.accepted:
            with self.goal_lock:
                self.unknown_action = False
            raise ValueError("driver rejected the streaming lift trajectory")
        with self.goal_lock:
            self.active_goal = handle
        try:
            result_future = handle.get_result_async()
        except Exception:
            self.interrupt()
            raise

        started = time.monotonic()
        started_ns = self.node.get_clock().now().nanoseconds
        last_pose_poll = started
        clearance_started = None
        lift_started_stamp_ns = None
        last_vacuum_stamp = started_ns
        previous_holding = None
        consecutive_holding = 0
        consecutive_empty = 0
        latest_holding = None
        fresh_vacuum_samples = 0
        measured_lift_m = None
        branch = None
        appended = False
        cancel_sent = False
        deadline = started + trajectory_timeout + self.config["service_timeout_sec"]
        clearance_deadline = started + float(self.config["timeout_sec"])

        def append_branch(holding):
            home_waypoint = MotionWaypoint()
            home_waypoint.command = ExecuteTrajectory.Goal.MOVEJ
            home_waypoint.joint_degrees = home.tolist()
            home_waypoint.velocity_percent = home_velocity_percent
            home_waypoint.blend_radius_percent = home_blend_radius_percent if holding is True else 0
            waypoints = [home_waypoint]
            if holding is True:
                if via is not None:
                    via_waypoint = MotionWaypoint()
                    via_waypoint.command = ExecuteTrajectory.Goal.MOVEJ
                    via_waypoint.joint_degrees = via.tolist()
                    via_waypoint.velocity_percent = home_velocity_percent
                    via_waypoint.blend_radius_percent = via_blend
                    waypoints.append(via_waypoint)
                place_waypoint = MotionWaypoint()
                place_waypoint.command = ExecuteTrajectory.Goal.MOVEJ
                place_waypoint.joint_degrees = place.tolist()
                place_waypoint.velocity_percent = place_velocity_percent
                place_waypoint.blend_radius_percent = 0
                waypoints.append(place_waypoint)
            request = AppendTrajectoryWaypoints.Request()
            request.task_token, request.waypoints, request.final = token, waypoints, True
            response = self._service(self.append_trajectory, request)
            if not response.success or response.submitted_waypoints != len(waypoints):
                raise ValueError(response.message or "driver rejected the conditional home/place branch")

        try:
            while time.monotonic() < deadline:
                if cancel.is_set() and not cancel_sent:
                    cancel_sent = True
                    handle.cancel_goal_async()
                if result_future.done():
                    wrapped = result_future.result()
                    result = wrapped.result
                    if not appended:
                        with self.goal_lock:
                            self.unknown_action = False
                        raise ValueError("streaming lift ended before the measured lift gate was reached")
                    expected_count = (4 + int(via is not None)) if branch is True else 3
                    expected_final = place if branch is True else home
                    if (wrapped.status != GoalStatus.STATUS_SUCCEEDED or not result.success
                            or result.terminal_state != ExecuteTrajectory.Result.SUCCEEDED
                            or result.api2_status != 0 or result.completed_waypoints != expected_count):
                        with self.goal_lock:
                            self.unknown_action = False
                        api2_detail = (f" (API2 status {result.api2_status})"
                                       if result.api2_status != 0 else "")
                        raise MotionExecutionError(
                            "conditional lift/home/place trajectory did not complete its selected branch"
                            f"{api2_detail}: {result.message}",
                            api2_status=result.api2_status, command="EXECUTE_TRAJECTORY")
                    with self.goal_lock:
                        self.unknown_action = False
                    actual_joints = np.rad2deg(self._settled_joints())
                    if np.max(np.abs(actual_joints - expected_final)) > self.config.get(
                            "joint_tolerance_deg", .25):
                        label = "place" if branch is True else "home"
                        raise ValueError(f"conditional trajectory final joint readback does not match {label}")
                    return branch, self.current()

                if cancel.is_set():
                    continue
                with self.pose_lock:
                    pose_sample = self.pose_state
                    pose_received_at = self.pose_state_at
                now = time.monotonic()
                pose_freshness = min(.25, self.state_timeout_sec / 2)
                if ((pose_sample is None or now - pose_received_at >= pose_freshness)
                        and now - last_pose_poll >= .1):
                    last_pose_poll = now
                    try:
                        self._poll_motion_pose()
                    except Exception as error:
                        self.node.get_logger().debug(f"live BASE TCP feedback query failed: {error}")
                    with self.pose_lock:
                        pose_sample = self.pose_state
                        pose_received_at = self.pose_state_at
                if (pose_sample is not None and pose_received_at >= started
                        and now - pose_received_at < self.state_timeout_sec
                        and pose_sample[0] > started_ns):
                    achieved_height = pose_sample[1] - lift_start_z
                    measured_lift_m = achieved_height
                    movement_threshold = min(.005, minimum_lift_height_m / 4)
                    if achieved_height >= movement_threshold and lift_started_stamp_ns is None:
                        lift_started_stamp_ns = pose_sample[0]
                    if achieved_height >= minimum_lift_height_m and clearance_started is None:
                        clearance_started = now

                if clearance_started is None and now >= clearance_deadline:
                    if pose_sample is None:
                        detail = "no BASE TCP feedback was received"
                    else:
                        detail = (f"last measured Z delta={pose_sample[1] - lift_start_z:.3f} m, "
                                  f"sample age={max(0.0, now - pose_received_at):.3f} s")
                    raise TimeoutError(
                        "fresh BASE TCP feedback did not confirm the minimum lift height "
                        f"({detail}; required={minimum_lift_height_m:.3f} m)")

                if lift_started_stamp_ns is not None and branch is None:
                    with self.vacuum_lock:
                        state, received_at = self.vacuum_state, self.vacuum_state_at
                    stamp = state.get("stamp_ns") if state else None
                    holding = self._vacuum_holding(state, received_at)
                    new_sample = (type(stamp) is int and stamp > max(last_vacuum_stamp, lift_started_stamp_ns)
                                  and received_at >= started)
                    if new_sample:
                        fresh_vacuum_samples += 1
                        last_vacuum_stamp = stamp
                        if holding is None:
                            previous_holding, consecutive_holding, consecutive_empty = None, 0, 0
                            latest_holding = None
                        else:
                            consecutive_holding = (consecutive_holding + 1
                                                   if holding is previous_holding else 1)
                            consecutive_empty = consecutive_empty + 1 if holding is False else 0
                            previous_holding, latest_holding = holding, holding
                    elif holding is None:
                        previous_holding, consecutive_holding = None, 0
                        consecutive_empty = 0
                        latest_holding = None

                    confirmed_holding = latest_holding is True and consecutive_holding >= 2
                    confirmed_empty = latest_holding is False and consecutive_empty >= 2
                    if clearance_started is not None:
                        timed_out = now - clearance_started >= vacuum_confirm_timeout_sec
                        if confirmed_holding:
                            branch = True
                        elif confirmed_empty:
                            branch = False
                        elif timed_out:
                            branch = None
                        if confirmed_holding or confirmed_empty or timed_out:
                            route = "place" if branch is True else "home" if branch is False else "home_unknown"
                            self.node.get_logger().info(
                                f"lift transfer branch={route} measured_lift_m={measured_lift_m:.3f} "
                                f"minimum_lift_m={minimum_lift_height_m:.3f} "
                                f"vacuum_samples={fresh_vacuum_samples} "
                                f"wait_after_gate_sec={now - clearance_started:.3f}")
                            append_branch(branch)
                            appended = True

                time.sleep(.01)

            elapsed = time.monotonic() - started
            raise TimeoutError(
                f"ROS action /{self.arm}/execute_trajectory streaming result timed out after "
                f"{trajectory_timeout + self.config['service_timeout_sec']:g}s "
                f"(elapsed {elapsed:.3f}s); terminal outcome is unknown; retaining task lease")
        except Exception:
            if not result_future.done():
                cancel.set()
                try:
                    self.interrupt()
                except Exception:
                    pass
                result_future.add_done_callback(self._observe_late_result)
            raise
        finally:
            with self.goal_lock:
                self.active_goal = None

    def _cancel_late_goal(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                with self.goal_lock:
                    self.unknown_action = False
                return
            with self.goal_lock:
                self.active_goal = handle
            handle.cancel_goal_async()
            self.interrupt()
            result = handle.get_result_async()
            result.add_done_callback(self._observe_late_result)
        except Exception:
            # Keep the task lease quarantined until operator recovery.
            pass

    def _observe_late_result(self, future):
        try:
            future.result()
        except Exception:
            return
        with self.goal_lock:
            self.unknown_action = False
            self.active_goal = None

    def interrupt(self):
        with self.goal_lock:
            goal = self.active_goal
        if goal is not None:
            try:
                goal.cancel_goal_async()
            except Exception:
                pass
        if not self.stop_client.wait_for_service(timeout_sec=self.config["service_timeout_sec"]):
            raise TimeoutError(f"ROS service /{self.arm}/stop unavailable after "
                               f"{self.config['service_timeout_sec']:g}s; motion outcome remains unknown")
        future = self.stop_client.call_async(Trigger.Request())
        response = self._wait_future(future, self.config["service_timeout_sec"],
                                     operation=f"ROS service /{self.arm}/stop")
        if not response.success:
            raise ValueError("driver stop was not confirmed: " + response.message)

    def check_stop_drained(self, token):
        response = self._task_status(token)
        return not response.command_busy

