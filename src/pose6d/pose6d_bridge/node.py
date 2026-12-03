"""ROS RGB-D capture and bounded browser-facing pose review events."""

import base64
from collections import deque
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import struct
import threading
import time
import traceback
import uuid

import cv2
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from grasp_bridge.geometry import from_pose, transform
from grasp_bridge.node import GraspBridge, model, stamp_ns
from grasp_bridge.profiles import camera_identity, default_config_root, load_profile, read_yaml
from grasp_bridge.rgbd import image_array, rectify_color, register_depth, validate_timing
from grasp_protocol.wire import MAX_MESSAGE_BYTES, packb, unpackb
from pose6d.geometry import configured_transform, suction_pose, tcp_target
from pose6d.continuous import (MissedTargetCooldown, batch_rejection_summary, no_candidate_action,
                               select_highest_suction_candidate)
from pose6d.motion import MotionController, validate_config
from pose6d.observation import ObservationStore
from pose6d.scoring import assess_prepare_pose
from pose6d.suction_collision import check_suction_path
from pose6d.suction_screening import (classify_wapr_results, screen_suction_grasps,
                                      validate_suction_selection_config)
from .motion_ros import MotionRosPort
from .motion_io import MotionIoRuntime
from .native_ik import NativeIkSdkPort, tcp_targets
from .feeder_ros import FeederRosPort

WEB_EVENT_LIMIT = 8 * 1024 * 1024
VISION_LOG_MAX_BYTES = 10 * 1024 * 1024
VISION_LOG_BACKUPS = 5


class CandidateCheckUnavailable(ValueError):
    """An empty candidate set is caused by unavailable checks/configuration."""


def validate_continuous_config(config):
    if not isinstance(config, dict):
        raise ValueError("continuous_suction must be a mapping")
    defaults = {"miss_cooldown_cycles": 3, "miss_cooldown_distance_m": .04,
                "empty_scene_wait_sec": .75, "service_retry_wait_sec": 1.5,
                "maximum_consecutive_service_failures": 3}
    result = {**defaults, **config}
    if type(result["miss_cooldown_cycles"]) is not int or result["miss_cooldown_cycles"] < 1:
        raise ValueError("miss_cooldown_cycles must be a positive integer")
    if (type(result["maximum_consecutive_service_failures"]) is not int
            or result["maximum_consecutive_service_failures"] < 1):
        raise ValueError("maximum_consecutive_service_failures must be a positive integer")
    for key in ("miss_cooldown_distance_m", "empty_scene_wait_sec", "service_retry_wait_sec"):
        value = result[key]
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{key} must be positive and finite")
    agitation = config.get("agitation", {})
    if not isinstance(agitation, dict):
        raise ValueError("continuous_suction.agitation must be a mapping")
    agitation = {"enabled": False, "settle_sec": .5, "maximum_consecutive": 3,
                 "service_timeout_sec": 3.0, **agitation}
    if type(agitation["enabled"]) is not bool:
        raise ValueError("agitation.enabled must be boolean")
    if type(agitation["maximum_consecutive"]) is not int or agitation["maximum_consecutive"] < 1:
        raise ValueError("agitation.maximum_consecutive must be a positive integer")
    for key in ("settle_sec", "service_timeout_sec"):
        value = agitation[key]
        if (type(value) not in (int, float) or not math.isfinite(value)
                or value < 0 or (key == "service_timeout_sec" and value == 0)):
            raise ValueError(f"agitation.{key} has an invalid duration")
    result["agitation"] = agitation
    return result


def image_url(image):
    ok, encoded = cv2.imencode(".png", image)
    if not ok:
        raise ValueError("PNG encoding failed")
    return "data:image/png;base64," + base64.b64encode(encoded).decode("ascii")


class PoseBridge(Node):
    def __init__(self):
        super().__init__("pose6d_bridge")
        self.root = Path(default_config_root())
        self.capture_settings = read_yaml(self.root / "ros/grasp_bridge.yaml")
        self.settings = {**self.capture_settings, **read_yaml(self.root / "ros/pose6d_bridge.yaml")}
        self.profile = load_profile(self.root, self.settings["profile"], require_default_tool=False)
        self.inputs = {k: deque(maxlen=30) for k in ("color", "depth", "color_info", "depth_info", "joints")}
        self.lock = threading.Lock()
        self.busy = threading.Lock()
        self.store = ObservationStore()
        self.vision_log = Path(os.environ.get("REALMAN_LOG_ROOT", "/opt/rm65_ws/logs")) / "pose6d_vision" / "timings.jsonl"
        self.vision_log_lock = threading.Lock()
        self.continuous_cycle_log = (Path(os.environ.get("REALMAN_LOG_ROOT", "/opt/rm65_ws/logs"))
                                     / "pose6d_vision" / "continuous_cycles.jsonl")
        self.continuous_cycle_log_lock = threading.Lock()
        self.observation_owner = None
        self.owner_lock = threading.Lock()
        self.disconnected_clients = set()
        self.connected_clients = None  # Unknown until Web control's first socket snapshot.
        self.active_review_client = None
        self.motion_config = self.settings["motion"]
        self.continuous_config = validate_continuous_config(self.settings.get("continuous_suction", {}))
        self.continuous_lock = threading.RLock()
        self.continuous_stop = threading.Event()
        self.continuous_run = None
        self.continuous_last = {"type": "pose6d_continuous_status", "state": "idle", "run_id": "",
                                "cycle": 0, "success_count": 0, "miss_count": 0, "empty_count": 0,
                                "message": "持续吸取未运行"}
        wapr_reliability = self.settings.get("wapr_reliability", {})
        if not isinstance(wapr_reliability, dict):
            raise ValueError("wapr_reliability must be a mapping")
        minimum_within_group = wapr_reliability.get("minimum_within_group", 10.0)
        if (type(minimum_within_group) not in (int, float)
                or not math.isfinite(minimum_within_group) or minimum_within_group < 0):
            raise ValueError("wapr_reliability.minimum_within_group must be finite and non-negative")
        self.wapr_minimum_within_group = float(minimum_within_group)
        self.suction_selection_config = validate_suction_selection_config(
            self.settings.get("suction_selection", {}))
        configured_models = self.settings.get("models")
        if configured_models is None:
            configured_models = {self.settings["object_id"]: {
                "mesh_dir": self.settings["mesh_dir"], "mesh_file": "TexturedMeshSimplified.obj",
                "annotation_file": "eu_plug_grasps.json", "label": self.settings["object_id"]}}
        if not isinstance(configured_models, dict) or not configured_models:
            raise ValueError("pose6d models must be a nonempty mapping")
        self.models = {}
        for object_id, spec in configured_models.items():
            if (not isinstance(object_id, str) or not object_id or not isinstance(spec, dict)
                    or not isinstance(spec.get("mesh_dir"), str) or not isinstance(spec.get("mesh_file"), str)):
                raise ValueError("each pose6d model needs a mesh_dir and mesh_file")
            mesh_dir = Path(spec["mesh_dir"])
            mesh_path = mesh_dir / spec["mesh_file"]
            if not mesh_path.is_file():
                raise FileNotFoundError(f"mesh for {object_id} does not exist: {mesh_path}")
            annotation = None
            if spec.get("annotation_file"):
                annotation = json.loads((mesh_dir / spec["annotation_file"]).read_text(encoding="utf-8"))
                if (annotation.get("object_id") != spec.get("annotation_object_id", object_id)
                        or annotation.get("normal_convention") != "outward_surface"):
                    raise ValueError(f"suction annotation identity or normal convention mismatch for {object_id}")
            self.models[object_id] = {
                **spec, "mesh_dir": mesh_dir, "mesh_path": mesh_path, "annotation": annotation,
                "model_sha256": hashlib.sha256(mesh_path.read_bytes()).hexdigest(),
            }
        self.default_object_id = self.settings.get("default_object_id", self.settings.get("object_id"))
        if self.default_object_id not in self.models:
            raise ValueError("default_object_id must exist in configured pose6d models")
        self.settings["object_id"] = self.default_object_id
        configured_algorithms = self.settings.get("algorithms", {
            "foundationpose": {"label": "FoundationPose"}})
        if (not isinstance(configured_algorithms, dict) or not configured_algorithms
                or set(configured_algorithms) - {"foundationpose", "wapr"}
                or any(not isinstance(spec, dict) for spec in configured_algorithms.values())):
            raise ValueError("pose6d algorithms must map foundationpose and/or wapr to labels")
        self.algorithms = configured_algorithms
        self.default_algorithm = self.settings.get("default_algorithm", "foundationpose")
        if self.default_algorithm not in self.algorithms:
            raise ValueError("default_algorithm must exist in configured pose6d algorithms")
        self.mesh_hash = self.models[self.default_object_id]["model_sha256"]
        self.mesh_dir = self.models[self.default_object_id]["mesh_dir"]
        self.annotation = self.models[self.default_object_id]["annotation"]
        coordinate_arm = read_yaml(self.root / "ros/realman_coordinates.yaml")["robots"][self.profile["arm"]]
        self.selectable_tool_names = {self.profile["tool_name"], self.motion_config["tool_name"]}
        if not self.selectable_tool_names.issubset(coordinate_arm["tools"]):
            raise ValueError("pose6d tool choices must be registered in realman_coordinates.yaml")
        tool_pose = coordinate_arm["tools"][self.motion_config["tool_name"]]["pose"]
        self.ik_flange_tcp = from_pose(tool_pose["xyz_m"], tool_pose["quaternion_wxyz"])
        self.analytic_ik_port = NativeIkSdkPort(logger=self.get_logger())
        self.tf = Buffer(cache_time=Duration(seconds=60))
        self.listener = TransformListener(self.tf, self)
        self.events = self.create_publisher(String, "~/events", 10)
        self.command = self.create_subscription(String, "~/command", self.handle_command, 10)
        # RGB-D fragmentation can fill a small UDP socket and delay reliable
        # service replies. The control node uses its own Context/participant.
        self.motion_io = MotionIoRuntime()
        self.feeder_port = FeederRosPort(
            self.motion_io.node, self.continuous_config["agitation"]["service_timeout_sec"])
        self.motion_port = MotionRosPort(
            self.motion_io.node, self.profile["arm"], self.motion_config, self.settings["suction"],
            state_timeout_sec=self.capture_settings["maximum_joint_state_age_sec"],
            settle_sec=self.capture_settings["settle_sec"],
            max_joint_velocity_rad_sec=self.capture_settings["maximum_joint_velocity_rad_sec"],
            selectable_tool_names=self.selectable_tool_names,
        )
        self.motion = MotionController(self.motion_port, self.motion_config, self.settings["suction"])
        self.motion_stop = threading.Event()
        self.subs = []
        for key, cls, field in (("color", Image, "color_topic"), ("depth", Image, "depth_topic"),
                                ("color_info", CameraInfo, "color_info_topic"),
                                ("depth_info", CameraInfo, "depth_info_topic"), ("joints", JointState, "joint_topic")):
            self.subs.append(self.create_subscription(cls, self.profile[field],
                             lambda message, name=key: self.receive(name, message), qos_profile_sensor_data))
        self.motion_watchdog = threading.Thread(target=self.motion_watchdog_loop, daemon=True)
        self.motion_watchdog.start()
        self.frame_timer = self.create_timer(.2, self.publish_frames)
        self.get_logger().info("pose6d bridge ready")

    def destroy_node(self):
        self.continuous_stop.set()
        self.motion_stop.set()
        self.motion_io.close()
        return super().destroy_node()

    def publish_frames(self):
        """Read-only display telemetry; never calls the motion/settle pipeline."""
        configured_models = getattr(self, "models", {})
        default_object_id = getattr(self, "default_object_id", None)
        event = {"type": "pose6d_frames", "arm": self.profile["arm"],
                 "base_frame": self.profile["base_frame"],
                 "workspace_m": self.motion_config.get("workspace_m"), "available": False,
                 "pose6d_algorithms": [{"algorithm": algorithm, "label": spec.get("label", algorithm),
                                         "default": algorithm == getattr(self, "default_algorithm", "foundationpose")}
                                        for algorithm, spec in getattr(self, "algorithms", {}).items()],
                 "pose6d_models": [{"object_id": object_id, "label": model.get("label", object_id),
                                    "mesh_file": model.get("mesh_file"),
                                    "default": object_id == default_object_id}
                                   for object_id, model in configured_models.items()]}
        try:
            with self.motion_port.coordinate_lock:
                coordinates = self.motion_port.coordinates
                received = self.motion_port.coordinates_at
            if (coordinates is None or time.monotonic() - received > 2.5
                    or coordinates.get("tool_matched") is not True):
                raise ValueError("current controller tool state is missing, stale or unmatched")
            tf = self.tf.lookup_transform(self.profile["base_frame"], self.profile["flange_frame"], Time())
            stamp = int(tf.header.stamp.sec) * 1_000_000_000 + int(tf.header.stamp.nanosec)
            age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
            if stamp <= 0 or age > self.capture_settings["maximum_joint_state_age_sec"] or age < -.01:
                raise ValueError("current flange transform is stale")
            p, q = tf.transform.translation, tf.transform.rotation
            base_flange = from_pose([p.x, p.y, p.z], [q.w, q.x, q.y, q.z])
            tool = coordinates["tool"]
            event.update(available=True, tool_name=coordinates["current_tool"], timestamp_ns=str(stamp),
                         T_base_tcp=(base_flange @ from_pose(tool["xyz_m"], tool["quaternion_wxyz"])).tolist())
            calibration = self.profile["calibration_data"]
            if (calibration.get("calibration_id") and calibration.get("intrinsics_sha256")
                    and all(calibration.get(key) == self.profile[key] for key in
                            ("camera_serial", "mount_id", "flange_frame", "color_frame"))):
                event["T_base_camera_live"] = (base_flange @ transform(calibration["T_flange_color"])).tolist()
        except Exception as exc:
            event.update(available=False, message=str(exc))
        self.emit("", "", event)

    def receive(self, name, message):
        with self.lock:
            self.inputs[name].append(message)

    def emit(self, client_id, request_id, payload):
        message = {"client_id": client_id, "request_id": request_id, **payload}
        encoded = json.dumps(message, separators=(",", ":"), allow_nan=False)
        if len(encoded.encode("utf-8")) > WEB_EVENT_LIMIT:
            encoded = json.dumps({"client_id": client_id, "request_id": request_id, "type": "pose6d_error",
                                  "message": "result exceeds the Web event size limit"}, separators=(",", ":"))
        self.events.publish(String(data=encoded))

    def handle_command(self, message):
        try:
            command = json.loads(message.data)
            if not isinstance(command, dict) or command.get("type") not in (
                    "capture", "segment", "preview", "infer", "batch_infer", "batch_select",
                    "select_tool", "continuous_start", "continuous_stop", "continuous_status",
                    "prepare", "jog",
                    "auto_suction", "stop", "close", "heartbeat", "disconnect", "clients"):
                raise ValueError("unknown command")
            if command["type"] == "clients":
                self.reconcile_clients(command.get("client_ids"))
                return
            if command["type"] == "heartbeat":
                # Accept heartbeats from pages opened before this bridge update.
                return
            if command["type"] == "continuous_status":
                self.emit(command.get("client_id", ""), command.get("request_id", ""),
                          self.continuous_snapshot())
                return
            if command["type"] == "continuous_stop":
                try:
                    self.stop_continuous(command)
                except Exception as exc:
                    self.emit(command.get("client_id", ""), command.get("request_id", ""),
                              {"type": "pose6d_error", "message": str(exc)})
                return
            if command["type"] == "continuous_start":
                try:
                    worker, status = self.start_continuous(command)
                    self.emit(command["client_id"], command.get("request_id", ""), status)
                    worker.start()
                except Exception as exc:
                    self.emit(command.get("client_id", ""), command.get("request_id", ""),
                              {"type": "pose6d_error", "message": str(exc)})
                return
            if command["type"] in ("prepare", "jog", "auto_suction", "stop", "close", "heartbeat", "disconnect"):
                if command["type"] == "disconnect":
                    self.mark_disconnected(command.get("client_id", ""))
                elif command["type"] == "stop":
                    self.request_continuous_stop(command.get("client_id", ""), immediate=True)
                threading.Thread(target=self.run_motion_command, args=(command,), daemon=True).start()
                return
            if command["type"] == "select_tool":
                if not self.busy.acquire(blocking=False):
                    self.emit(command.get("client_id", ""), command.get("request_id", ""),
                              {"type": "pose6d_error", "message": "bridge busy"})
                    return
                with self.owner_lock:
                    self.active_review_client = command.get("client_id", "")
                threading.Thread(target=self.run_tool_selection, args=(command,), daemon=True).start()
                return
            if not self.busy.acquire(blocking=False):
                self.emit(command.get("client_id", ""), command.get("request_id", ""),
                          {"type": "pose6d_error", "message": "bridge busy"})
                return
            with self.owner_lock:
                self.active_review_client = command.get("client_id", "")
            threading.Thread(target=self.run_command, args=(command,), daemon=True).start()
        except Exception as exc:
            self.get_logger().warning(f"invalid pose6d command: {exc}")

    def continuous_snapshot(self):
        with self.continuous_lock:
            return dict(self.continuous_last)

    def start_continuous(self, command):
        client = command.get("client_id", "")
        if not isinstance(client, str) or not client:
            raise ValueError("client identity is required")
        object_id = command.get("object_id") or self.default_object_id
        if object_id not in self.models:
            raise ValueError("unknown 6D object selection")
        model = self.models[object_id]
        if model.get("annotation") is None or model.get("suction_enabled", True) is not True:
            raise ValueError("continuous suction requires an enabled suction annotation for this model")
        validate_config(self.motion_config, self.settings["suction"])
        if not self.busy.acquire(blocking=False):
            raise ValueError("pose6d bridge busy")
        try:
            with self.continuous_lock:
                if self.continuous_run and self.continuous_run.get("state") in (
                        "starting", "running", "stopping"):
                    raise ValueError("continuous suction is already running")
            with self.owner_lock:
                if self.observation_owner not in (None, client):
                    raise ValueError("the current pose review belongs to another client")
                if client in self.disconnected_clients or (
                        self.connected_clients is not None and client not in self.connected_clients):
                    raise ValueError("browser client disconnected")
            motion = self.motion.status()
            if motion.get("session_id") or motion.get("lease_retained"):
                raise ValueError("close the active suction motion session before starting continuous suction")
            self.motion.invalidate_review(client)
            run_id = uuid.uuid4().hex
            run = {"run_id": run_id, "request_id": command.get("request_id", ""),
                   "client_id": client, "object_id": object_id, "state": "running",
                   "cycle": 0, "success_count": 0, "miss_count": 0, "empty_count": 0,
                   "message": "持续吸取已启动", "target_instance_id": "", "worker": None,
                   "failed_stage": "", "failed_cycle": 0, "error_type": "",
                   "motion_cancel_reason": "", "agitation_count": 0,
                   "consecutive_agitations": 0, "candidate_reason": ""}
            with self.continuous_lock:
                self.continuous_stop.clear()
                self.continuous_run = run
                self.continuous_last = self._continuous_payload(run)
            with self.owner_lock:
                self.observation_owner = client
                self.active_review_client = client
            worker = threading.Thread(target=self.run_continuous, args=(run,), daemon=True,
                                      name=f"pose6d-continuous-{run_id[:8]}")
            run["worker"] = worker
            return worker, self._continuous_payload(run)
        except Exception:
            self.busy.release()
            raise

    @staticmethod
    def _continuous_payload(run):
        return {"type": "pose6d_continuous_status", **{
            key: run.get(key) for key in ("run_id", "state", "cycle", "success_count", "miss_count",
                                          "empty_count", "message", "stage", "target_instance_id",
                                          "cooled_count", "last_error", "error_type", "failed_stage",
                                          "failed_cycle", "motion_cancel_reason", "agitation_count",
                                          "consecutive_agitations", "candidate_reason", "agitation_pulse_ms") if key in run
        }}

    def _continuous_update(self, run, *, emit=True, **fields):
        with self.continuous_lock:
            if self.continuous_run is not run:
                return
            run.update(fields)
            payload = PoseBridge._continuous_payload(run)
            self.continuous_last = dict(payload)
        if emit:
            self.emit(run["client_id"], run["request_id"], payload)

    def request_continuous_stop(self, client, *, immediate=False):
        with self.continuous_lock:
            run = self.continuous_run
            if not run or run.get("state") not in ("starting", "running", "stopping"):
                return False
            if client and run["client_id"] != client:
                raise ValueError("continuous suction belongs to another client")
            self.continuous_stop.set()
            run["state"] = "stopping"
            run["message"] = ("正在中断当前运动" if immediate else "停止已请求：完成当前安全步骤后不再开始下一轮")
            payload = self._continuous_payload(run)
            self.continuous_last = dict(payload)
        self.emit(run["client_id"], run["request_id"], payload)
        return True

    def stop_continuous(self, command):
        run_id = command.get("run_id")
        with self.continuous_lock:
            run = self.continuous_run
            if not run or run.get("run_id") != run_id:
                raise ValueError("continuous suction run identity mismatch")
        self.request_continuous_stop(command.get("client_id", ""))

    def agitate_continuous(self, run):
        """One fixed-duration pulse, followed by a fresh-scene boundary."""
        config = self.continuous_config["agitation"]
        if self.continuous_stop.is_set():
            return False
        if run.get("consecutive_agitations", 0) >= config["maximum_consecutive"]:
            raise ValueError(f"连续柔振 {config['maximum_consecutive']} 次后仍无合适位姿，请检查物料")
        motion = self.motion.status()
        if motion.get("session_id") or motion.get("lease_retained"):
            raise ValueError("柔振前仍有未关闭的运动会话")
        self._continuous_update(run, stage="agitation_check", message="有物料但无合适位姿，检查柔振条件")
        read_timeout = self.motion_config.get("read_service_timeout_sec", self.motion_config["service_timeout_sec"])
        ttl = max(self.motion_config["lease_ttl_sec"], self.motion_config["timeout_sec"] +
                  2 * read_timeout + 2 * config["service_timeout_sec"] + 2)
        token = self.motion_port.acquire(f"pose6d-agitation:{run['run_id']}", ttl)
        try:
            self.motion_port.assert_feeder_clear()
            self.motion_port.renew(token, ttl)
            if self.continuous_stop.is_set():
                return False
            self.motion.invalidate_review(run["client_id"])
            self.store.clear()
            self._continuous_update(run, stage="agitating", message="有物料但无合适位姿，触发柔振")
            try:
                response = self.feeder_port.trigger(self.continuous_stop)
            except InterruptedError:
                if self.continuous_stop.is_set():
                    return False
                raise
            pulse_sec = response["pulse_ms"] / 1000
            run["agitation_count"] = run.get("agitation_count", 0) + 1
            run["consecutive_agitations"] = run.get("consecutive_agitations", 0) + 1
            self._continuous_update(run, stage="agitating", agitation_pulse_ms=response["pulse_ms"],
                                    message=f"已发送第 {run['agitation_count']} 次柔振（{response['pulse_ms']} ms）")
            pulse_end = time.monotonic() + pulse_sec
            next_renew = time.monotonic() + ttl / 3
            while time.monotonic() < pulse_end:
                if time.monotonic() >= next_renew:
                    self.motion_port.renew(token, ttl)
                    next_renew = time.monotonic() + ttl / 3
                # Stop does not retract a sent pulse. Finish its timing before
                # releasing the arm lease, then skip the next capture.
                time.sleep(min(.05, max(0., pulse_end - time.monotonic())))
            self._continuous_update(run, stage="agitation_settling",
                                    message=f"柔振已结束，等待物料稳定 {config['settle_sec']:g} 秒")
            settle_end = time.monotonic() + config["settle_sec"]
            while not self.continuous_stop.is_set() and time.monotonic() < settle_end:
                if time.monotonic() >= next_renew:
                    self.motion_port.renew(token, ttl)
                    next_renew = time.monotonic() + ttl / 3
                self.continuous_stop.wait(min(.05, max(0., settle_end - time.monotonic())))
            return True
        finally:
            self.motion_port.release(token)

    def run_continuous(self, run):
        client, request_id, object_id = run["client_id"], run["request_id"], run["object_id"]
        cooldown = MissedTargetCooldown(
            cycles=self.continuous_config["miss_cooldown_cycles"],
            distance_m=self.continuous_config["miss_cooldown_distance_m"],
        )
        consecutive_service_failures = 0
        fault = None
        cycle_timing = None
        try:
            while not self.continuous_stop.is_set():
                cycle = run["cycle"] + 1
                cycle_timing = PoseBridge._start_continuous_cycle_timing(run, cycle, object_id)
                self._continuous_update(run, cycle=cycle, stage="capture", target_instance_id="",
                                        cooled_count=0, last_error="", candidate_reason="", message=f"第 {cycle} 轮：采集新帧")
                try:
                    capture_started = time.perf_counter()
                    self.motion.invalidate_review(client)
                    capture = self.capture(object_id)
                    PoseBridge._record_cycle_stage_time(cycle_timing, "capture_ms", capture_started)
                    observation_id = capture["observation_id"]
                    cycle_timing["observation_id"] = observation_id
                    if capture.get("T_base_camera") is None:
                        raise ValueError(f"capture-time hand-eye transform is unavailable: {capture.get('calibration')}")
                    self.emit(client, request_id, {**capture, "run_id": run["run_id"], "cycle": cycle})
                    self._continuous_update(run, stage="segment", message=f"第 {cycle} 轮：YOLO 检测和 SAM2 分割")
                    PoseBridge._start_cycle_stage(cycle_timing, "segment")
                    segment_started = time.perf_counter()
                    instances = self.segment({"observation_id": observation_id, "request_id": request_id},
                                             client, run_id=run["run_id"], cycle=cycle)
                    PoseBridge._record_cycle_stage_time(cycle_timing, "segment_ms", segment_started)
                    self.emit(client, request_id, {**instances, "run_id": run["run_id"], "cycle": cycle})
                    detection_rows = instances.get("detections", [])
                    valid_instances = [item for item in detection_rows
                                       if item.get("status") == "ok" and int(item.get("valid_depth_pixels", 0)) >= 4]
                    cycle_timing["detection_count"] = len(detection_rows)
                    cycle_timing["valid_instance_count"] = len(valid_instances)
                    for key, value in (instances.get("timings") or {}).items():
                        if isinstance(value, (int, float)) and math.isfinite(value):
                            cycle_timing["vision_timings_ms"][key] = round(float(value), 2)
                    run["cycle"] = cycle
                    if not valid_instances:
                        consecutive_service_failures = 0
                        run["empty_count"] += 1
                        self._continuous_update(run, stage="no_target",
                                                message=f"第 {cycle} 轮：没有有效分割目标，等待后重新采集")
                        PoseBridge._finish_continuous_cycle_timing(self, cycle_timing, "empty_scene")
                        cycle_timing = None
                        self.continuous_stop.wait(self.continuous_config["empty_scene_wait_sec"])
                        continue

                    self._continuous_update(run, stage="wapr_batch",
                                            message=f"第 {cycle} 轮：WAPR batch 解算 {len(valid_instances)} 个实例")
                    PoseBridge._start_cycle_stage(cycle_timing, "wapr_batch")
                    batch_started = time.perf_counter()
                    batch = self.batch_infer({"observation_id": observation_id, "object_id": object_id}, client)
                    PoseBridge._record_cycle_stage_time(cycle_timing, "batch_infer_ms", batch_started)
                    batch_timings = batch.get("timings") or {}
                    cycle_timing["batch_instance_count"] = int(batch.get("instance_count", len(valid_instances)))
                    for source, target in (("round_trip_ms", "wapr_round_trip_ms"),
                                           ("registration_ms", "wapr_registration_ms"),
                                           ("local_suction_screening_ms", "local_suction_screening_ms"),
                                           ("bridge_postprocess_ms", "bridge_postprocess_ms")):
                        value = batch_timings.get(source)
                        if isinstance(value, (int, float)) and math.isfinite(value):
                            cycle_timing["batch_timings_ms"][target] = round(float(value), 2)
                    self.emit(client, request_id, {**batch, "run_id": run["run_id"], "cycle": cycle})
                    observation = self.store.get(observation_id)
                    PoseBridge._start_cycle_stage(cycle_timing, "candidate_filter")
                    filter_started = time.perf_counter()
                    eligible, cooled_count = cooldown.filter_batch(
                        batch.get("results", []), observation.get("T_base_camera"), cycle)
                    candidate_action = no_candidate_action(batch.get("results", []), cooled_count) if not eligible else "pick"
                    PoseBridge._record_cycle_stage_time(cycle_timing, "candidate_filter_ms", filter_started)
                    cycle_timing["eligible_candidate_count"] = len(eligible)
                    cycle_timing["cooled_candidate_count"] = cooled_count
                    cycle_timing["candidate_action"] = candidate_action
                    if candidate_action == "unavailable":
                        raise CandidateCheckUnavailable(
                            f"吸取检查/配置不可用，未触发柔振；{batch_rejection_summary(batch.get('results', []))}")
                    if candidate_action == "retry":
                        raise ValueError("WAPR 位姿结果失败或不完整，重新采集；未触发柔振")
                    consecutive_service_failures = 0
                except CandidateCheckUnavailable:
                    raise
                except Exception as exc:
                    consecutive_service_failures += 1
                    self._continuous_update(
                        run, stage="vision_retry", last_error=f"{type(exc).__name__}: {exc}",
                        message=(f"视觉服务或采集失败 {consecutive_service_failures}/"
                                 f"{self.continuous_config['maximum_consecutive_service_failures']}：{exc}"),
                    )
                    if consecutive_service_failures >= self.continuous_config["maximum_consecutive_service_failures"]:
                        raise ValueError(f"连续视觉/采集失败达到上限：{type(exc).__name__}: {exc}") from exc
                    cycle_timing["error_type"] = type(exc).__name__
                    cycle_timing["error"] = str(exc)[:512]
                    PoseBridge._finish_continuous_cycle_timing(self, cycle_timing, "retry")
                    cycle_timing = None
                    self.continuous_stop.wait(self.continuous_config["service_retry_wait_sec"])
                    continue

                run["cooled_count"] = cooled_count
                if not eligible:
                    run["empty_count"] += 1
                    message = (f"第 {cycle} 轮：{cooled_count} 个可吸目标处于失败冷却期，等待重新采集"
                               if cooled_count else
                               f"第 {cycle} 轮：没有可选目标；{batch_rejection_summary(batch.get('results', []))}；等待重新采集")
                    self._continuous_update(run, stage="no_candidate", candidate_reason=candidate_action, message=message)
                    agitation = self.continuous_config.get("agitation", {})
                    if candidate_action == "agitate" and agitation.get("enabled") is True:
                        PoseBridge._start_cycle_stage(cycle_timing, "agitation")
                        agitation_started = time.perf_counter()
                        if self.agitate_continuous(run):
                            cooldown = MissedTargetCooldown(
                                cycles=self.continuous_config["miss_cooldown_cycles"],
                                distance_m=self.continuous_config["miss_cooldown_distance_m"],
                            )
                        PoseBridge._record_cycle_stage_time(cycle_timing, "agitation_ms", agitation_started)
                        PoseBridge._finish_continuous_cycle_timing(self, cycle_timing, "no_candidate")
                        cycle_timing = None
                        continue
                    PoseBridge._finish_continuous_cycle_timing(self, cycle_timing, "no_candidate")
                    cycle_timing = None
                    self.continuous_stop.wait(self.continuous_config["empty_scene_wait_sec"])
                    continue

                run["consecutive_agitations"] = 0
                PoseBridge._start_cycle_stage(cycle_timing, "select_target")
                selection_started = time.perf_counter()
                selected = select_highest_suction_candidate(eligible)
                instance_id = selected["instance_id"]
                grasp_id = selected["suction_grasp_id"]
                run["target_instance_id"] = instance_id
                cycle_timing["target_instance_id"] = instance_id
                cycle_timing["target_grasp_id"] = grasp_id
                screening_note = (f"；screening={selected['screening_status']}（诊断信息）"
                                  if selected.get("screening_status") != "pass_screening" else "")
                contact_z_mm = selected["suction_contact_z_base_m"] * 1000.0
                self._continuous_update(run, stage="select_target",
                                        message=(f"第 {cycle} 轮：按 BASE 接触点 Z {contact_z_mm:.1f} mm 优先选择 "
                                                 f"{instance_id} / 吸取位 {grasp_id}"
                                                 f"{screening_note}"))
                if self.continuous_stop.is_set():
                    PoseBridge._finish_continuous_cycle_timing(self, cycle_timing, "stopped")
                    cycle_timing = None
                    break
                pose_result = self.select_batch_result(
                    {"observation_id": observation_id, "instance_id": instance_id}, client)
                self.emit(client, request_id, {**pose_result, "run_id": run["run_id"], "cycle": cycle})
                self._continuous_update(run, stage="prepare", message=f"第 {cycle} 轮：移动到吸取准备位")
                PoseBridge._record_cycle_stage_time(cycle_timing, "select_target_ms", selection_started)

                def feedback(event, current_cycle=cycle):
                    self.emit(client, request_id, {**event, "run_id": run["run_id"], "cycle": current_cycle})

                PoseBridge._start_cycle_stage(cycle_timing, "prepare")
                prepare_started = time.perf_counter()
                prepared = self.motion.prepare({
                    "client_id": client, "observation_id": observation_id,
                    "result_id": pose_result["result_id"], "grasp_id": grasp_id,
                }, feedback, automatic=True)
                PoseBridge._record_cycle_stage_time(cycle_timing, "prepare_ms", prepare_started)
                session_id = prepared["session_id"]
                self._continuous_update(run, stage="suction", message=f"第 {cycle} 轮：接近、吸取、提升并验证真空")
                PoseBridge._start_cycle_stage(cycle_timing, "auto_suction")
                auto_suction_started = time.perf_counter()
                result = self.motion.auto_suction({"client_id": client, "session_id": session_id}, feedback)
                PoseBridge._record_cycle_stage_time(cycle_timing, "auto_suction_ms", auto_suction_started)
                motion_timing_snapshot = getattr(self.motion, "automatic_timing_snapshot", lambda: {})()
                for key, value in motion_timing_snapshot.items():
                    if isinstance(value, (int, float)) and math.isfinite(value):
                        cycle_timing["motion_timings_ms"][key] = round(float(value), 2)
                if result.get("state") == "completed":
                    run["success_count"] += 1
                    cycle_timing["outcome"] = "placed"
                    self._continuous_update(run, stage="close_cycle", message=f"第 {cycle} 轮：已放置并回初始位，关闭运动会话")
                elif result.get("state") == "missed":
                    run["miss_count"] += 1
                    cycle_timing["outcome"] = "missed"
                    cooldown.add(np.asarray(selected["T_base_object"], dtype=np.float64)[:3, 3], cycle)
                    self._continuous_update(run, stage="close_cycle",
                                            message=(f"第 {cycle} 轮：未吸住，已回初始位；该目标冷却 "
                                                     f"{cooldown.cycles} 轮"))
                else:
                    raise ValueError(f"automatic suction ended in unexpected state: {result.get('state')}")
                PoseBridge._start_cycle_stage(cycle_timing, "close_session")
                close_started = time.perf_counter()
                closed = self.motion.close_completed(client, session_id)
                PoseBridge._record_cycle_stage_time(cycle_timing, "close_session_ms", close_started)
                feedback(closed)
                self._continuous_update(run, stage="cycle_complete",
                                        message=f"第 {cycle} 轮完成；准备开始下一轮")
                PoseBridge._finish_continuous_cycle_timing(
                    self, cycle_timing, "success" if cycle_timing["outcome"] == "placed" else "miss")
                cycle_timing = None
                self.continuous_stop.wait(.2)
        except Exception as exc:
            failed_stage = run.get("stage", "")
            failed_cycle = run.get("cycle", 0)
            error_type = type(exc).__name__
            fault = f"{error_type}: {exc}"
            motion = self.motion.status()
            if cycle_timing is not None:
                cycle_timing["error_type"] = error_type
                cycle_timing["error"] = str(exc)[:512]
                snapshot = getattr(self.motion, "automatic_timing_snapshot", lambda: {})()
                for key, value in snapshot.items():
                    if isinstance(value, (int, float)) and math.isfinite(value):
                        cycle_timing["motion_timings_ms"][key] = round(float(value), 2)
                PoseBridge._finish_continuous_cycle_timing(self, cycle_timing, "fault")
                cycle_timing = None
            cancel_reason = motion.get("cancel_reason")
            if cancel_reason and cancel_reason not in fault:
                fault = f"{fault}; motion cancel reason: {cancel_reason}"
            traceback_text = "".join(
                traceback.format_exception(type(exc), exc, exc.__traceback__)
            ).rstrip()
            self.get_logger().error(
                f"continuous suction fault run={run['run_id']} "
                f"cycle={failed_cycle} stage={failed_stage} "
                f"target={run.get('target_instance_id', '')}:\n"
                f"{traceback_text}"
            )
            self._continuous_update(
                run,
                state="fault",
                stage="fault",
                last_error=fault,
                error_type=error_type,
                failed_stage=failed_stage,
                failed_cycle=failed_cycle,
                motion_cancel_reason=cancel_reason or "",
                message=(f"持续吸取已暂停（第 {failed_cycle} 轮 / "
                         f"{failed_stage}）：{fault}"),
            )
            if motion.get("session_id") or motion.get("lease_retained"):
                self.emit(client, request_id, {"type": "pose6d_error", "message": fault,
                                               "motion": motion, "run_id": run["run_id"]})
        finally:
            if self.continuous_stop.is_set() and fault is None:
                self._continuous_update(run, state="stopped", stage="stopped",
                                        message="持续吸取已停止；当前运动周期已安全结束")
            try:
                motion = self.motion.status()
                if motion.get("session_id") and motion.get("state") in ("completed", "missed"):
                    self.motion.close_completed(client, motion["session_id"])
                elif not motion.get("session_id"):
                    self.motion.invalidate_review(client)
            except Exception as exc:
                if fault is None:
                    error_type = type(exc).__name__
                    fault = f"{error_type}: {exc}"
                    traceback_text = "".join(
                        traceback.format_exception(type(exc), exc, exc.__traceback__)
                    ).rstrip()
                    self.get_logger().error(
                        f"continuous suction cleanup fault run={run['run_id']}:\n"
                        f"{traceback_text}"
                    )
                    self._continuous_update(run, state="fault", stage="fault", last_error=fault,
                                            error_type=error_type,
                                            failed_stage=run.get("stage", "cleanup"),
                                            failed_cycle=run.get("cycle", 0),
                                            message=f"持续吸取清理失败：{fault}")
            with self.owner_lock:
                disconnected = client in self.disconnected_clients or (
                    self.connected_clients is not None and client not in self.connected_clients)
                if self.active_review_client == client:
                    self.active_review_client = None
                if disconnected and self.observation_owner == client:
                    self.observation_owner = None
                elif self.observation_owner is None:
                    self.observation_owner = client
            if disconnected:
                self.motion.detach(client)
                self.store.clear()
            self.busy.release()

    def run_command(self, command):
        client, request_id = command.get("client_id", ""), command.get("request_id", "")
        with self.owner_lock:
            already_disconnected = client in self.disconnected_clients or (
                self.connected_clients is not None and client not in self.connected_clients)
            if not already_disconnected:
                self.active_review_client = client
        try:
            if already_disconnected:
                raise ValueError("browser client disconnected")
            if not isinstance(client, str) or not client:
                raise ValueError("client identity is required")
            if command["type"] == "capture":
                with self.owner_lock:
                    old_owner = self.observation_owner
                if old_owner not in (None, client):
                    raise ValueError("the current pose review belongs to another client")
                self.motion.invalidate_review(client)
                with self.owner_lock:
                    self.observation_owner = None
                if self.motion.status().get("lease_retained"):
                    raise ValueError("close the active suction motion session before capturing a new frame")
                result = self.capture(command.get("object_id"))
                with self.owner_lock:
                    if client not in self.disconnected_clients:
                        self.observation_owner = client
            else:
                with self.owner_lock:
                    current_owner = self.observation_owner
                if client != current_owner:
                    raise ValueError("observation belongs to a different client")
                if self.motion.status().get("lease_retained") and command["type"] != "preview":
                    raise ValueError("close the active suction motion session before changing the mask")
                if command["type"] != "preview":
                    self.motion.invalidate_review(client)
                if command["type"] == "segment":
                    result = self.segment(command, client)
                elif command["type"] == "preview":
                    result = self.instance_preview(command)
                elif command["type"] == "batch_infer":
                    result = self.batch_infer(command, client)
                elif command["type"] == "batch_select":
                    result = self.select_batch_result(command, client)
                else:
                    result = self.infer(command, client)
            self.emit(client, request_id, result)
        except Exception as exc:
            self.get_logger().warning(f"pose6d {command['type']} failed: {exc}")
            self.emit(client, request_id, {"type": "pose6d_error", "message": str(exc)})
        finally:
            with self.owner_lock:
                disconnected = client in self.disconnected_clients
                self.disconnected_clients.discard(client)
                if self.active_review_client == client:
                    self.active_review_client = None
                if disconnected and self.observation_owner == client:
                    self.observation_owner = None
            if disconnected:
                self.motion.detach(client)
                self.store.clear()
            self.busy.release()

    def run_tool_selection(self, command):
        client, request_id = command.get("client_id", ""), command.get("request_id", "")
        with self.owner_lock:
            disconnected = client in self.disconnected_clients or (
                self.connected_clients is not None and client not in self.connected_clients)
            current_owner = self.observation_owner
            if not disconnected:
                self.active_review_client = client
        try:
            if disconnected:
                raise ValueError("browser client disconnected")
            if current_owner not in (None, client):
                raise ValueError("the current pose review belongs to another client")
            result = self.motion.select_tool(client, command.get("tool_name"), self.selectable_tool_names)
            with self.owner_lock:
                if self.observation_owner == client:
                    self.observation_owner = None
            self.emit(client, request_id, result)
        except Exception as exc:
            self.get_logger().warning(f"pose6d select_tool failed: {exc}")
            self.emit(client, request_id, {"type": "pose6d_error", "message": str(exc)})
        finally:
            with self.owner_lock:
                self.disconnected_clients.discard(client)
                if self.active_review_client == client:
                    self.active_review_client = None
            self.busy.release()

    def motion_watchdog_loop(self):
        while rclpy.ok() and not self.motion_stop.is_set():
            try:
                error = self.motion.tick()
                if error is not None:
                    traceback_text = "".join(
                        traceback.format_exception(
                            type(error), error, error.__traceback__
                        )
                    ).rstrip()
                    self.get_logger().error(
                        "pose6d motion watchdog cancelled the session "
                        "after an exception:\n"
                        f"{traceback_text}"
                    )
            except Exception as exc:
                traceback_text = "".join(
                    traceback.format_exception(
                        type(exc), exc, exc.__traceback__
                    )
                ).rstrip()
                self.get_logger().error(
                    "pose6d motion watchdog failed while handling a session:\n"
                    f"{traceback_text}"
                )
            self.motion_stop.wait(.1)

    def run_motion_command(self, command):
        client, request_id = command.get("client_id", ""), command.get("request_id", "")
        kind = command.get("type")
        try:
            if not isinstance(client, str) or not client:
                raise ValueError("client identity is required")
            feedback = lambda event: self.emit(client, request_id, event)
            if kind == "prepare":
                result = self.motion.prepare(command, feedback)
            elif kind == "jog":
                result = self.motion.jog(command, feedback)
            elif kind == "auto_suction":
                result = self.motion.auto_suction(command, feedback)
            elif kind in ("stop", "close"):
                result = self.motion.stop(client, command.get("session_id"))
                if kind == "close":
                    self.mark_disconnected(client)
            elif kind == "heartbeat":
                return
            elif kind == "disconnect":
                self.mark_disconnected(client)
                return
            else:
                raise ValueError("unknown motion command")
            self.emit(client, request_id, result)
        except Exception as exc:
            self.get_logger().warning(f"pose6d motion {kind} failed: {exc}")
            payload = {"type": "pose6d_error", "message": str(exc), "motion": self.motion.status()}
            # Surface the controller/SDK API2 code so the browser can explain the
            # precise failure reason (for example an inverse-kinematics error).
            api2_status = getattr(exc, "api2_status", 0)
            if isinstance(api2_status, int) and api2_status != 0:
                payload["api2_status"] = api2_status
                payload["api2_command"] = getattr(exc, "command", "") or kind
            self.emit(client, request_id, payload)

    def mark_disconnected(self, client):
        with self.continuous_lock:
            run = self.continuous_run
            continuous_owner = bool(run and run.get("client_id") == client
                                    and run.get("state") in ("starting", "running", "stopping"))
        if continuous_owner:
            with self.owner_lock:
                self.disconnected_clients.add(client)
            self.request_continuous_stop(client)
            return
        clear_observation = False
        with self.owner_lock:
            if self.active_review_client == client:
                self.disconnected_clients.add(client)
            if self.observation_owner == client:
                self.observation_owner = None
                clear_observation = True
        if clear_observation:
            self.store.clear()
        self.motion.detach(client)

    def reconcile_clients(self, client_ids):
        """Release orphan reviews by socket membership, never observation age."""
        if (not isinstance(client_ids, list) or len(client_ids) > 128
                or any(not isinstance(client, str) or not client for client in client_ids)):
            raise ValueError("invalid connected client snapshot")
        with self.owner_lock:
            self.connected_clients = set(client_ids)
            missing = {self.observation_owner, self.active_review_client} - self.connected_clients - {None}
            clear_observation = self.observation_owner in missing
            if self.active_review_client in missing:
                self.disconnected_clients.add(self.active_review_client)
            if self.observation_owner in missing:
                self.observation_owner = None
        if clear_observation:
            self.store.clear()
        for client in missing:
            # Detach the review without interrupting an in-flight command.
            threading.Thread(target=self.run_motion_command,
                             args=({"type": "disconnect", "client_id": client},), daemon=True).start()

    def lookup(self, parent, child, timestamp):
        tf = self.tf.lookup_transform(parent, child, Time(nanoseconds=timestamp), timeout=Duration(seconds=.25))
        p, q = tf.transform.translation, tf.transform.rotation
        return from_pose([p.x, p.y, p.z], [q.w, q.x, q.y, q.z])

    def capture(self, object_id=None):
        settings = getattr(self, "settings", {})
        object_id = object_id or getattr(self, "default_object_id", settings.get("object_id"))
        models = getattr(self, "models", {})
        model_spec = models.get(object_id)
        if models and model_spec is None:
            raise ValueError("unknown 6D object selection")
        deadline = time.monotonic() + self.capture_settings["capture_timeout_sec"]
        not_before = self.get_clock().now().nanoseconds
        problem = "waiting for RGB-D and stationary arm"
        while time.monotonic() < deadline:
            try:
                with self.lock:
                    streams = {k: list(v) for k, v in self.inputs.items()}
                now = self.get_clock().now().nanoseconds
                # Reuse the existing settle checks without invoking its planning pipeline.
                missing = [name for name, samples in streams.items() if not samples]
                if missing:
                    raise ValueError(f"waiting for sensor input: missing {', '.join(missing)}")
                if not GraspBridge.stopped(self, streams["joints"], now):
                    raise ValueError("arm is moving or joint feedback is stale")
                joint_positions_rad = np.asarray(streams["joints"][-1].position, dtype=np.float64)
                if joint_positions_rad.shape != (6,) or not np.isfinite(joint_positions_rad).all():
                    raise ValueError("joint feedback must contain six finite radians")
                color = streams["color"][-1]
                stamp = stamp_ns(color)
                if stamp < not_before:
                    raise ValueError("waiting for a new image")
                depth, ci, di = [min(streams[k], key=lambda item: abs(stamp_ns(item) - stamp))
                                 for k in ("depth", "color_info", "depth_info")]
                if stamp_ns(depth) < not_before:
                    raise ValueError("waiting for a new depth image")
                validate_timing([stamp_ns(item) for item in (color, depth, ci, di)], now,
                                skew_sec=self.capture_settings["maximum_pair_skew_sec"],
                                age_sec=self.capture_settings["maximum_capture_age_sec"])
                cm, dm = model(ci), model(di)
                if (cm.frame != self.profile["color_frame"] or color.header.frame_id != cm.frame
                        or dm.frame != self.profile["depth_frame"] or depth.header.frame_id != dm.frame):
                    raise ValueError("camera frame mismatch")
                calibration = self.profile["calibration_data"]
                if calibration.get("intrinsics_sha256") and camera_identity(cm) != calibration["intrinsics_sha256"]:
                    raise ValueError("camera intrinsics differ from hand-eye calibration")
                cd = self.lookup(cm.frame, dm.frame, stamp_ns(depth))
                bgr = rectify_color(image_array(color), cm)
                aligned = register_depth(image_array(depth, depth=True), dm, cm, cd).astype(np.float32)
                rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                base_camera, detail = self.base_camera(stamp)
                oid = self.store.freeze(rgb=rgb, depth_m=aligned, K=cm.K, timestamp_ns=stamp,
                                        camera_frame=cm.frame, T_base_camera=base_camera, object_id=object_id,
                                        joint_positions_rad=joint_positions_rad)
                depth_display = cv2.applyColorMap(cv2.convertScaleAbs(aligned, alpha=255 / 1.0), cv2.COLORMAP_TURBO)
                depth_display[aligned == 0] = 0
                return {"type": "pose6d_capture", "observation_id": oid, "timestamp_ns": str(stamp),
                        "camera_frame": cm.frame, "profile": self.settings["profile"],
                        "rgb": image_url(bgr), "depth": image_url(depth_display),
                        "width": rgb.shape[1], "height": rgb.shape[0], "calibration": detail,
                        "T_base_camera": base_camera.tolist() if base_camera is not None else None,
                        "base_frame": self.profile["base_frame"],
                        "workspace_m": self.motion_config.get("workspace_m"),
                        "object_id": object_id,
                        "model_sha256": model_spec["model_sha256"] if model_spec else getattr(self, "mesh_hash", ""),
                        "object_label": model_spec.get("label", object_id) if model_spec else object_id}
            except Exception as exc:
                problem = str(exc)
            time.sleep(.02)
        raise TimeoutError("capture failed: " + problem)

    def base_camera(self, stamp):
        cal = self.profile["calibration_data"]
        try:
            if any(cal.get(key) != self.profile[key] for key in ("camera_serial", "mount_id", "flange_frame", "color_frame")):
                raise ValueError("hand-eye camera identity mismatch")
            if not cal.get("calibration_id") or not cal.get("intrinsics_sha256"):
                raise ValueError("hand-eye calibration is incomplete")
            return self.lookup(self.profile["base_frame"], self.profile["flange_frame"], stamp) @ transform(cal["T_flange_color"]), "available"
        except Exception as exc:
            return None, str(exc)

    def _vision_call(self, uri, service, expected_hash, request, timeout_sec):
        from websockets.sync.client import connect

        started = time.perf_counter()
        with connect(uri, open_timeout=self.settings["vision_connect_timeout_sec"],
                     max_size=MAX_MESSAGE_BYTES, compression=None) as ws:
            hello = unpackb(ws.recv(timeout=self.settings["vision_connect_timeout_sec"]))
            if (hello.get("type") != "hello" or hello.get("version") != 1 or not hello.get("ready")
                    or hello.get("service") != service or hello.get("model_sha256") != expected_hash):
                raise ValueError(f"{service} backend identity or readiness mismatch")
            ws.send(packb(request))
            response = unpackb(ws.recv(timeout=timeout_sec))
        elapsed_ms = (time.perf_counter() - started) * 1000.0
        if not isinstance(response, dict):
            raise ValueError(f"{service} returned an invalid response")
        if (response.get("request_id") != request["request_id"]
                or response.get("observation_id") != request["observation_id"]):
            raise ValueError(f"{service} response identity mismatch")
        if response.get("type") != "result":
            raise ValueError(response.get("message", f"{service} inference failed"))
        if response.get("model_sha256") != expected_hash:
            raise ValueError(f"{service} response model identity mismatch")
        return response, elapsed_ms

    @staticmethod
    def _record_timing_jsonl(path, lock, record):
        path.parent.mkdir(parents=True, exist_ok=True, mode=0o755)
        os.chmod(path.parent, 0o755)
        payload = json.dumps({"timestamp_utc": datetime.now(timezone.utc).isoformat(), **record},
                             separators=(",", ":"), allow_nan=False) + "\n"
        with lock:
            encoded = payload.encode("utf-8")
            if path.exists() and path.stat().st_size + len(encoded) > VISION_LOG_MAX_BYTES:
                for index in range(VISION_LOG_BACKUPS - 1, 0, -1):
                    source = path.with_name(f"{path.name}.{index}")
                    if source.exists():
                        destination = path.with_name(f"{path.name}.{index + 1}")
                        source.replace(destination)
                        os.chmod(destination, 0o644)
                path.replace(path.with_name(f"{path.name}.1"))
                os.chmod(path.with_name(f"{path.name}.1"), 0o644)
            descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
            try:
                os.fchmod(descriptor, 0o644)
                remaining = memoryview(encoded)
                while remaining:
                    remaining = remaining[os.write(descriptor, remaining):]
            finally:
                os.close(descriptor)

    def _record_vision_timing(self, record):
        PoseBridge._record_timing_jsonl(self.vision_log, self.vision_log_lock, record)

    def _record_continuous_cycle_timing(self, record):
        PoseBridge._record_timing_jsonl(self.continuous_cycle_log, self.continuous_cycle_log_lock, record)

    def _persist_vision_timing(self, record):
        try:
            self._record_vision_timing(record)
        except (OSError, TypeError, ValueError) as exc:
            self.get_logger().warning(f"could not append pose6d vision timing log: {exc}")

    def _persist_continuous_cycle_timing(self, record):
        if not hasattr(self, "continuous_cycle_log") or not hasattr(self, "continuous_cycle_log_lock"):
            return
        try:
            PoseBridge._record_timing_jsonl(self.continuous_cycle_log,
                                            self.continuous_cycle_log_lock, record)
        except (OSError, TypeError, ValueError) as exc:
            self.get_logger().warning(f"could not append pose6d continuous cycle timing log: {exc}")

    @staticmethod
    def _start_continuous_cycle_timing(run, cycle, object_id):
        now = time.perf_counter()
        return {
            "type": "pose6d_continuous_cycle_timing",
            "started_at_utc": datetime.now(timezone.utc).isoformat(),
            "run_id": run["run_id"], "request_id": run["request_id"],
            "cycle": cycle, "object_id": object_id, "status": "running",
            "stage": "capture", "timings_ms": {}, "vision_timings_ms": {},
            "batch_timings_ms": {}, "motion_timings_ms": {},
            "_started_perf": now, "_stage_started_perf": now,
        }

    @staticmethod
    def _start_cycle_stage(record, stage):
        record["stage"] = stage
        record["_stage_started_perf"] = time.perf_counter()

    @staticmethod
    def _record_cycle_stage_time(record, name, started):
        record["timings_ms"][name] = round((time.perf_counter() - started) * 1000.0, 2)

    def _finish_continuous_cycle_timing(self, record, status):
        now = time.perf_counter()
        current_stage = record.get("stage", "")
        record["last_stage"] = current_stage
        stage_key = f"{current_stage}_ms" if current_stage else ""
        if stage_key and stage_key not in record["timings_ms"]:
            record["timings_ms"][stage_key] = round(
                (now - record.get("_stage_started_perf", now)) * 1000.0, 2)
        record["status"] = status
        record["elapsed_ms"] = round((now - record["_started_perf"]) * 1000.0, 2)
        record["completed_at_utc"] = datetime.now(timezone.utc).isoformat()
        record.pop("_started_perf", None)
        record.pop("_stage_started_perf", None)
        PoseBridge._persist_continuous_cycle_timing(self, record)

    def segment(self, command, client, run_id=None, cycle=None):
        oid = command.get("observation_id")
        obs = self.store.get(oid)
        height, width = obs["rgb"].shape[:2]
        maximum_pixels = int(self.settings["vision_max_image_pixels"])
        if width * height > maximum_pixels:
            raise ValueError(f"image has {width * height} pixels; configured maximum is {maximum_pixels}")
        maximum_detections = int(self.settings["vision_max_detections"])
        if not 1 <= maximum_detections <= 16:
            raise ValueError("vision_max_detections must be from 1 through 16")
        maximum_mask_bytes = int(self.settings["vision_max_mask_bytes"])
        if not 1 <= maximum_mask_bytes <= 16 * 1024 * 1024:
            raise ValueError("vision_max_mask_bytes must be from 1 through 16777216")
        record = {
            "observation_id": oid,
            "request_id": command.get("request_id"),
            **({"run_id": run_id, "cycle": cycle} if run_id is not None and cycle is not None else {}),
            "image_size": [width, height],
            "mask_source": "sam2",
            "yolo_model_sha256": self.settings["yolo_model_sha256"],
            "sam2_model_sha256": self.settings["sam2_model_sha256"],
            "detection_count": 0,
            "successful_instances": 0,
            "failed_instances": 0,
            "status": "error",
        }
        started = time.perf_counter()
        try:
            self.emit(client, command.get("request_id", ""), {
                "type": "pose6d_vision_progress", "observation_id": oid,
                "stage": "yolo", "status": "running", "message": "YOLO 正在检测",
                **({"run_id": run_id} if run_id else {}),
            })
            yolo_request = {
                "type": "detect", "version": 1, "request_id": hashlib.sha256(os.urandom(32)).hexdigest(),
                "observation_id": oid, "rgb": obs["rgb"],
                "confidence_threshold": float(self.settings["vision_confidence_threshold"]),
                "max_detections": maximum_detections,
            }
            detections, yolo_round_trip_ms = self._vision_call(
                self.settings["yolo_ws_uri"], "pose6d_yolo", self.settings["yolo_model_sha256"],
                yolo_request, self.settings["yolo_timeout_sec"])
            if detections.get("image_size") != [width, height]:
                raise ValueError("YOLO image dimensions differ from frozen observation")
            rows = detections.get("detections")
            if not isinstance(rows, list) or len(rows) > maximum_detections:
                raise ValueError("YOLO returned an invalid detection count")
            for row in rows:
                bbox = row.get("bbox") if isinstance(row, dict) else None
                if (not isinstance(bbox, list) or len(bbox) != 4 or any(type(v) is not int for v in bbox)
                        or not (0 <= bbox[0] < bbox[2] <= width and 0 <= bbox[1] < bbox[3] <= height)
                        or not isinstance(row.get("detection_id"), str)
                        or not isinstance(row.get("class_name"), str)
                        or isinstance(row.get("confidence"), bool)
                        or not isinstance(row.get("confidence"), (int, float))
                        or not 0 <= row["confidence"] <= 1):
                    raise ValueError("YOLO returned an invalid detection")
            record.update(yolo_inference_ms=detections.get("yolo_inference_ms"),
                          yolo_request_ms=detections.get("service_ms"),
                          yolo_round_trip_ms=yolo_round_trip_ms, detection_count=len(rows))
            self.store.get(oid)
            self.emit(client, command.get("request_id", ""), {
                "type": "pose6d_vision_progress", "observation_id": oid,
                "stage": "sam2", "status": "running", "detection_count": len(rows),
                "yolo_inference_ms": record["yolo_inference_ms"],
                "message": f"YOLO 已完成，{len(rows)} 个目标；SAM2 正在分割",
                **({"run_id": run_id} if run_id else {}),
            })

            sam_request = {
                "type": "segment", "version": 1, "request_id": hashlib.sha256(os.urandom(32)).hexdigest(),
                "observation_id": oid, "rgb": obs["rgb"], "detections": rows,
            }
            masks, sam_round_trip_ms = self._vision_call(
                self.settings["sam2_ws_uri"], "pose6d_sam2", self.settings["sam2_model_sha256"],
                sam_request, self.settings["sam2_timeout_sec"])
            self.store.get(oid)
            if masks.get("image_size") != [width, height]:
                raise ValueError("SAM2 image dimensions differ from frozen observation")
            mask_results = masks.get("results")
            if not isinstance(mask_results, list) or len(mask_results) != len(rows):
                raise ValueError("SAM2 result count differs from YOLO detections")
            result_by_detection = {item.get("detection_id"): item for item in mask_results if isinstance(item, dict)}
            if len(result_by_detection) != len(rows):
                raise ValueError("SAM2 returned duplicate or invalid detection IDs")

            instances, metadata = {}, []
            total_mask_bytes = 0
            for row in rows:
                item = result_by_detection.get(row["detection_id"])
                if item is None:
                    raise ValueError("SAM2 omitted a detection result")
                instance_id = f"{oid}:{row['detection_id']}"
                stored = {**row, "status": item.get("status", "error"), "sam_score": item.get("sam_score"),
                          "sam_predict_ms": item.get("sam_predict_ms"), "message": item.get("message", "")}
                if stored["status"] == "ok":
                    mask = item.get("mask")
                    if not isinstance(mask, np.ndarray) or mask.dtype != np.uint8 or mask.shape != (height, width):
                        raise ValueError("SAM2 mask dimensions or dtype are invalid")
                    if not np.isin(mask, (0, 1)).all():
                        raise ValueError("SAM2 mask must contain only zero and one")
                    total_mask_bytes += mask.nbytes
                    if total_mask_bytes > maximum_mask_bytes:
                        raise ValueError("SAM2 masks exceed the configured bridge limit")
                    stored["mask"] = mask
                else:
                    stored["status"] = "error"
                    stored["mask"] = None
                instances[instance_id] = stored
            vision = {
                "yolo_inference_ms": record["yolo_inference_ms"],
                "yolo_request_ms": record["yolo_request_ms"],
                "yolo_round_trip_ms": yolo_round_trip_ms,
                "sam_image_ms": masks.get("sam_image_ms"),
                "sam_predict_ms_total": masks.get("sam_predict_ms_total"),
                "sam_inference_ms_total": masks.get("sam_inference_ms_total"),
                "sam_request_ms": masks.get("sam_request_ms"),
                "sam_round_trip_ms": sam_round_trip_ms,
                "yolo_model_sha256": self.settings["yolo_model_sha256"],
                "sam2_model_sha256": self.settings["sam2_model_sha256"],
            }
            self.store.set_instances(oid, instances, vision, max_count=maximum_detections,
                                     max_bytes=maximum_mask_bytes)
            for instance_id, item in instances.items():
                saved = self.store.instance(oid, instance_id)
                metadata.append({key: item.get(key) for key in
                                 ("detection_id", "bbox", "class_id", "class_name", "confidence", "status",
                                  "sam_score", "sam_predict_ms", "message")} |
                                {"instance_id": instance_id, "mask_pixels": saved["mask_pixels"],
                                 "valid_depth_pixels": saved["valid_depth_pixels"]})
            record.update(vision)
            record["successful_instances"] = sum(item["status"] == "ok" for item in metadata)
            record["failed_instances"] = len(metadata) - record["successful_instances"]
            record["status"] = "ok" if not record["failed_instances"] else "partial"
            record["total_ms"] = (time.perf_counter() - started) * 1000.0
            record["instances"] = metadata
            self._persist_vision_timing(record)
            annotated = cv2.cvtColor(obs["rgb"].copy(), cv2.COLOR_RGB2BGR)
            for item in metadata:
                x1, y1, x2, y2 = item["bbox"]
                cv2.rectangle(annotated, (x1, y1), (x2, y2), (35, 145, 170), 2)
            # Draw IDs last so other detection boxes cannot obscure the labels.
            # These observation-local IDs also prefix the browser's instance buttons.
            for item in metadata:
                text = f"#{item['detection_id']}"
                (tw, th), baseline = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, .75, 2)
                x = max(0, min(item["bbox"][0], width - tw - 10))
                y = max(0, min(item["bbox"][1], height - th - baseline - 10))
                cv2.rectangle(annotated, (x, y), (x + tw + 10, y + th + baseline + 10), (35, 75, 85), -1)
                cv2.putText(annotated, text, (x + 5, y + th + 5), cv2.FONT_HERSHEY_SIMPLEX,
                            .75, (255, 255, 255), 2, cv2.LINE_AA)
            return {"type": "pose6d_instances", "observation_id": oid, "detections": metadata,
                    "detection_overlay": image_url(annotated), "timings": vision,
                    "status": record["status"], "message": "SAM instances ready" if metadata else "No YOLO detections"}
        except Exception as exc:
            record["total_ms"] = (time.perf_counter() - started) * 1000.0
            record["error"] = str(exc)[:512]
            self._persist_vision_timing(record)
            raise

    def instance_preview(self, command):
        oid, instance_id = command.get("observation_id"), command.get("instance_id")
        obs = self.store.get(oid)
        item = self.store.instance(oid, instance_id)
        if item.get("status") != "ok" or item.get("mask") is None:
            raise ValueError("segmentation instance is unavailable")
        color = ((int(hashlib.sha256(instance_id.encode()).hexdigest()[:2], 16),
                  int(hashlib.sha256(instance_id.encode()).hexdigest()[2:4], 16),
                  int(hashlib.sha256(instance_id.encode()).hexdigest()[4:6], 16)))
        image = cv2.cvtColor(obs["rgb"].copy(), cv2.COLOR_RGB2BGR)
        overlay = image.copy()
        overlay[item["mask"] != 0] = color
        image = cv2.addWeighted(image, .58, overlay, .42, 0)
        x1, y1, x2, y2 = item["bbox"]
        cv2.rectangle(image, (x1, y1), (x2, y2), (0, 220, 255), 2)
        return {"type": "pose6d_instance_preview", "observation_id": oid, "instance_id": instance_id,
                "preview": image_url(image), "mask_pixels": item["mask_pixels"],
                "valid_depth_pixels": item["valid_depth_pixels"]}

    def infer(self, command, client=None):
        from websockets.sync.client import connect

        oid = command["observation_id"]
        obs = self.store.get(oid)
        algorithm = command.get("algorithm", getattr(self, "default_algorithm", "foundationpose"))
        algorithms = getattr(self, "algorithms", {"foundationpose": {"label": "FoundationPose"}})
        if algorithm not in algorithms:
            raise ValueError("unknown 6D pose algorithm selection")
        object_id = command.get("object_id") or obs.get("object_id") or getattr(self, "default_object_id", "")
        models = getattr(self, "models", None)
        model = models.get(object_id) if isinstance(models, dict) else {
            "model_sha256": getattr(self, "mesh_hash", ""),
            "annotation": getattr(self, "annotation", None),
            "mesh_path": getattr(self, "mesh_dir", Path(".")) / "TexturedMeshSimplified.obj",
        }
        if models is not None and model is None:
            raise ValueError("unknown 6D OBJ model selection")
        if "instance_id" in command:
            self.store.select_instance(oid, command["instance_id"])
        else:
            raw = base64.b64decode(command["mask_png"], validate=True)
            if len(raw) > 8 * 1024 * 1024:
                raise ValueError("mask is too large")
            if len(raw) < 24 or raw[:8] != b"\x89PNG\r\n\x1a\n":
                raise ValueError("mask must be PNG")
            width, height = struct.unpack(">II", raw[16:24])
            if (height, width) != obs["depth_m"].shape:
                raise ValueError("mask dimensions differ from the observation")
            mask = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
            if mask is None or mask.ndim != 2 or mask.dtype != np.uint8:
                raise ValueError("mask must be a single-channel 8-bit PNG")
            self.store.set_mask(oid, mask)
        obs = self.store.get(oid)
        generation, request = self.store.request(oid, object_id=object_id,
                                                model_sha256=model["model_sha256"], algorithm=algorithm)
        started = time.perf_counter()
        with connect(self.settings["ws_uri"], open_timeout=self.settings["connect_timeout_sec"],
                     max_size=MAX_MESSAGE_BYTES, compression=None) as ws:
            hello = unpackb(ws.recv(timeout=self.settings["connect_timeout_sec"]))
            registered_models = hello.get("models")
            registered_hash = (registered_models.get(object_id, {}).get("model_sha256")
                               if isinstance(registered_models, dict) else
                               hello.get("model_sha256") if hello.get("object_id") == object_id else None)
            advertised_algorithms = hello.get("algorithms")
            if (hello.get("type") != "hello" or not hello.get("ready")
                    or hello.get("service") not in (None, "pose6d")
                    or (isinstance(advertised_algorithms, list) and algorithm not in advertised_algorithms)
                    or (algorithm == "wapr" and not isinstance(advertised_algorithms, list))
                    or registered_hash != model["model_sha256"]):
                raise ValueError("backend model identity mismatch")
            ws.send(packb(request))
            result = unpackb(ws.recv(timeout=self.settings["inference_timeout_sec"]))
        algorithm_round_trip_ms = (time.perf_counter() - started) * 1000.0
        if result.get("type") != "result":
            raise ValueError(result.get("message", "backend inference failed"))
        if result.get("algorithm", "foundationpose") != algorithm:
            raise ValueError("backend algorithm identity mismatch")
        if algorithm == "wapr" and result.get("score_type") != "wapr_score_6d":
            raise ValueError("WAPR backend returned an incompatible score")
        self.store.accept_result(generation, request, result)
        return self._pose_review_result(oid, object_id, model, algorithm, result,
                                        algorithm_round_trip_ms, client)

    def _review_grasps(self, obs, T_camera_object, annotation):
        """Evaluate suction IK, workspace and depth corridor for one object pose."""
        grasps = []
        prepare_distance = self.motion_config.get("prepare_distance_m", .04)
        if (type(prepare_distance) not in (int, float) or not math.isfinite(prepare_distance)
                or prepare_distance <= 0):
            prepare_distance = .04
        contact_offset = self.motion_config.get("contact_offset_m", 0.0)
        if (type(contact_offset) not in (int, float) or not math.isfinite(contact_offset)
                or contact_offset < 0):
            contact_offset = 0.0
        for grasp in (annotation or {}).get("grasps", []):
            if grasp.get("status") == "deprecated":
                continue
            contact, normal = suction_pose(T_camera_object, grasp["contact_region"])
            prepared = tcp_target(contact, normal, prepare_distance, np.eye(4))
            try:
                contact_tcp = configured_transform(self.motion_config["T_contact_tcp"])
                suction_tcp = tcp_target(contact, normal, -contact_offset, contact_tcp)
                prepared_tcp = tcp_target(contact, normal, prepare_distance, contact_tcp)
            except (KeyError, ValueError, TypeError):
                suction_tcp = None
                prepared_tcp = None
            assessment = assess_prepare_pose(obs["T_base_camera"], prepared, prepared_tcp,
                                             self.motion_config, self.settings["suction"])
            joint_positions_rad = obs.get("joint_positions_rad")
            q_ref_degrees = (np.rad2deg(joint_positions_rad).tolist()
                             if joint_positions_rad is not None else None)
            analytic_ik = self.analytic_ik_port.check(
                obs["T_base_camera"], suction_tcp, self.ik_flange_tcp, q_ref_degrees)
            pregrasp_ik = self.analytic_ik_port.check(
                obs["T_base_camera"], prepared_tcp, self.ik_flange_tcp, q_ref_degrees)
            collision = check_suction_path(obs, contact, analytic_ik,
                                           self.settings["suction"], self.settings.get("suction_collision"))
            grasps.append({"grasp_id": grasp["grasp_id"], "status": grasp["status"],
                           "radius_m": grasp["contact_region"]["radius_m"],
                           "contact_region": grasp["contact_region"],
                           "T_camera_contact": contact.tolist(), "normal_camera": normal.tolist(),
                           "tangent_camera": (T_camera_object[:3, :3] @ np.asarray(grasp["contact_region"]["tangent_ref_obj"])).tolist(),
                           "tool_name": self.motion_config.get("tool_name", "tcpsuck"),
                           "analytic_ik": analytic_ik,
                           "pregrasp_ik": pregrasp_ik,
                           "suction_collision": collision,
                           "tcp_targets": tcp_targets(obs["T_base_camera"], suction_tcp, prepared_tcp,
                                                      self.profile["base_frame"]),
                           "T_camera_suction_tcp": suction_tcp.tolist() if suction_tcp is not None else None,
                           "T_camera_prepare_contact": prepared.tolist(),
                           "T_camera_prepare_tcp": prepared_tcp.tolist() if prepared_tcp is not None else None,
                           **assessment})
        return grasps

    @staticmethod
    def _has_reviewable_suction(grasp):
        """A batch candidate needs both executable endpoints and no confirmed collision."""
        return (grasp.get("workspace_valid") is True
                and grasp.get("analytic_ik", {}).get("checked") is True
                and grasp.get("analytic_ik", {}).get("reachable") is True
                and grasp.get("pregrasp_ik", {}).get("checked") is True
                and grasp.get("pregrasp_ik", {}).get("reachable") is True
                and grasp.get("suction_collision", {}).get("status") in ("clear", "unknown"))

    def _pose_review_result(self, oid, object_id, model, algorithm, result,
                            algorithm_round_trip_ms, client=None, reviewed_grasps=None):
        algorithms = getattr(self, "algorithms", {"foundationpose": {"label": "FoundationPose"}})
        obs = self.store.get(oid)
        T_camera_object = np.asarray(result["T_camera_object"])
        points = self.cloud(obs)
        annotation = model["annotation"]
        prepare_distance = self.motion_config.get("prepare_distance_m", .04)
        if (type(prepare_distance) not in (int, float) or not math.isfinite(prepare_distance)
                or prepare_distance <= 0):
            prepare_distance = .04
        contact_offset = self.motion_config.get("contact_offset_m", 0.0)
        if (type(contact_offset) not in (int, float) or not math.isfinite(contact_offset)
                or contact_offset < 0):
            contact_offset = 0.0
        second_prepare_distance = self.motion_config.get("second_prepare_distance_m", .005)
        if (type(second_prepare_distance) not in (int, float) or not math.isfinite(second_prepare_distance)
                or second_prepare_distance < 0):
            second_prepare_distance = .005
        lift_height = self.motion_config.get("lift_height_m", .05)
        if type(lift_height) not in (int, float) or not math.isfinite(lift_height) or lift_height <= 0:
            lift_height = .05
        place_joints = self.motion_config.get("place_joint_degrees", [])
        grasps = (list(reviewed_grasps) if reviewed_grasps is not None
                  else self._review_grasps(obs, T_camera_object, annotation))
        pose_reliable = result.get("pose_reliable")
        if pose_reliable is False:
            # A low-confidence WAPR batch pose downgrades every suction method,
            # even when its individual IK and corridor checks pass.
            grasps = [{**grasp, "pose_reliable": False} for grasp in grasps]
        screen = dict(result.get("screening") or {})
        overlay = screen.pop("overlay_png", None)
        result_id = result["request_id"]
        stored_result = dict(result)
        stored_result["screening"] = screen
        obs["result"] = stored_result
        if annotation is not None and model.get("suction_enabled", True):
            ready, motion_reason = self.motion.load(client or self.observation_owner or "", obs, grasps, result_id)
        else:
            ready = False
            motion_reason = "该物体尚无吸盘接触标注，已禁用运动"
        # Mirror the yolo/sam timing breakdown so the web UI can show how long the
        # pose algorithm (FoundationPose/WAPR) itself took, next to the vision stages.
        service_timings = result.get("timings")
        algorithm_timings = {"algorithm": algorithm, "round_trip_ms": algorithm_round_trip_ms}
        if isinstance(service_timings, dict):
            algorithm_timings.update({key: value for key, value in service_timings.items()
                                      if key.endswith("_ms") and isinstance(value, (int, float))
                                      and not isinstance(value, bool)})
        overlay_url = "data:image/png;base64," + base64.b64encode(overlay).decode("ascii") if overlay else None
        if overlay_url is None and obs.get("selected_instance_id"):
            overlay_url = self.instance_preview({"observation_id": oid,
                                                 "instance_id": obs["selected_instance_id"]})["preview"]
        return {"type": "pose6d_result", "observation_id": oid, "result_id": result_id,
                "algorithm": algorithm, "algorithm_label": algorithms[algorithm].get("label", algorithm),
                "instance_id": obs.get("selected_instance_id"),
                "mask_source": "sam2" if obs.get("selected_instance_id") else "manual",
                "vision_timings": obs.get("vision"), "algorithm_timings": algorithm_timings,
                "history_id": result.get("history_id"), "history_path": result.get("history_path"),
                "archive_status": result.get("archive_status"), "archive_error": result.get("archive_error"),
                "T_camera_object": result["T_camera_object"],
                "T_base_camera": obs["T_base_camera"].tolist() if obs["T_base_camera"] is not None else None,
                "base_frame": self.profile["base_frame"],
                "workspace_m": self.motion_config.get("workspace_m"),
                "score": result["score"], "score_type": result.get("score_type", "foundationpose_best_score"),
                **({key: result[key] for key in ("within_group", "between_group") if key in result}),
                **({key: result[key] for key in ("pose_reliable", "reliability_threshold") if key in result}),
                "score_preview_available": result.get("score_preview_available", algorithm == "foundationpose"),
                "screening": screen, "grasps": grasps,
                "object_id": object_id, "object_label": model.get("label", object_id),
                "suction_available": annotation is not None and model.get("suction_enabled", True),
                "motion_waypoints": {"prepare_distance_mm": prepare_distance * 1000,
                                     "second_prepare_distance_mm": second_prepare_distance * 1000,
                                     "contact_offset_mm": contact_offset * 1000,
                                     "lift_height_mm": lift_height * 1000,
                                     "minimum_lift_height_mm": self.motion_config.get(
                                         "minimum_lift_height_m", lift_height) * 1000,
                                     "lift_home_blend_radius_percent": self.motion_config.get(
                                         "lift_home_blend_radius_percent", 0),
                                     "approach_blend_radius_percent": self.motion_config.get(
                                         "approach_blend_radius_percent", 100),
                                     "home_place_blend_radius_percent": self.motion_config.get(
                                         "home_place_blend_radius_percent", 0),
                                     "home_place_via_joint_degrees": self.motion_config.get(
                                         "home_place_via_joint_degrees"),
                                     "home_place_via_blend_radius_percent": self.motion_config.get(
                                         "home_place_via_blend_radius_percent", 0),
                                     "home_joint_degrees": self.motion_config.get("home_joint_degrees"),
                                     "place_joint_degrees": place_joints},
                "overlay": overlay_url,
                "cloud": points, "mesh_obj": model["mesh_path"].read_text(encoding="utf-8"),
                "motion_ready": ready, "motion_reason": motion_reason,
                "suction": self.settings["suction"]}

    def select_batch_result(self, command, client=None):
        oid = command["observation_id"]
        _obs, item, result = self.store.select_batch_result(oid, command["instance_id"])
        object_id = item["object_id"]
        models = getattr(self, "models", None)
        model = models.get(object_id) if isinstance(models, dict) else {
            "model_sha256": getattr(self, "mesh_hash", ""),
            "annotation": getattr(self, "annotation", None),
            "mesh_path": getattr(self, "mesh_dir", Path(".")) / "TexturedMeshSimplified.obj",
        }
        if models is not None and model is None:
            raise ValueError("unknown 6D OBJ model selection")
        timings = item.get("timings") or {}
        return self._pose_review_result(oid, object_id, model, "wapr", result,
                                        float(timings.get("round_trip_ms", 0.0)), client,
                                        reviewed_grasps=item.get("_screened_grasps", []))

    def cloud(self, obs):
        stride = int(self.settings["cloud_stride"])
        if stride < 1:
            raise ValueError("cloud_stride must be positive")
        depth = obs["depth_m"][::stride, ::stride]
        vv, uu = np.indices(depth.shape)
        z = depth.ravel()
        valid = np.isfinite(z) & (z > 0)
        u, v, z = uu.ravel()[valid] * stride, vv.ravel()[valid] * stride, z[valid]
        rays = np.linalg.inv(obs["K"]) @ np.vstack((u, v, np.ones_like(u)))
        xyz = (rays * (z / rays[2])).T
        colors = obs["rgb"][::stride, ::stride].reshape(-1, 3)[valid]
        if len(xyz) > 35000:
            indices = np.linspace(0, len(xyz) - 1, 35000, dtype=np.int64)
            xyz, colors = xyz[indices], colors[indices]
        return {"xyz_m": np.round(xyz, 5).tolist(), "rgb": colors.tolist()}

    def batch_infer(self, command, client=None):
        """Run WAPR batch inference on all segmented instances of the same object."""
        from websockets.sync.client import connect

        oid = command["observation_id"]
        obs = self.store.get(oid)
        object_id = command.get("object_id") or obs.get("object_id") or getattr(self, "default_object_id", "")
        models = getattr(self, "models", None)
        model_entry = models.get(object_id) if isinstance(models, dict) else {
            "model_sha256": getattr(self, "mesh_hash", ""),
        }
        if models is not None and model_entry is None:
            raise ValueError("unknown 6D OBJ model selection")

        generation, request = self.store.batch_request(
            oid, object_id=object_id, model_sha256=model_entry["model_sha256"])
        instance_count = len(request["instances"])

        started = time.perf_counter()
        with connect(self.settings["ws_uri"], open_timeout=self.settings["connect_timeout_sec"],
                     max_size=MAX_MESSAGE_BYTES, compression=None) as ws:
            hello = unpackb(ws.recv(timeout=self.settings["connect_timeout_sec"]))
            advertised_algorithms = hello.get("algorithms")
            if (hello.get("type") != "hello" or not hello.get("ready")
                    or not isinstance(advertised_algorithms, list)
                    or "wapr" not in advertised_algorithms):
                raise ValueError("backend does not support WAPR batch inference")
            registered_models = hello.get("models")
            registered_hash = (registered_models.get(object_id, {}).get("model_sha256")
                               if isinstance(registered_models, dict) else None)
            if registered_hash != model_entry["model_sha256"]:
                raise ValueError("backend model identity mismatch")
            ws.send(packb(request))
            result = unpackb(ws.recv(timeout=self.settings["inference_timeout_sec"]))
        round_trip_ms = (time.perf_counter() - started) * 1000.0

        if result.get("type") != "batch_result":
            raise ValueError(result.get("message", "backend batch inference failed"))

        timings = dict(result.get("timings") or {})
        timings["round_trip_ms"] = round_trip_ms
        timings["instance_count"] = instance_count
        postprocess_started = time.perf_counter()

        reliability = self.settings.get("wapr_reliability", {})
        threshold = getattr(self, "wapr_minimum_within_group",
                            reliability.get("minimum_within_group", 10.0))
        classification_started = time.perf_counter()
        classified_items = classify_wapr_results(result.get("results", []), threshold)
        timings["classification_ms"] = round((time.perf_counter() - classification_started) * 1000.0, 2)
        # Fetch live controller soft limits only when at least one pose survives
        # the first gate. IK must not fall back to offline SDK default limits.
        annotation = model_entry.get("annotation") if isinstance(model_entry, dict) else getattr(self, "annotation", None)
        suction_enabled = (model_entry.get("suction_enabled", True)
                           if isinstance(model_entry, dict) else True)
        joint_reference = obs.get("joint_positions_rad")
        joint_limits = None
        joint_limit_error = None
        may_screen = (annotation is not None and suction_enabled
                      and self.motion_config.get("enabled") is True
                      and any(item.get("status") == "ok" and item.get("pose_reliable") is True
                              for item in classified_items))
        suction_screening_started = time.perf_counter()
        if may_screen:
            try:
                if joint_reference is None:
                    raise ValueError("capture-time joint reference is unavailable")
                joint_limits = self.motion_port.controller_joint_limits()
            except Exception as exc:
                joint_limit_error = str(exc)

        # Build per-instance output. Reliability is the first gate: deprecated
        # poses do not trigger annotation, collision, or SDK IK work.
        results_out = []
        for item in classified_items:
            entry = {"instance_id": item["instance_id"], "status": item["status"],
                     "request_id": item.get("request_id"),
                     "history_id": item.get("history_id"),
                     "history_path": item.get("history_path"),
                     "archive_status": item.get("archive_status"),
                     "score_preview_available": item.get("score_preview_available") is True}
            if item["status"] == "ok":
                entry["score"] = item["score"]
                entry["within_group"] = item["within_group"]
                entry["between_group"] = item["between_group"]
                pose_reliable = item["pose_reliable"]
                entry["pose_reliable"] = pose_reliable
                entry["reliability_threshold"] = item["reliability_threshold"]
                # The continuous runner needs the object pose to transform it
                # into BASE for cooldown matching. Keep this wire field even
                # though pose_camera_object is the internal WAPR name.
                entry["T_camera_object"] = item["pose_camera_object"]
                entry["pose_camera_object"] = item["pose_camera_object"]
                entry["screening"] = item.get("screening") or {}
                entry["screening_status"] = entry["screening"].get("status")
                entry["suction_candidate_ready"] = False
                entry["suction_ready"] = False
                entry["_screened_grasps"] = []
                if not pose_reliable:
                    entry["selection_status"] = "deprecated"
                    entry["selection_reason"] = item.get("selection_reason", "WITHIN_GROUP_BELOW_THRESHOLD")
                    entry["suction_block_reason"] = "WAPR 位姿低于可靠性阈值，已淘汰"
                elif not may_screen:
                    entry["selection_status"] = "unavailable"
                    if annotation is None:
                        entry["selection_reason"] = "SUCTION_ANNOTATION_UNAVAILABLE"
                        entry["suction_block_reason"] = "该模型没有吸盘接触标注"
                    elif not suction_enabled:
                        entry["selection_reason"] = "SUCTION_DISABLED_FOR_MODEL"
                        entry["suction_block_reason"] = "该模型配置已禁用吸取"
                    else:
                        entry["selection_reason"] = "SUCTION_MOTION_DISABLED"
                        entry["suction_block_reason"] = "吸取运动配置未启用"
                elif joint_limits is None:
                    entry["selection_status"] = "unavailable"
                    entry["selection_reason"] = "CONTROLLER_SOFT_LIMITS_UNAVAILABLE"
                    entry["suction_block_reason"] = joint_limit_error or "控制器软限位不可用"
                else:
                    joint_reference_degrees = np.rad2deg(joint_reference).tolist()
                    selection_config = getattr(self, "suction_selection_config", None)
                    if selection_config is None:
                        selection_config = validate_suction_selection_config(
                            self.settings.get("suction_selection", {}))
                    checks, discarded = screen_suction_grasps(
                        obs, np.asarray(item["pose_camera_object"]), annotation,
                        motion_config=self.motion_config, suction=self.settings["suction"],
                        collision_config=self.settings.get("suction_collision"),
                        ik_port=self.analytic_ik_port, T_flange_tcp=self.ik_flange_tcp,
                        joint_reference_degrees=joint_reference_degrees,
                        joint_limits_degrees=joint_limits,
                        selection_config=selection_config,
                        base_frame=self.profile["base_frame"])
                    checks = [grasp for grasp in checks if self._has_reviewable_suction(grasp)]
                    T_base_camera = np.asarray(obs["T_base_camera"], dtype=np.float64)
                    for grasp in checks:
                        T_base_contact = (T_base_camera
                                          @ np.asarray(grasp["T_camera_contact"], dtype=np.float64))
                        grasp["suction_contact_z_base_m"] = float(T_base_contact[2, 3])
                    entry["_screened_grasps"] = checks
                    entry["suction_screening_rejections"] = discarded
                    ready = select_highest_suction_candidate(checks)
                    entry["suction_candidate_ready"] = ready is not None
                    entry["suction_ready"] = ready is not None
                    if ready is not None:
                        entry["selection_status"] = "eligible"
                        entry["suction_grasp_id"] = ready["grasp_id"]
                        entry["suction_roll_degrees"] = ready["roll_degrees"]
                        entry["suction_joint_travel_score_deg"] = ready["joint_travel_score_deg"]
                        entry["suction_contact_z_base_m"] = ready["suction_contact_z_base_m"]
                        entry["suction_collision_status"] = ready["suction_collision"]["status"]
                        entry["suction_collision_reason"] = ready["suction_collision"].get("reason")
                    else:
                        unavailable = any(row.get("reason") == "SUCTION_CHECK_UNAVAILABLE" for row in discarded)
                        entry["selection_status"] = "unavailable" if unavailable else "no_candidate"
                        entry["selection_reason"] = ("SUCTION_CHECK_UNAVAILABLE" if unavailable
                                                     else "NO_REACHABLE_SUCTION_CANDIDATE")
                        entry["suction_block_reason"] = ("吸取 IK 检查不可用，未判为姿态不合适" if unavailable
                                                         else "逐位淘汰明细见 suction_screening_rejections")
                if entry["screening_status"] != "pass_screening":
                    entry["screening_note"] = "screening 仅供诊断，不阻断持续吸取"
            else:
                entry["reason"] = item.get("reason", "unknown")
                entry["suction_candidate_ready"] = False
                entry["suction_ready"] = False
                entry["selection_status"] = "failed"
            results_out.append(entry)
        timings["local_suction_screening_ms"] = round(
            (time.perf_counter() - suction_screening_started) * 1000.0, 2)
        result["results"] = results_out
        self.store.accept_batch_result(generation, request, result)
        for item in results_out:
            item.pop("pose_camera_object", None)
            item.pop("_screened_grasps", None)
        timings["bridge_postprocess_ms"] = round((time.perf_counter() - postprocess_started) * 1000.0, 2)
        return {"type": "pose6d_batch_result", "observation_id": oid,
                "object_id": object_id, "instance_count": instance_count,
                "results": results_out, "timings": timings}


def main():
    rclpy.init()
    node = PoseBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.motion_stop.set()
        node.motion_watchdog.join(timeout=1.0)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
