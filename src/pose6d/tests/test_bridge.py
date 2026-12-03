"""ROS bridge boundaries that do not require a camera or robot."""

import base64
import hashlib
import json
import stat
import threading
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("realman_msgs")

from pose6d.observation import ObservationStore
from pose6d.motion import MotionController
from pose6d_bridge.node import PoseBridge, WEB_EVENT_LIMIT, validate_continuous_config
from grasp_protocol.wire import packb, unpackb
from sensor_msgs.msg import CameraInfo, Image, JointState
from geometry_msgs.msg import TransformStamped


def stamped(message, nanoseconds, frame=""):
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(nanoseconds, 1_000_000_000)
    message.header.frame_id = frame
    return message


def test_capture_freezes_aligned_rgbd_without_hand_eye():
    stamp = 9_995_000_000
    color = stamped(Image(height=8, width=8, encoding="bgr8", step=24,
                          data=bytes([10, 20, 30] * 64)), stamp, "color")
    depth = stamped(Image(height=8, width=8, encoding="16UC1", step=16,
                          data=np.full((8, 8), 1000, np.uint16).tobytes()), stamp, "depth")
    k = [50., 0., 3.5, 0., 50., 3.5, 0., 0., 1.]
    ci = stamped(CameraInfo(height=8, width=8, k=k, distortion_model="plumb_bob"), stamp, "color")
    di = stamped(CameraInfo(height=8, width=8, k=k, distortion_model="plumb_bob"), stamp, "depth")
    joints = [stamped(JointState(name=[f"j{i}" for i in range(6)], position=[0.] * 6), t)
              for t in (9_500_000_000, 9_990_000_000)]
    readings = iter([9_990_000_000, 10_000_000_000])
    capture = {"capture_timeout_sec": 1, "maximum_pair_skew_sec": .02, "maximum_capture_age_sec": .1,
               "settle_sec": .3, "maximum_joint_state_age_sec": .5, "maximum_joint_velocity_rad_sec": .01}
    store = ObservationStore()
    bridge = SimpleNamespace(capture_settings=capture, settings={**capture, "profile": "right", "object_id": "eu_plug"},
        default_object_id="eu_plug",
        models={"eu_plug": {"model_sha256": "eu-hash", "label": "欧规插头"},
                "eu_plug_1124": {"model_sha256": "1124-hash", "label": "欧规插头 1124"}},
        profile={"color_frame": "color", "depth_frame": "depth", "calibration_data": {}, "base_frame": "r/base_link"},
        motion_config={"workspace_m": [[-.2, -.1, 0], [.3, .4, .5]]},
        lock=threading.Lock(), inputs={"color": [color], "depth": [depth], "color_info": [ci],
                                       "depth_info": [di], "joints": joints}, store=store, mesh_hash="hash",
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=next(readings))),
        lookup=lambda *_: np.eye(4), base_camera=lambda _: (None, "missing calibration"))
    event = PoseBridge.capture(bridge, "eu_plug_1124")
    frozen = store.get(event["observation_id"])
    assert event["calibration"] == "missing calibration"
    assert event["base_frame"] == "r/base_link"
    assert event["workspace_m"] == bridge.motion_config["workspace_m"]
    assert frozen["T_base_camera"] is None
    assert frozen["object_id"] == "eu_plug_1124"
    assert event["object_id"] == "eu_plug_1124"
    assert event["model_sha256"] == "1124-hash"
    assert event["object_label"] == "欧规插头 1124"
    np.testing.assert_array_equal(frozen["joint_positions_rad"], np.zeros(6))
    assert np.all(frozen["rgb"] == [30, 20, 10])
    assert np.allclose(frozen["depth_m"], 1)


def test_capture_reports_missing_rgbd_inputs_separately_from_joint_motion():
    bridge = SimpleNamespace(
        capture_settings={"capture_timeout_sec": .05},
        inputs={"color": [object()], "depth": [], "color_info": [object()], "depth_info": [], "joints": [object()]},
        lock=threading.Lock(),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_000_000_000)),
    )
    with pytest.raises(TimeoutError, match="missing depth, depth_info"):
        PoseBridge.capture(bridge)


def test_capture_rejects_depth_buffered_before_post_agitation_capture(monkeypatch):
    monkeypatch.setattr("pose6d_bridge.node.GraspBridge.stopped", lambda *args: True)
    color = stamped(Image(), 10_005_000_000)
    depth = stamped(Image(), 9_995_000_000)
    bridge = SimpleNamespace(
        capture_settings={"capture_timeout_sec": .02}, lock=threading.Lock(),
        inputs={"color": [color], "depth": [depth], "color_info": [color], "depth_info": [depth],
                "joints": [JointState(position=[0.] * 6)]},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_000_000_000)),
    )
    with pytest.raises(TimeoutError, match="new depth image"):
        PoseBridge.capture(bridge)


def test_vision_timing_log_is_host_readable(tmp_path):
    bridge = SimpleNamespace(vision_log=tmp_path / "pose6d_vision" / "timings.jsonl",
                             vision_log_lock=threading.Lock())
    PoseBridge._record_vision_timing(bridge, {"observation_id": "obs", "status": "ok"})
    assert stat.S_IMODE(bridge.vision_log.parent.stat().st_mode) == 0o755
    assert stat.S_IMODE(bridge.vision_log.stat().st_mode) == 0o644
    assert json.loads(bridge.vision_log.read_text())["status"] == "ok"


def test_continuous_cycle_timing_log_is_host_readable(tmp_path):
    bridge = SimpleNamespace(continuous_cycle_log=tmp_path / "pose6d_vision" / "continuous_cycles.jsonl",
                             continuous_cycle_log_lock=threading.Lock())
    PoseBridge._record_continuous_cycle_timing(
        bridge, {"run_id": "run", "cycle": 3, "elapsed_ms": 1234.5, "status": "success"})
    assert stat.S_IMODE(bridge.continuous_cycle_log.parent.stat().st_mode) == 0o755
    assert stat.S_IMODE(bridge.continuous_cycle_log.stat().st_mode) == 0o644
    row = json.loads(bridge.continuous_cycle_log.read_text())
    assert row["run_id"] == "run" and row["cycle"] == 3
    assert row["elapsed_ms"] == pytest.approx(1234.5) and row["status"] == "success"


def observation():
    store = ObservationStore()
    oid = store.freeze(rgb=np.zeros((8, 8, 3), dtype=np.uint8),
                       depth_m=np.ones((8, 8), dtype=np.float32), K=np.eye(3),
                       timestamp_ns=1, camera_frame="camera")
    return store, oid


@pytest.mark.parametrize("joints", [[0] * 5, [float("nan")] * 6])
def test_observation_store_rejects_invalid_ik_joint_reference(joints):
    with pytest.raises(ValueError, match="joint_positions_rad"):
        ObservationStore().freeze(
            rgb=np.zeros((8, 8, 3), dtype=np.uint8),
            depth_m=np.ones((8, 8), dtype=np.float32), K=np.eye(3),
            timestamp_ns=1, camera_frame="camera", joint_positions_rad=joints,
        )


@pytest.mark.parametrize("shape", [(7, 8), (8, 8, 3)])
def test_infer_rejects_mask_size_or_channels_before_network(shape):
    store, oid = observation()
    ok, png = cv2.imencode(".png", np.ones(shape, dtype=np.uint8))
    assert ok
    bridge = SimpleNamespace(store=store)
    with pytest.raises(ValueError, match="dimensions|single-channel"):
        PoseBridge.infer(bridge, {"observation_id": oid, "mask_png": base64.b64encode(png).decode()})


@pytest.mark.parametrize("mask_source", ["manual", "sam2"])
def test_infer_switches_models_on_one_eu_observation_without_losing_masks(tmp_path, monkeypatch, mask_source):
    models = {}
    for object_id in ("eu_plug", "eu_plug_1124"):
        mesh = tmp_path / f"{object_id}.obj"
        mesh.write_text(f"# {object_id}\nv 0 0 0\nv .01 0 0\nv 0 .01 0\nf 1 2 3\n")
        models[object_id] = {"model_sha256": hashlib.sha256(mesh.read_bytes()).hexdigest(),
                             "annotation": None, "mesh_path": mesh}
    store = ObservationStore()
    oid = store.freeze(rgb=np.zeros((8, 8, 3), dtype=np.uint8),
                       depth_m=np.ones((8, 8), dtype=np.float32), K=np.eye(3),
                       timestamp_ns=1, camera_frame="camera", object_id="eu_plug")
    mask = np.ones((8, 8), dtype=np.uint8)
    instance_id = f"{oid}:0"
    store.set_instances(oid, {instance_id: {"status": "ok", "mask": mask, "bbox": [0, 0, 8, 8]}},
                        {"sam_image_ms": 1})
    if mask_source == "sam2":
        mask_fields = {"instance_id": instance_id}
    else:
        ok, encoded = cv2.imencode(".png", mask * 255)
        assert ok
        mask_fields = {"mask_png": base64.b64encode(encoded).decode()}
    requests = []

    class BackendSocket:
        def __enter__(self):
            self.request = None
            return self

        def __exit__(self, *_args):
            return False

        def recv(self, timeout=None):
            if self.request is None:
                return packb({"type": "hello", "ready": True, "models": {
                    key: {"model_sha256": spec["model_sha256"]} for key, spec in models.items()}})
            return packb({"type": "result", **{key: self.request[key] for key in
                          ("request_id", "observation_id", "object_id", "model_sha256")},
                          "T_camera_object": np.eye(4).tolist(), "score": 1.0,
                          "screening": {"status": "insufficient_evidence", "metrics": {}}})

        def send(self, payload):
            self.request = unpackb(payload)
            requests.append(self.request)

    monkeypatch.setattr("websockets.sync.client.connect", lambda *_args, **_kwargs: BackendSocket())
    bridge = SimpleNamespace(
        store=store, models=models, default_object_id="eu_plug",
        settings={"ws_uri": "ws://test", "connect_timeout_sec": 1, "inference_timeout_sec": 1,
                  "cloud_stride": 1, "suction": {"cup_diameter_m": .01}},
        profile={"base_frame": "r/base_link"},
        motion_config={"home_place_via_joint_degrees": [.786, -2.05, 86.885, -6.722, 26.397, 10.13],
                       "home_place_via_blend_radius_percent": 70},
        observation_owner="owner",
    )
    bridge.cloud = lambda obs: PoseBridge.cloud(bridge, obs)
    bridge.instance_preview = lambda command: PoseBridge.instance_preview(bridge, command)
    bridge._review_grasps = lambda *_args: []
    bridge._pose_review_result = lambda *args, **kwargs: PoseBridge._pose_review_result(bridge, *args, **kwargs)
    for object_id in ("eu_plug", "eu_plug_1124", "eu_plug", "eu_plug_1124"):
        result = PoseBridge.infer(bridge, {"observation_id": oid, "object_id": object_id, **mask_fields})
        assert result["type"] == "pose6d_result"
        assert result["observation_id"] == oid
        assert result["object_id"] == object_id
        assert result["suction_available"] is False
        assert result["grasps"] == [] and result["motion_ready"] is False
        assert result["motion_waypoints"]["prepare_distance_mm"] == 40
        assert result["motion_waypoints"]["second_prepare_distance_mm"] == 5
        assert result["motion_waypoints"]["minimum_lift_height_mm"] == 50
        assert result["motion_waypoints"]["approach_blend_radius_percent"] == 100
        assert result["motion_waypoints"]["lift_home_blend_radius_percent"] == 0
        assert result["motion_waypoints"]["home_place_blend_radius_percent"] == 0
        assert result["motion_waypoints"]["home_place_via_joint_degrees"] == [
            .786, -2.05, 86.885, -6.722, 26.397, 10.13]
        assert result["motion_waypoints"]["home_place_via_blend_radius_percent"] == 70
        assert requests[-1]["model_sha256"] == models[object_id]["model_sha256"]
        assert requests[-1]["mask_source"] == mask_source
        np.testing.assert_array_equal(requests[-1]["mask"], mask)
        frozen = store.get(oid)
        assert frozen["object_id"] == "eu_plug"
        assert frozen["vision"] == {"sam_image_ms": 1}
        assert list(frozen["instances"]) == [instance_id]
    assert len({request["request_id"] for request in requests}) == 4
    with pytest.raises(ValueError, match="unknown 6D OBJ"):
        PoseBridge.infer(bridge, {"observation_id": oid, "object_id": "unknown", **mask_fields})
    assert len(requests) == 4


def test_batch_selection_builds_a_pose_review_from_the_cached_instance_result(tmp_path):
    mesh = tmp_path / "object.obj"
    mesh.write_text("v 0 0 0\nv .01 0 0\nv 0 .01 0\nf 1 2 3\n")
    store = ObservationStore()
    oid = store.freeze(rgb=np.zeros((8, 8, 3), np.uint8), depth_m=np.ones((8, 8), np.float32),
                       K=np.eye(3), timestamp_ns=1, camera_frame="camera", object_id="eu_plug")
    masks = {}
    for index in range(2):
        mask = np.zeros((8, 8), dtype=np.uint8)
        mask[index * 3:index * 3 + 2, :2] = 1
        masks[f"{oid}:{index}"] = {"status": "ok", "mask": mask,
                                   "bbox": [0, index * 3, 2, index * 3 + 2]}
    store.set_instances(oid, masks, {"sam_image_ms": 1})
    generation, request = store.batch_request(oid, object_id="eu_plug", model_sha256="hash")
    selected_id = f"{oid}:1"
    pose = np.eye(4)
    pose[:3, 3] = [.1, .2, .3]
    store.accept_batch_result(generation, request, {
        "type": "batch_result", "request_id": request["request_id"], "observation_id": oid,
        "algorithm": "wapr", "results": [
            {"instance_id": iid, "status": "ok", "request_id": f"history-{index}",
             "pose_camera_object": (pose if index else np.eye(4)).tolist(), "score": .4 + index * .1,
             "within_group": .8 + index * .01, "between_group": 12. + index,
             "screening": {"status": "pass_screening", "metrics": {}},
             "history_id": str(index + 1), "history_path": f"/6d_pose_history/{index + 1}/",
             "archive_status": "complete", "score_preview_available": True}
            for index, iid in enumerate(masks)
        ], "timings": {"round_trip_ms": 30., "registration_ms": 20.},
    })
    bridge = SimpleNamespace(
        store=store, models={"eu_plug": {"model_sha256": "hash", "annotation": None,
                                         "mesh_path": mesh, "label": "EU plug"}},
        algorithms={"wapr": {"label": "WAPR"}},
        settings={"cloud_stride": 1, "suction": {"cup_diameter_m": .01}},
        profile={"base_frame": "r/base_link"}, motion_config={}, observation_owner="owner",
        cloud=lambda obs: PoseBridge.cloud(bridge, obs),
        instance_preview=lambda command: PoseBridge.instance_preview(bridge, command),
        _review_grasps=lambda *args: PoseBridge._review_grasps(bridge, *args),
        _pose_review_result=lambda *args, **kwargs: PoseBridge._pose_review_result(bridge, *args, **kwargs),
    )

    result = PoseBridge.select_batch_result(
        bridge, {"observation_id": oid, "instance_id": selected_id}, "owner")
    assert result["type"] == "pose6d_result"
    assert result["algorithm"] == "wapr"
    assert result["instance_id"] == selected_id
    assert result["result_id"] == "history-1"
    assert result["history_id"] == "2"
    assert result["score_preview_available"] is True
    assert result["within_group"] == pytest.approx(.81)
    assert result["between_group"] == pytest.approx(13.)
    assert result["T_camera_object"][0][3] == pytest.approx(.1)
    assert result["cloud"]["xyz_m"]
    assert result["overlay"].startswith("data:image/png;base64,")


def test_batch_candidate_requires_ik_workspace_and_no_confirmed_collision():
    grasp = {
        "workspace_valid": True,
        "pregrasp_ik": {"checked": True, "reachable": True},
        "analytic_ik": {"checked": True, "reachable": True},
        "suction_collision": {"status": "clear"},
    }
    assert PoseBridge._has_reviewable_suction(grasp)
    for field, value in (
        ("workspace_valid", False),
        ("pregrasp_ik", {"checked": True, "reachable": False}),
        ("analytic_ik", {"checked": False, "reachable": None}),
        ("suction_collision", {"status": "collision"}),
    ):
        invalid = {**grasp, field: value}
        assert not PoseBridge._has_reviewable_suction(invalid)
    assert PoseBridge._has_reviewable_suction({**grasp, "suction_collision": {"status": "unknown"}})


def test_batch_infer_gates_reliability_before_screening_and_keeps_unknown_collision(tmp_path, monkeypatch):
    mesh = tmp_path / "object.obj"
    mesh.write_text("v 0 0 0\nv .01 0 0\nv 0 .01 0\nf 1 2 3\n")
    annotation = {"grasps": [{"grasp_id": "top"}]}
    store = ObservationStore()
    T_base_camera = np.eye(4)
    T_base_camera[2, 3] = .2
    oid = store.freeze(rgb=np.zeros((8, 8, 3), np.uint8), depth_m=np.ones((8, 8), np.float32),
                       K=np.eye(3), timestamp_ns=1, camera_frame="camera", object_id="eu_plug",
                       T_base_camera=T_base_camera, joint_positions_rad=np.zeros(6))
    masks = {}
    for index in range(2):
        mask = np.zeros((8, 8), np.uint8)
        mask[index * 3:index * 3 + 2, :2] = 1
        masks[f"{oid}:{index}"] = {"status": "ok", "mask": mask}
    store.set_instances(oid, masks, {})
    screening_status = {"value": "pass_screening"}

    class BackendSocket:
        request = None

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return False

        def send(self, payload):
            self.request = unpackb(payload)

        def recv(self, timeout=None):
            if self.request is None:
                return packb({"type": "hello", "ready": True, "algorithms": ["wapr"],
                              "models": {"eu_plug": {"model_sha256": "hash"}}})
            items = []
            for index, item in enumerate(self.request["instances"]):
                item_pose = np.eye(4)
                item_pose[0, 3] = index * .1
                items.append({"instance_id": item["instance_id"], "status": "ok",
                              "request_id": f"request-{index}", "pose_camera_object": item_pose.tolist(),
                              "score": .4 + index * .1, "within_group": 10.0 if index == 0 else 9.9,
                              "between_group": 12. + index,
                              "screening": {"status": screening_status["value"], "metrics": {}}})
            return packb({"type": "batch_result", "request_id": self.request["request_id"],
                          "observation_id": oid, "algorithm": "wapr", "score_type": "wapr_score_6d",
                          "results": items,
                          "timings": {"registration_ms": 20.}})

    monkeypatch.setattr("websockets.sync.client.connect", lambda *_args, **_kwargs: BackendSocket())
    camera_contact = np.eye(4)
    camera_contact[2, 3] = .05
    good = {"grasp_id": "top", "workspace_valid": True,
            "pregrasp_ik": {"checked": True, "reachable": True},
            "analytic_ik": {"checked": True, "reachable": True},
            "suction_collision": {"status": "unknown"},
            "joint_travel_score_deg": 12.0, "roll_degrees": 45,
            "T_camera_contact": camera_contact.tolist()}
    lower_contact = np.eye(4)
    lower_candidate = {**good, "grasp_id": "lower", "joint_travel_score_deg": 1.0,
                       "T_camera_contact": lower_contact.tolist()}
    screened = []
    monkeypatch.setattr("pose6d_bridge.node.screen_suction_grasps",
                        lambda *_args, **_kwargs: (screened.append("called") or
                                                   [good, lower_candidate], []))
    bridge = SimpleNamespace(
        store=store,
        models={"eu_plug": {"model_sha256": "hash", "annotation": annotation,
                            "suction_enabled": True, "mesh_path": mesh}},
        settings={"ws_uri": "ws://test", "connect_timeout_sec": 1, "inference_timeout_sec": 1,
                  "wapr_reliability": {"minimum_within_group": 10.0}, "suction": {}},
        motion_config={"enabled": True}, profile={"base_frame": "r/base_link"},
        motion_port=SimpleNamespace(controller_joint_limits=lambda: ([-180.] * 6, [180.] * 6)),
        analytic_ik_port=object(), ik_flange_tcp=np.eye(4),
        suction_selection_config={"maximum_down_angle_deg": 60., "joint_travel_weights": [1.] * 6},
        _has_reviewable_suction=PoseBridge._has_reviewable_suction,
    )

    result = PoseBridge.batch_infer(bridge, {"observation_id": oid, "object_id": "eu_plug"})

    assert "overlay" not in result
    first, second = result["results"]
    assert first["within_group"] == pytest.approx(10.0)
    assert first["between_group"] == pytest.approx(12.)
    assert first["pose_reliable"] is True and first["reliability_threshold"] == 10.0
    assert first["suction_candidate_ready"] is True
    assert first["suction_ready"] is True and first["suction_grasp_id"] == "top"
    assert first["selection_status"] == "eligible"
    assert first["suction_contact_z_base_m"] == pytest.approx(.25)
    assert first["suction_collision_status"] == "unknown"
    assert np.asarray(first["T_camera_object"]).shape == (4, 4)
    from pose6d.continuous import MissedTargetCooldown
    eligible, cooled = MissedTargetCooldown().filter_batch([first, second], np.eye(4), cycle=1)
    assert len(eligible) == 1 and eligible[0]["instance_id"] == first["instance_id"]
    assert cooled == 0
    assert second["within_group"] == pytest.approx(9.9)
    assert second["pose_reliable"] is False
    assert second["suction_ready"] is False
    assert second["selection_status"] == "deprecated"
    assert screened == ["called"]
    assert result["timings"]["round_trip_ms"] >= 0
    assert result["timings"]["classification_ms"] >= 0
    assert result["timings"]["local_suction_screening_ms"] >= 0
    assert result["timings"]["bridge_postprocess_ms"] >= 0

    screening_status["value"] = "insufficient_evidence"
    warning_result = PoseBridge.batch_infer(bridge, {"observation_id": oid, "object_id": "eu_plug"})
    warning_first = warning_result["results"][0]
    assert warning_first["suction_candidate_ready"] is True
    assert warning_first["suction_ready"] is True
    assert warning_first["screening_note"] == "screening 仅供诊断，不阻断持续吸取"

    with pytest.raises(ValueError, match="deprecated"):
        store.select_batch_result(oid, f"{oid}:1")


def test_oversized_web_event_returns_correlated_error():
    sent = []
    bridge = SimpleNamespace(events=SimpleNamespace(publish=sent.append))
    PoseBridge.emit(bridge, "client", "request", {"type": "pose6d_result", "data": "x" * WEB_EVENT_LIMIT})
    event = json.loads(sent[0].data)
    assert event["type"] == "pose6d_error"
    assert event["client_id"] == "client" and event["request_id"] == "request"


def test_infer_checks_each_suction_tcp_after_contact_offset(tmp_path, monkeypatch):
    base_camera = np.eye(4)
    base_camera[:3, 3] = [.4, -.2, .3]
    camera_object = np.eye(4)
    camera_object[:3, 3] = [.1, .2, .3]
    flange_tcp = np.eye(4)
    flange_tcp[2, 3] = .14
    store = ObservationStore()
    oid = store.freeze(rgb=np.zeros((8, 8, 3), np.uint8), depth_m=np.ones((8, 8), np.float32),
                       K=np.eye(3), timestamp_ns=1, camera_frame="camera", object_id="eu_plug",
                       T_base_camera=base_camera,
                       joint_positions_rad=np.deg2rad([10, -20, 30, -40, 50, -60]))
    mesh = tmp_path / "object.obj"
    mesh.write_text("v 0 0 0\n")
    calls = []

    class FakeIkPort:
        def check(self, T_base_camera, T_camera_tcp, T_flange_tcp, q_ref_degrees=None):
            calls.append((T_base_camera.copy(), T_camera_tcp.copy(), T_flange_tcp.copy(), q_ref_degrees))
            if len(calls) == 1:
                return {"checked": True, "reachable": True, "valid_solution_count": 8, "reason": None}
            return {"checked": True, "reachable": False, "valid_solution_count": 0,
                    "reason": "SDK_NO_SOLUTION"}

    port = FakeIkPort()

    class BackendSocket:
        request = None
        def __enter__(self):
            return self
        def __exit__(self, *_args):
            return False
        def send(self, payload):
            self.request = unpackb(payload)
        def recv(self, timeout=None):
            if self.request is None:
                return packb({"type": "hello", "ready": True, "models": {"eu_plug": {"model_sha256": "hash"}}})
            return packb({"type": "result", **{key: self.request[key] for key in
                          ("request_id", "observation_id", "object_id", "model_sha256")},
                          "T_camera_object": camera_object.tolist(), "score": 1.,
                          "screening": {"status": "pass_screening", "metrics": {}}})

    monkeypatch.setattr("websockets.sync.client.connect", lambda *_args, **_kwargs: BackendSocket())
    annotation = {"grasps": [{"grasp_id": name, "status": "reliable", "contact_region": {
        "center_obj": [x, 0, 0], "normal_obj": [0, 0, -1], "tangent_ref_obj": [1, 0, 0], "radius_m": .005}}
        for name, x in (("reachable", 0), ("unreachable", 10))]}
    bridge = SimpleNamespace(
        store=store, default_object_id="eu_plug", observation_owner="owner",
        models={"eu_plug": {"model_sha256": "hash", "annotation": annotation, "mesh_path": mesh}},
        settings={"ws_uri": "ws://test", "connect_timeout_sec": 1, "inference_timeout_sec": 1,
                  "suction": {"cup_diameter_m": .01}}, profile={"base_frame": "r/base_link"},
        motion_config={"tool_name": "tcpsuck", "T_contact_tcp": np.eye(4), "contact_offset_m": .005},
        analytic_ik_port=port, ik_flange_tcp=flange_tcp,
        cloud=lambda _: {"xyz_m": [], "rgb": []}, motion=SimpleNamespace(load=lambda *_: (False, "review")),
        _review_grasps=lambda obs, pose, annotation: PoseBridge._review_grasps(bridge, obs, pose, annotation),
    )
    bridge._pose_review_result = lambda *args, **kwargs: PoseBridge._pose_review_result(bridge, *args, **kwargs)
    _, png = cv2.imencode(".png", np.ones((8, 8), np.uint8) * 255)
    result = PoseBridge.infer(bridge, {"observation_id": oid, "mask_png": base64.b64encode(png).decode()})
    assert len(calls) == 4
    expected_camera_tcp = np.eye(4)
    expected_camera_tcp[:3, 3] = [.1, .2, .305]
    np.testing.assert_allclose(calls[0][0], base_camera)
    np.testing.assert_allclose(calls[0][1], expected_camera_tcp, atol=1e-8)
    np.testing.assert_allclose(calls[0][2], flange_tcp)
    np.testing.assert_allclose(calls[0][3], [10, -20, 30, -40, 50, -60], atol=1e-8)
    np.testing.assert_allclose(calls[1][0], base_camera)
    np.testing.assert_allclose(calls[1][1], result["grasps"][0]["T_camera_prepare_tcp"], atol=1e-8)
    np.testing.assert_allclose(calls[1][2], flange_tcp)
    np.testing.assert_allclose(calls[1][3], [10, -20, 30, -40, 50, -60], atol=1e-8)
    expected_base_tcp = base_camera @ expected_camera_tcp
    np.testing.assert_allclose(result["grasps"][0]["tcp_targets"]["suction"]["xyz_mm"],
                               expected_base_tcp[:3, 3] * 1000)
    assert result["grasps"][0]["analytic_ik"]["reachable"] is True
    assert result["grasps"][0]["pregrasp_ik"]["reachable"] is False
    assert result["grasps"][1]["analytic_ik"] == {
        "checked": True, "reachable": False, "valid_solution_count": 0, "reason": "SDK_NO_SOLUTION"}
    assert result["grasps"][1]["pregrasp_ik"]["reachable"] is False
    assert result["grasps"][1]["suction_collision"]["status"] == "skipped"
    assert result["grasps"][0]["suction_collision"]["status"] == "unknown"  # Off-screen synthetic target.


def test_other_client_cannot_infer_another_clients_observation():
    events = []
    busy = threading.Lock()
    busy.acquire()
    bridge = SimpleNamespace(observation_owner="owner", owner_lock=threading.Lock(), disconnected_clients=set(),
        connected_clients=None,
        active_review_client=None, busy=busy,
        emit=lambda client, request, event: events.append((client, request, event)),
        get_logger=lambda: SimpleNamespace(warning=lambda _: None),
        infer=lambda _: pytest.fail("cross-client inference must not run"))
    PoseBridge.run_command(bridge, {"type": "infer", "client_id": "other", "request_id": "req"})
    assert events[0][0:2] == ("other", "req")
    assert events[0][2]["type"] == "pose6d_error"
    assert not busy.locked()


def test_continuous_runner_treats_empty_scene_as_a_cycle_and_honors_stop():
    stopped = threading.Event()
    continuous_stop = threading.Event()
    emitted = []
    run = {"run_id": "run", "request_id": "request", "client_id": "client", "object_id": "eu_plug",
           "state": "running", "cycle": 0, "success_count": 0, "miss_count": 0, "empty_count": 0,
           "message": "", "stage": "", "target_instance_id": ""}
    motion = SimpleNamespace(invalidate_review=lambda _client: None,
                             status=lambda: {"session_id": "", "lease_retained": False})
    busy = threading.Lock()
    busy.acquire()
    bridge = SimpleNamespace(
        continuous_config={"miss_cooldown_cycles": 3, "miss_cooldown_distance_m": .04,
                           "empty_scene_wait_sec": .01, "service_retry_wait_sec": .01,
                           "maximum_consecutive_service_failures": 3},
        continuous_lock=threading.RLock(), continuous_stop=continuous_stop,
        continuous_run=run, continuous_last={},
        observation_owner="client", active_review_client="client", owner_lock=threading.Lock(),
        disconnected_clients=set(), connected_clients={"client"}, motion=motion, busy=busy,
        store=SimpleNamespace(clear=lambda: None), events=emitted,
        default_object_id="eu_plug", models={"eu_plug": {}}, settings={}, motion_config={},
        capture=lambda _object_id: {"type": "pose6d_capture", "observation_id": "obs",
                                    "T_base_camera": np.eye(4)},
        segment=lambda *_args, **_kwargs: (stopped.set() or continuous_stop.set() or {
            "type": "pose6d_instances", "observation_id": "obs", "detections": [], "status": "ok"}),
        emit=lambda client, request, event: emitted.append((client, request, event)),
    )
    bridge._continuous_update = lambda run, **fields: PoseBridge._continuous_update(bridge, run, **fields)

    PoseBridge.run_continuous(bridge, run)

    statuses = [event[2] for event in emitted if event[2].get("type") == "pose6d_continuous_status"]
    assert run["state"] == "stopped" and run["empty_count"] == 1
    assert any(event.get("stage") == "no_target" for event in statuses)
    assert not busy.locked()


def test_continuous_fault_status_keeps_watchdog_cause_and_failed_stage():
    from types import SimpleNamespace

    emitted, logs = [], []
    run = {"run_id": "run", "request_id": "request", "client_id": "client", "object_id": "eu_plug",
           "state": "running", "cycle": 0, "success_count": 0, "miss_count": 0, "empty_count": 0,
           "message": "", "stage": "", "target_instance_id": ""}
    motion = SimpleNamespace(
        invalidate_review=lambda _client: None,
        prepare=lambda *_args, **_kwargs: (_ for _ in ()).throw(ValueError("session stopped; infer again")),
        status=lambda: {"session_id": "session", "state": "blocked", "lease_retained": True,
                        "cancel_reason": "watchdog validation failed: TimeoutError: STATUS unavailable"},
    )
    busy = threading.Lock()
    busy.acquire()
    bridge = SimpleNamespace(
        continuous_config={"miss_cooldown_cycles": 3, "miss_cooldown_distance_m": .04,
                           "empty_scene_wait_sec": .01, "service_retry_wait_sec": .01,
                           "maximum_consecutive_service_failures": 3},
        continuous_lock=threading.RLock(), continuous_stop=threading.Event(),
        continuous_run=run, continuous_last={},
        observation_owner="client", active_review_client="client", owner_lock=threading.Lock(),
        disconnected_clients=set(), connected_clients={"client"}, motion=motion, busy=busy,
        store=SimpleNamespace(get=lambda _oid: {"T_base_camera": np.eye(4)}, clear=lambda: None),
        capture=lambda _object_id: {"type": "pose6d_capture", "observation_id": "obs",
                                    "T_base_camera": np.eye(4)},
        segment=lambda *_args, **_kwargs: {"type": "pose6d_instances", "observation_id": "obs",
                                           "detections": [{"status": "ok", "valid_depth_pixels": 4}]},
        batch_infer=lambda *_args: {"type": "pose6d_batch_result", "results": [{
            "status": "ok", "pose_reliable": True, "suction_ready": True, "selection_status": "eligible",
            "suction_grasp_id": "g1", "instance_id": "instance", "screening_status": "pass_screening",
            "T_camera_object": np.eye(4).tolist(), "suction_contact_z_base_m": .3,
            "suction_joint_travel_score_deg": 1.,
        }]},
        select_batch_result=lambda *_args: {"type": "pose6d_result", "result_id": "result"},
        emit=lambda client, request, event: emitted.append((client, request, event)),
        get_logger=lambda: SimpleNamespace(error=logs.append),
    )
    bridge._continuous_update = lambda run, **fields: PoseBridge._continuous_update(bridge, run, **fields)

    PoseBridge.run_continuous(bridge, run)

    assert run["state"] == "fault"
    assert run["error_type"] == "ValueError"
    assert run["failed_stage"] == "prepare" and run["failed_cycle"] == 1
    assert "session stopped; infer again" in run["last_error"]
    assert "watchdog validation failed: TimeoutError: STATUS unavailable" in run["last_error"]
    assert run["motion_cancel_reason"] == "watchdog validation failed: TimeoutError: STATUS unavailable"
    assert any("continuous suction fault" in message and "prepare" in message for message in logs)
    assert not busy.locked()


def test_continuous_config_validates_cooldown_and_retry_limits():
    assert validate_continuous_config({})["miss_cooldown_cycles"] == 3
    with pytest.raises(ValueError, match="miss_cooldown_cycles"):
        validate_continuous_config({"miss_cooldown_cycles": 0})
    with pytest.raises(ValueError, match="distance"):
        validate_continuous_config({"miss_cooldown_distance_m": float("nan")})


def review_bridge(owner="old"):
    motion = MotionController(SimpleNamespace(lease_uncertain=lambda: False), {"enabled": False}, {})
    motion.load(owner, {}, [], "result")
    store = ObservationStore()
    bridge = SimpleNamespace(observation_owner=owner, owner_lock=threading.Lock(), disconnected_clients=set(),
        connected_clients=None, active_review_client=None, busy=threading.Lock(), motion=motion, store=store, events=[],
        continuous_lock=threading.RLock(), continuous_run=None,
        stopped=threading.Event(), get_logger=lambda: SimpleNamespace(warning=lambda _: None),
        capture=lambda _object_id=None: {"type": "pose6d_capture", "observation_id": "new"})
    bridge.emit = lambda client, request, event: bridge.events.append((client, request, event))
    bridge.mark_disconnected = lambda client: PoseBridge.mark_disconnected(bridge, client)

    def disconnect(command):
        try:
            PoseBridge.run_motion_command(bridge, command)
        finally:
            bridge.stopped.set()

    bridge.run_motion_command = disconnect
    return bridge


def capture_as(bridge, client):
    assert bridge.busy.acquire(False)
    PoseBridge.run_command(bridge, {"type": "capture", "client_id": client, "request_id": "capture"})
    return bridge.events[-1][2]


def test_web_restart_without_disconnect_releases_orphan_review_for_new_capture():
    bridge = review_bridge()
    PoseBridge.reconcile_clients(bridge, ["new-browser"])
    assert bridge.stopped.wait(2)
    assert bridge.observation_owner is None
    assert bridge.motion.review is None
    assert capture_as(bridge, "new-browser")["type"] == "pose6d_capture"
    assert bridge.observation_owner == "new-browser"


def test_disconnect_detaches_review_without_requesting_stop():
    bridge = review_bridge()
    bridge.motion.stop = lambda *_args: pytest.fail("disconnect must not stop motion")
    PoseBridge.run_motion_command(bridge, {"type": "disconnect", "client_id": "old"})
    assert bridge.motion.review is None
    assert bridge.observation_owner is None


def test_socket_snapshot_preserves_live_owner_and_rejects_other_browser():
    bridge = review_bridge()
    PoseBridge.reconcile_clients(bridge, ["old", "new-browser"])
    assert bridge.observation_owner == "old"
    assert bridge.motion.review[0] == "old"
    assert not bridge.stopped.is_set()
    assert "another client" in capture_as(bridge, "new-browser")["message"]


@pytest.mark.parametrize("kind", ["capture", "infer"])
def test_disconnect_during_request_cannot_reinstall_orphan_ownership_or_review(kind):
    bridge = review_bridge()
    entered, resume = threading.Event(), threading.Event()

    def work(*_):
        entered.set()
        assert resume.wait(3)
        if kind == "infer":
            # An inference already running when Web restarts can finish later.
            bridge.motion.load("old", {}, [], "late-result")
        return {"type": f"pose6d_{kind}"}

    bridge.capture = bridge.infer = work
    bridge.busy.acquire()
    worker = threading.Thread(target=PoseBridge.run_command,
        args=(bridge, {"type": kind, "client_id": "old", "request_id": "work"}), daemon=True)
    worker.start()
    try:
        assert entered.wait(2)
        PoseBridge.reconcile_clients(bridge, [])
        assert bridge.stopped.wait(2)
        assert "old" in bridge.disconnected_clients
    finally:
        resume.set()
        worker.join(3)
    assert not worker.is_alive()
    assert bridge.observation_owner is None
    assert bridge.motion.review is None
    assert not bridge.busy.locked()


def test_queued_capture_from_disconnected_socket_is_rejected():
    bridge = review_bridge()
    bridge.active_review_client = "old"
    PoseBridge.reconcile_clients(bridge, ["new-browser"])
    assert bridge.stopped.wait(2)
    assert "disconnected" in capture_as(bridge, "old")["message"]
    assert bridge.observation_owner is None


def test_orphan_cleanup_keeps_unreleased_motion_session_locked():
    bridge = review_bridge()
    # An uncertain driver release must retain the orphaned session lock.
    def unavailable(*_):
        raise ValueError("close the active motion session before replacing a review")
    bridge.motion = SimpleNamespace(detach=lambda _client: None, invalidate_review=unavailable,
        status=lambda: {"session_id": "old-session", "lease_retained": True})
    PoseBridge.reconcile_clients(bridge, ["new-browser"])
    assert bridge.stopped.wait(2)
    assert bridge.motion.status()["lease_retained"] is True
    assert capture_as(bridge, "new-browser")["type"] == "pose6d_error"
    assert bridge.observation_owner is None


def test_explicit_close_releases_observation_ownership():
    bridge = review_bridge()
    PoseBridge.run_motion_command(bridge, {"type": "close", "client_id": "old"})
    assert bridge.observation_owner is None
    assert bridge.motion.review is None


@pytest.mark.parametrize("clients", [None, "old", [None], [""], [1], ["old"] * 129])
def test_invalid_membership_cannot_release_review(clients):
    bridge = review_bridge()
    with pytest.raises(ValueError, match="snapshot"):
        PoseBridge.reconcile_clients(bridge, clients)
    assert bridge.observation_owner == "old"


def test_live_tool_frame_uses_active_tool_and_rotated_flange():
    tf = TransformStamped()
    tf.header.stamp.sec = 10
    tf.transform.translation.x = .1
    tf.transform.rotation.y = np.sqrt(.5)
    tf.transform.rotation.w = np.sqrt(.5)
    from time import monotonic
    events = []
    bridge = SimpleNamespace(
        profile={"arm": "r", "base_frame": "r/base_link", "flange_frame": "r/link_6", "calibration_data": {}},
        motion_config={"workspace_m": [[-.2, -.1, 0], [.3, .4, .5]]},
        motion_port=SimpleNamespace(coordinate_lock=threading.Lock(), coordinates_at=monotonic(),
            coordinates={"current_tool": "tcpsuck", "tool_matched": True,
                         "tool": {"xyz_m": [0, 0, .37], "quaternion_wxyz": [1, 0, 0, 0]}}),
        tf=SimpleNamespace(lookup_transform=lambda *_: tf),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_010_000_000)),
        capture_settings={"maximum_joint_state_age_sec": .25}, emit=lambda _c, _r, payload: events.append(payload))
    PoseBridge.publish_frames(bridge)
    assert events[-1]["available"] is True
    assert events[-1]["base_frame"] == "r/base_link"
    assert events[-1]["workspace_m"] == bridge.motion_config["workspace_m"]
    np.testing.assert_allclose(np.asarray(events[-1]["T_base_tcp"])[:3, 3], [.47, 0, 0], atol=1e-9)
    bridge.motion_port.coordinates_at = 0
    PoseBridge.publish_frames(bridge)
    assert events[-1]["available"] is False
    assert events[-1]["workspace_m"] == bridge.motion_config["workspace_m"]
    assert "T_base_tcp" not in events[-1]


def test_motion_error_event_surfaces_api2_status_for_browser():
    from pose6d_bridge.motion_ros import MotionExecutionError

    def failing_prepare(*_args, **_kwargs):
        raise MotionExecutionError(
            "MOVEJ_P did not reach a confirmed success terminal state (API2 status -32): "
            "motion submission failed with API2 status -32", api2_status=-32, command="MOVEJ_P")

    events = []
    bridge = SimpleNamespace(
        motion=SimpleNamespace(prepare=failing_prepare, status=lambda: {"state": "blocked", "busy": False}),
        get_logger=lambda: SimpleNamespace(warning=lambda _: None),
        emit=lambda client, request, event: events.append((client, request, event)))
    PoseBridge.run_motion_command(bridge, {"type": "prepare", "client_id": "c", "request_id": "r"})
    payload = events[-1][2]
    assert payload["type"] == "pose6d_error"
    # The numeric controller code must reach the browser as structured data so the
    # frontend can explain why the inverse kinematics failed, not just relay text.
    assert payload["api2_status"] == -32
    assert payload["api2_command"] == "MOVEJ_P"
    assert payload["motion"] == {"state": "blocked", "busy": False}


def test_motion_error_event_omits_api2_status_when_zero():
    events = []
    bridge = SimpleNamespace(
        motion=SimpleNamespace(prepare=lambda *_a, **_k: (_ for _ in ()).throw(ValueError("session stopped")),
                               status=lambda: {"state": "review", "busy": False}),
        get_logger=lambda: SimpleNamespace(warning=lambda _: None),
        emit=lambda client, request, event: events.append((client, request, event)))
    PoseBridge.run_motion_command(bridge, {"type": "prepare", "client_id": "c", "request_id": "r"})
    payload = events[-1][2]
    assert payload["type"] == "pose6d_error" and payload["message"] == "session stopped"
    assert "api2_status" not in payload
