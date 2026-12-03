from pathlib import Path

import numpy as np
import pytest
import threading
import time
import yaml

from grasp_bridge.geometry import from_pose
from pose6d.geometry import angle_to_vertical_down_degrees, configured_transform, rigid, suction_pose, tcp_target
from pose6d.jog import JogSession
from pose6d.observation import ObservationStore
from pose6d.motion import MotionController, validate_config
from pose6d.path import screen_workspace
from pose6d.scoring import assess_prepare_pose


def test_contact_transform_and_signed_distance():
    T = np.array([[0, -1, 0, .1], [1, 0, 0, .2], [0, 0, 1, .3], [0, 0, 0, 1.]])
    region = {"center_obj": [.01, 0, 0], "normal_obj": [1, 0, 0], "tangent_ref_obj": [0, 1, 0]}
    contact, normal = suction_pose(T, region)
    np.testing.assert_allclose(contact[:3, 3], [.1, .21, .3])
    np.testing.assert_allclose(normal, [0, 1, 0])
    offset = np.eye(4)
    offset[2, 3] = -.02
    for distance in (.04, 0, -.005):
        target = tcp_target(contact, normal, distance, offset)
        np.testing.assert_allclose(target[:3, 3], [.1, .21 + distance + .02, .3])
        rigid(target)


def test_configured_transform_accepts_xyz_rpy_mapping():
    transform = configured_transform({"xyz_m": [.012, -.003, .02], "rpy_rad": [0, 0, np.pi / 2]})
    np.testing.assert_allclose(transform[:3, 3], [.012, -.003, .02])
    np.testing.assert_allclose(transform[:3, :3], [[0, -1, 0], [1, 0, 0], [0, 0, 1]], atol=1e-7)
    np.testing.assert_allclose(configured_transform(transform.tolist()), transform)
    with pytest.raises(ValueError, match="three finite"):
        configured_transform({"xyz_m": [0, 0, 0], "rpy_rad": [0, np.nan, 0]})


def test_prepare_score_measures_directed_angle_to_vertical_down():
    downward = np.diag([1., -1., -1., 1.])
    horizontal = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.]])
    upward = np.eye(4)
    assert angle_to_vertical_down_degrees(downward) == pytest.approx(0)
    assert angle_to_vertical_down_degrees(horizontal) == pytest.approx(90)
    assert angle_to_vertical_down_degrees(upward) == pytest.approx(180)


def test_prepare_assessment_keeps_angle_and_checks_workspace_envelope():
    config = {"workspace_m": [[-1, -1, -1], [1, 1, 1]], "T_contact_tcp": np.eye(4).tolist(),
              "collision_margin_m": .001}
    suction = {"body_radius_m": .01, "body_length_m": .02}
    pose = np.diag([1., -1., -1., 1.])
    assess = assess_prepare_pose(np.eye(4), pose, pose, config, suction)
    assert assess["vertical_down_angle_deg"] == pytest.approx(0)
    assert assess["workspace_valid"] is True
    assert assess["workspace_reason"] is None

    outside = pose.copy(); outside[0, 3] = .995
    assess = assess_prepare_pose(np.eye(4), outside, outside, config, suction)
    assert assess["vertical_down_angle_deg"] == pytest.approx(0)
    assert assess["workspace_valid"] is False
    assert "超出 workspace" in assess["workspace_reason"]

    assess = assess_prepare_pose(None, pose, pose, config, suction)
    assert assess["vertical_down_angle_deg"] is None
    assert assess["workspace_valid"] is None
    assert "BASE-相机" in assess["workspace_reason"]


def test_motion_uses_a_registered_tool_and_valid_contact_transform():
    root = Path(__file__).resolve().parents[3]
    coordinates = yaml.safe_load((root / "config/ros/realman_coordinates.yaml").read_text())
    settings = yaml.safe_load((root / "config/ros/pose6d_bridge.yaml").read_text())
    motion = settings["motion"]
    tools = coordinates["robots"]["r"]["tools"]
    # Installation dimensions are operator configuration, not a fixed test
    # fixture. Validate the actual registered tool without pinning its length.
    validate_config(motion, settings["suction"])
    tool = tools[motion["tool_name"]]
    assert tool["controller_name"] == motion["tool_name"]
    pose = tool["pose"]
    rigid(from_pose(pose["xyz_m"], pose["quaternion_wxyz"]))
    configured_transform(motion["T_contact_tcp"])


@pytest.mark.parametrize("key", ["home_velocity_percent", "place_velocity_percent", "return_velocity_percent"])
@pytest.mark.parametrize("speed", [0, 101, 10.5])
def test_transit_speed_configuration_rejects_invalid_percentages(key, speed):
    controller, _port, _obs, config = motion_setup()
    config[key] = speed
    with pytest.raises(ValueError, match=key):
        validate_config(config, controller.suction)


def test_transit_blend_configuration_requires_valid_percent_and_minimum_lift():
    controller, _port, _obs, config = motion_setup()
    config["home_place_blend_radius_percent"] = 101
    with pytest.raises(ValueError, match="home_place_blend_radius_percent"):
        validate_config(config, controller.suction)
    config["home_place_blend_radius_percent"] = 5
    config["lift_home_blend_radius_percent"] = 101
    with pytest.raises(ValueError, match="lift_home_blend_radius_percent"):
        validate_config(config, controller.suction)
    config["lift_home_blend_radius_percent"] = 100
    config["minimum_lift_height_m"] = config["lift_height_m"] + .001
    with pytest.raises(ValueError, match="minimum_lift_height_m"):
        validate_config(config, controller.suction)


@pytest.mark.parametrize("via", [[1, 2, 3], [float("nan")] * 6])
def test_home_place_via_configuration_requires_six_finite_joint_angles(via):
    controller, _port, _obs, config = motion_setup()
    config["home_place_via_joint_degrees"] = via
    config["home_place_via_blend_radius_percent"] = 70
    with pytest.raises(ValueError, match="home_place_via_joint_degrees"):
        validate_config(config, controller.suction)


@pytest.mark.parametrize("blend", [-1, 101, 10.5, True])
def test_home_place_via_configuration_requires_valid_blend_percent(blend):
    controller, _port, _obs, config = motion_setup()
    config["home_place_via_joint_degrees"] = [0.] * 6
    config["home_place_via_blend_radius_percent"] = blend
    with pytest.raises(ValueError, match="home_place_via_blend_radius_percent"):
        validate_config(config, controller.suction)


@pytest.mark.parametrize("home", [[1, 2, 3], [float("nan")] * 6])
def test_yaml_home_requires_six_finite_joint_angles(home):
    controller, _port, _obs, config = motion_setup()
    config["home_joint_degrees"] = home
    with pytest.raises(ValueError, match="home_joint_degrees"):
        validate_config(config, controller.suction)


@pytest.mark.parametrize("timeout", [0, -1, float("nan"), True])
def test_read_service_timeout_requires_a_positive_finite_number(timeout):
    controller, _port, _obs, config = motion_setup()
    config["read_service_timeout_sec"] = timeout
    with pytest.raises(ValueError, match="read_service_timeout_sec"):
        validate_config(config, controller.suction)


def test_contact_offset_must_fit_within_signed_travel_limit():
    root = Path(__file__).resolve().parents[3]
    settings = yaml.safe_load((root / "config/ros/pose6d_bridge.yaml").read_text())
    motion = dict(settings["motion"])
    motion["contact_offset_m"] = -motion["min_distance_m"] + .001
    with pytest.raises(ValueError, match="contact_offset_m"):
        validate_config(motion, settings["suction"])


def test_reject_invalid_geometry():
    with pytest.raises(ValueError):
        rigid(np.diag([-1, 1, 1, 1]))
    with pytest.raises(ValueError):
        suction_pose(np.eye(4), {"center_obj": [0, 0, 0], "normal_obj": [1, 0, 0], "tangent_ref_obj": [1, 0, 0]})






def test_jog_crosses_zero_and_locks_on_uncertain_motion():
    contact = np.diag([1., -1., -1., 1.])
    session = JogSession(contact, [0, 0, 1], np.eye(4), min_m=-.01, max_m=.05,
                         max_step_m=.05, position_tolerance_m=.001, angular_tolerance_rad=.01)
    ready = session.prepare()
    assert ready[2, 3] == pytest.approx(.04)
    with pytest.raises(ValueError, match="not ready"):
        session.jog(-.01, ready)
    session.finish(True, ready)
    target = session.jog(-.045, ready)
    assert target[2, 3] == pytest.approx(-.005)
    session.finish(True, target)
    assert session.confirmed_m == pytest.approx(-.005)
    target = session.jog(.005, target)
    session.finish(False)
    assert session.state == "blocked"
    with pytest.raises(ValueError, match="not ready"):
        session.jog(.001, target)


def test_jog_blocks_if_actual_tcp_drifted():
    session = JogSession(np.diag([1., -1., -1., 1.]), [0, 0, 1], np.eye(4),
                         min_m=-.01, max_m=.05, max_step_m=.01,
                         position_tolerance_m=.001, angular_tolerance_rad=.01)
    ready = session.prepare()
    session.finish(True, ready)
    ready[0, 3] += .01
    with pytest.raises(ValueError, match="actual TCP"):
        session.jog(-.001, ready)
    assert session.state == "blocked"


def _jog_session_at_suction_position():
    contact_frame = np.diag([1., -1., -1., 1.])
    session = JogSession(contact_frame, [0, 0, 1], np.eye(4), min_m=-.01, max_m=.05,
                         max_step_m=.01, position_tolerance_m=.002,
                         angular_tolerance_rad=.035, lift_position_tolerance_m=.005,
                         minimum_lift_height_m=.08)
    prepare = session.prepare()
    session.finish(True, prepare)
    second_prepare = session.begin_auto_suction(prepare, .01)
    session.finish_auto_distance(second_prepare)
    contact = session.begin_auto_distance(0.0)
    session.finish_auto_distance(contact)
    lift_target = session.begin_lift(contact, .1)
    return session, lift_target


def test_blended_auto_approach_passes_second_prepare_and_stops_at_contact():
    contact_frame = np.diag([1., -1., -1., 1.])
    session = JogSession(contact_frame, [0, 0, 1], np.eye(4), min_m=-.01, max_m=.05,
                         max_step_m=.01, position_tolerance_m=.002,
                         angular_tolerance_rad=.035, contact_offset_m=.005,
                         minimum_lift_height_m=.04)
    prepare = session.prepare()
    session.finish(True, prepare)

    approach, contact = session.begin_blended_auto_approach(prepare, .01)
    assert session.state == "auto_suction" and session.pending_m == pytest.approx(-.005)
    assert approach[2, 3] == pytest.approx(prepare[2, 3] - .03)
    assert contact[2, 3] == pytest.approx(prepare[2, 3] - .045)

    session.finish_blended_auto_approach(contact)
    assert session.confirmed_m == pytest.approx(-.005) and session.pending_m is None
    assert session.begin_lift(contact, .1)[2, 3] == pytest.approx(contact[2, 3] + .1)


def test_vertical_lift_has_a_separate_bounded_position_tolerance():
    session, lift_target = _jog_session_at_suction_position()
    actual = lift_target.copy()
    actual[0, 3] += .004

    session.finish_lift(actual)

    assert session.state == "lifted"


def test_vertical_lift_reports_position_and_angle_errors_above_its_tolerance():
    session, lift_target = _jog_session_at_suction_position()
    actual = lift_target.copy()
    actual[0, 3] += .006

    with pytest.raises(ValueError, match=r"vertical lift pose: position_error_m=0\.006000 \(limit 0\.005000\)"):
        session.finish_lift(actual)
    assert session.state == "lifting"


def test_vertical_lift_requires_minimum_measured_base_z_travel():
    session, lift_target = _jog_session_at_suction_position()
    short_lift = lift_target.copy()
    short_lift[2, 3] -= .025

    with pytest.raises(ValueError, match="below the configured minimum 0.080000 m"):
        session.finish_lift(short_lift)


def test_observation_freezes_data_and_rejects_stale_result():
    store = ObservationStore()
    rgb = np.zeros((2, 2, 3), np.uint8)
    depth = np.ones((2, 2), np.float32)
    oid = store.freeze(rgb=rgb, depth_m=depth, K=np.eye(3), timestamp_ns=1, camera_frame="optical")
    rgb[0, 0, 0] = 255
    assert store.get(oid)["rgb"][0, 0, 0] == 0
    store.set_mask(oid, np.full((2, 2), 255, np.uint8))
    generation, request = store.request(oid, object_id="eu_plug", model_sha256="hash")
    result = {key: request[key] for key in ("request_id", "observation_id", "object_id", "model_sha256")}
    result.update(type="result", T_camera_object=np.eye(4).tolist())
    store.set_mask(oid, np.ones((2, 2), np.uint8))
    with pytest.raises(ValueError, match="changed"):
        store.accept_result(generation, request, result)
    generation, request = store.request(oid, object_id="eu_plug", model_sha256="hash")
    result = {key: request[key] for key in ("request_id", "observation_id", "object_id", "model_sha256")}
    result.update(type="result", T_camera_object=np.eye(4).tolist())
    store.request(oid, object_id="eu_plug", model_sha256="hash")
    with pytest.raises(ValueError, match="changed"):
        store.accept_result(generation, request, result)
    new_id = store.freeze(rgb=rgb, depth_m=depth, K=np.eye(3), timestamp_ns=2, camera_frame="optical")
    assert new_id != oid
    with pytest.raises(ValueError, match="replaced"):
        store.get(oid)


def test_selected_sam_instance_is_the_exact_foundationpose_mask_and_is_observation_bound():
    store = ObservationStore()
    rgb = np.zeros((4, 4, 3), np.uint8)
    depth = np.ones((4, 4), np.float32)
    oid = store.freeze(rgb=rgb, depth_m=depth, K=np.eye(3), timestamp_ns=1, camera_frame="optical")
    mask = np.zeros((4, 4), np.uint8)
    mask[1:3, 1:3] = 1
    store.set_instances(oid, {f"{oid}:0": {"status": "ok", "mask": mask}}, {"sam_model_sha256": "sam"})
    store.select_instance(oid, f"{oid}:0")
    _, request = store.request(oid, object_id="eu_plug", model_sha256="mesh")
    np.testing.assert_array_equal(request["mask"], mask)
    with pytest.raises(ValueError, match="unavailable"):
        store.select_instance(oid, "another-observation:0")


def test_batch_result_can_be_selected_as_the_current_pose_review():
    store = ObservationStore()
    rgb = np.zeros((8, 8, 3), dtype=np.uint8)
    depth = np.ones((8, 8), dtype=np.float32)
    oid = store.freeze(rgb=rgb, depth_m=depth, K=np.eye(3), timestamp_ns=1, camera_frame="camera")
    masks = {}
    for index in range(2):
        mask = np.zeros((8, 8), dtype=np.uint8)
        mask[index * 3:index * 3 + 2, :2] = 1
        masks[f"{oid}:{index}"] = {"status": "ok", "mask": mask}
    store.set_instances(oid, masks, {})
    generation, request = store.batch_request(oid, object_id="eu_plug", model_sha256="mesh")
    results = []
    for index, instance_id in enumerate(masks):
        pose = np.eye(4)
        pose[0, 3] = index * .1
        results.append({"instance_id": instance_id, "status": "ok", "request_id": f"history-{index}",
                        "pose_camera_object": pose.tolist(), "score": .4 + index * .1,
                        "within_group": .8 + index * .01, "between_group": 12. + index,
                        "screening": {"status": "pass_screening", "metrics": {}},
                        "history_id": str(index + 1), "history_path": f"/6d_pose_history/{index + 1}/",
                        "archive_status": "complete", "score_preview_available": True})
    store.accept_batch_result(generation, request, {
        "type": "batch_result", "request_id": request["request_id"], "observation_id": oid,
        "algorithm": "wapr", "results": results, "timings": {"round_trip_ms": 20.},
    })

    obs, item, pose_result = store.select_batch_result(oid, f"{oid}:1")
    assert obs["selected_instance_id"] == f"{oid}:1"
    np.testing.assert_array_equal(obs["mask"], masks[f"{oid}:1"]["mask"])
    assert item["history_id"] == "2"
    assert pose_result["algorithm"] == "wapr"
    assert pose_result["score_type"] == "wapr_score_6d"
    assert pose_result["within_group"] == pytest.approx(.81)
    assert pose_result["between_group"] == pytest.approx(13.)
    assert pose_result["score_preview_available"] is True
    assert pose_result["T_camera_object"][0][3] == pytest.approx(.1)
    assert obs["result"] == pose_result


def test_wapr_batch_request_accepts_one_valid_segmented_instance():
    store = ObservationStore()
    oid = store.freeze(rgb=np.zeros((8, 8, 3), dtype=np.uint8),
                       depth_m=np.ones((8, 8), dtype=np.float32), K=np.eye(3),
                       timestamp_ns=1, camera_frame="camera")
    mask = np.zeros((8, 8), dtype=np.uint8)
    mask[1:4, 2:5] = 1
    store.set_instances(oid, {f"{oid}:0": {"status": "ok", "mask": mask}}, {})

    _generation, request = store.batch_request(oid, object_id="eu_plug", model_sha256="mesh")

    assert len(request["instances"]) == 1
    assert request["instances"][0]["instance_id"] == f"{oid}:0"


def test_wapr_batch_omits_segment_masks_with_insufficient_valid_depth():
    store = ObservationStore()
    depth = np.ones((8, 8), dtype=np.float32)
    oid = store.freeze(rgb=np.zeros((8, 8, 3), dtype=np.uint8), depth_m=depth, K=np.eye(3),
                       timestamp_ns=1, camera_frame="camera")
    good = np.zeros((8, 8), dtype=np.uint8); good[1:3, 1:3] = 1
    weak = np.zeros((8, 8), dtype=np.uint8); weak[5, 5] = 1
    store.set_instances(oid, {
        f"{oid}:good": {"status": "ok", "mask": good},
        f"{oid}:weak": {"status": "ok", "mask": weak},
    }, {})

    _generation, request = store.batch_request(oid, object_id="eu_plug", model_sha256="mesh")

    assert [item["instance_id"] for item in request["instances"]] == [f"{oid}:good"]


def test_missed_target_cooldown_tracks_base_position_for_configured_cycles():
    from pose6d.continuous import MissedTargetCooldown

    cooldown = MissedTargetCooldown(cycles=3, distance_m=.04)
    cooldown.add([.1, .2, .3], cycle=4)

    assert cooldown.contains([.11, .2, .3], cycle=5)
    assert cooldown.contains([.1, .2, .3], cycle=7)
    assert not cooldown.contains([.1, .2, .3], cycle=8)
    assert not cooldown.contains([.2, .2, .3], cycle=5)


def test_batch_candidate_filter_treats_screening_as_diagnostic_and_skips_cooldown_positions():
    from pose6d.continuous import MissedTargetCooldown

    cooldown = MissedTargetCooldown(cycles=2, distance_m=.03)
    cooldown.add([.1, 0, .2], cycle=1)
    pose = lambda x: [[1, 0, 0, x], [0, 1, 0, 0], [0, 0, 1, .2], [0, 0, 0, 1]]
    row = lambda iid, x, screen="pass_screening": {
        "instance_id": iid, "status": "ok", "pose_reliable": True, "suction_ready": True,
        "selection_status": "eligible",
        "screening_status": screen, "suction_grasp_id": "top", "T_camera_object": pose(x),
    }

    eligible, cooled = cooldown.filter_batch([row("missed", .11), row("other", .3),
                                               row("warning", .4, "insufficient_evidence")],
                                              np.eye(4), cycle=2)

    assert [item["instance_id"] for item in eligible] == ["other", "warning"]
    assert eligible[1]["screening_status"] == "insufficient_evidence"
    assert cooled == 1


def test_wapr_request_preserves_selected_instance_and_rejects_wrong_backend_result():
    store = ObservationStore()
    oid = store.freeze(rgb=np.zeros((4, 4, 3), np.uint8), depth_m=np.ones((4, 4), np.float32),
                       K=np.eye(3), timestamp_ns=1, camera_frame="optical")
    mask = np.zeros((4, 4), np.uint8)
    mask[1:3, 1:3] = 1
    store.set_instances(oid, {f"{oid}:0": {"status": "ok", "mask": mask}}, {})
    store.select_instance(oid, f"{oid}:0")
    generation, request = store.request(oid, object_id="eu_plug", model_sha256="mesh", algorithm="wapr")
    assert request["algorithm"] == "wapr"
    np.testing.assert_array_equal(request["mask"], mask)
    result = {key: request[key] for key in ("request_id", "observation_id", "object_id", "model_sha256")}
    result.update(type="result", algorithm="foundationpose", T_camera_object=np.eye(4).tolist())
    with pytest.raises(ValueError, match="algorithm"):
        store.accept_result(generation, request, result)


def test_observation_store_clear_invalidates_cached_instances():
    store = ObservationStore()
    oid = store.freeze(rgb=np.zeros((4, 4, 3), np.uint8), depth_m=np.ones((4, 4), np.float32),
                       K=np.eye(3), timestamp_ns=1, camera_frame="optical")
    store.clear()
    with pytest.raises(ValueError, match="unavailable"):
        store.get(oid)


def test_instance_cache_rejects_non_binary_wrong_size_and_unbounded_masks():
    store = ObservationStore()
    oid = store.freeze(rgb=np.zeros((4, 4, 3), np.uint8), depth_m=np.ones((4, 4), np.float32),
                       K=np.eye(3), timestamp_ns=1, camera_frame="optical")
    with pytest.raises(ValueError, match="matching binary"):
        store.set_instances(oid, {"i": {"status": "ok", "mask": np.ones((2, 2), np.uint8)}}, {})
    with pytest.raises(ValueError, match="matching binary"):
        store.set_instances(oid, {"i": {"status": "ok", "mask": np.full((4, 4), 255, np.uint8)}}, {})
    with pytest.raises(ValueError, match="cache limit"):
        store.set_instances(oid, {"i": {"status": "ok", "mask": np.ones((4, 4), np.uint8)}}, {}, max_bytes=4)


def motion_setup(*, execute_error=None, unknown=False, holding=True, clock=time.monotonic):
    T_contact_tcp = np.eye(4)
    T_contact_tcp[:3, :3] = [[0, 0, 1], [0, 1, 0], [-1, 0, 0]]
    T_contact_tcp[:3, 3] = [.012, -.003, .02]
    config = {
        "enabled": True, "tool_name": "suction_tcp", "T_contact_tcp": T_contact_tcp.tolist(),
        "min_distance_m": -.02, "max_distance_m": .08, "contact_offset_m": .005, "max_step_m": .1,
        "velocity_percent": 10, "prepare_distance_m": .04, "second_prepare_distance_m": .005,
        "lift_height_m": .05, "minimum_lift_height_m": .04,
        "approach_blend_radius_percent": 100,
        "lift_home_blend_radius_percent": 100,
        "home_place_blend_radius_percent": 5,
        "prepare_velocity_percent": 10, "approach_velocity_percent": 20,
        "contact_velocity_percent": 5, "lift_velocity_percent": 10,
        "home_velocity_percent": 11, "place_velocity_percent": 12, "return_velocity_percent": 13,
        "timeout_sec": 2., "position_tolerance_m": .001,
        "angular_tolerance_rad": .01, "workspace_m": [[-1, -1, -1], [1, 1, 1]],
        "place_joint_degrees": [95.045, 11.965, 106.228, -1.437, 54.787, 10.14],
        "cartesian_sample_step_m": .01, "angular_sample_step_rad": .1,
        "collision_margin_m": .001,
        "allow_partial_scene": True,
        "lease_ttl_sec": 6., "service_timeout_sec": .1,
    }
    suction = {"cup_diameter_m": .01, "body_radius_m": .008, "body_length_m": .04}

    class Port:
        def __init__(self):
            self.pose = np.eye(4)
            self.pose[:3, 3] = [.2, -.1, .3]
            self.busy = False
            self.interrupted = 0
            self.released = []
            self.targets = []
            self.executed_targets = []
            self.commands = []
            self.velocities = []
            self.operations = []
            self.approach_trajectories = []
            self.trajectories = []
            self.streams = []
            self.unknown = unknown
            self.holding = holding
            self.home_joints = np.array([10., 12., 106., -1., 55., 10.])
            self.home_pose = configured_transform({"xyz_m": [.25, .15, .4], "rpy_rad": [np.pi, 0, .4]})
            self.place_joints = np.array(config["place_joint_degrees"])
            self.place_pose = configured_transform({"xyz_m": [.064173, -.274147, .040462],
                                                    "rpy_rad": [np.pi, 0, 1.8]})
            self.joint_poses = {tuple(self.home_joints): self.home_pose,
                                tuple(self.place_joints): self.place_pose}

        def context(self): return {"tool": "suction_tcp", "motion_allowed": True}
        def acquire(self, owner, ttl): self.busy = True; return "token"
        def renew(self, token, ttl): assert token == "token"
        def validate(self, token): assert token == "token"
        def release(self, token):
            if self.unknown: raise RuntimeError("command still unknown")
            self.busy = False; self.released.append(token)
        def current(self): return self.pose.copy()
        def initial_joints(self):
            self.operations.append(("initial_joints", None))
            return self.home_joints.copy()
        def forward_kinematics(self, joints):
            if np.array_equal(joints, self.place_joints):
                assert controller.status()["state"] == "lifting"
                self.operations.append(("place_fk", None))
            return self.joint_poses[tuple(joints)].copy()
        def wait_vacuum_holding(self, cancel):
            assert not cancel.is_set()
            assert controller.status()["state"] == "lifted"
            self.operations.append(("vacuum", self.holding))
            return self.holding
        def check_path(self, actual, target, session, guard):
            guard(); self.targets.append((actual.copy(), target.copy()))
        def execute(self, target, token, cancel, feedback, *, command="movel", velocity_percent=None):
            if execute_error: raise RuntimeError(execute_error)
            if cancel.is_set(): raise RuntimeError("canceled")
            self.commands.append(command)
            self.executed_targets.append(target.copy())
            self.velocities.append(velocity_percent)
            self.operations.append((command, velocity_percent))
            self.pose = self.joint_poses[tuple(target)].copy() if command == "movej" else target.copy()
        def execute_approach_contact_trajectory(self, approach, contact, token, cancel, feedback, *,
                                                approach_velocity_percent,
                                                approach_blend_radius_percent,
                                                contact_velocity_percent):
            if execute_error: raise RuntimeError(execute_error)
            if cancel.is_set(): raise RuntimeError("canceled")
            approach, contact = np.asarray(approach), np.asarray(contact)
            self.approach_trajectories.append(
                (approach.copy(), contact.copy(), approach_blend_radius_percent))
            self.commands.extend(["movel", "movel"])
            self.executed_targets.extend([approach.copy(), contact.copy()])
            self.velocities.extend([approach_velocity_percent, contact_velocity_percent])
            self.operations.extend([("movel", approach_velocity_percent),
                                    ("movel", contact_velocity_percent)])
            self.pose = contact.copy()
            return self.pose.copy()
        def execute_home_place_trajectory(self, home, place, token, cancel, feedback, *,
                                          home_velocity_percent, place_velocity_percent,
                                          home_blend_radius_percent):
            if execute_error: raise RuntimeError(execute_error)
            if cancel.is_set(): raise RuntimeError("canceled")
            home, place = np.asarray(home), np.asarray(place)
            self.trajectories.append((home.copy(), place.copy(), home_blend_radius_percent))
            self.commands.extend(["movej", "movej"])
            self.executed_targets.extend([home.copy(), place.copy()])
            self.velocities.extend([home_velocity_percent, place_velocity_percent])
            self.operations.append(("trajectory", home_velocity_percent, place_velocity_percent,
                                    home_blend_radius_percent))
            self.pose = self.place_pose.copy()
        def execute_lift_home_place_stream(self, lift_target, lift_start_z, home, place, token,
                                           cancel, feedback, **kwargs):
            assert controller.status()["confirmed_mm"] is None
            if execute_error: raise RuntimeError(execute_error)
            if cancel.is_set(): raise RuntimeError("canceled")
            home, place = np.asarray(home), np.asarray(place)
            self.streams.append((self.holding, kwargs["lift_blend_radius_percent"],
                                 kwargs["home_blend_radius_percent"]))
            self.commands.append("movel")
            self.executed_targets.append(lift_target.copy())
            self.velocities.append(kwargs["lift_velocity_percent"])
            if self.holding is True:
                self.commands.extend(["movej", "movej"])
                self.executed_targets.extend([home.copy(), place.copy()])
                self.velocities.extend([kwargs["home_velocity_percent"], kwargs["place_velocity_percent"]])
                self.pose = self.place_pose.copy()
            else:
                self.commands.append("movej")
                self.executed_targets.append(home.copy())
                self.velocities.append(kwargs["home_velocity_percent"])
                self.pose = self.home_pose.copy()
            self.operations.append(("stream", self.holding))
            return self.holding, self.pose.copy()
        def set_tool_power(self, enabled, token):
            assert token == "token" and self.busy
            self.operations.append(("power", enabled))
            return {"available": True, "voltage_type": 3 if enabled else 0,
                    "voltage_v": 24 if enabled else 0, "enabled": enabled}
        def interrupt(self): self.interrupted += 1; self.unknown = False; self.busy = False
        def lease_uncertain(self): return self.unknown

    port = Port()
    controller = MotionController(port, config, suction, clock=clock)
    obs = {"observation_id": "obs", "captured_at": clock(), "T_base_camera": np.eye(4),
           "result": {"T_camera_object": np.eye(4).tolist(), "screening": {"status": "pass_screening"}}}
    grasps = [{"grasp_id": "g1", "status": "reliable", "contact_region": {
        "center_obj": [0, 0, 0], "normal_obj": [0, 0, 1], "tangent_ref_obj": [1, 0, 0]}}]
    assert controller.load("client", obs, grasps, "result")[0] is True
    return controller, port, obs, config


@pytest.mark.parametrize("status", ["collision", "unknown", "skipped"])
def test_collision_markers_do_not_intercept_reviewed_motion(status):
    controller, port, _obs, _config = motion_setup()
    controller.review[2][0]["suction_collision"] = {"status": status}
    result = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                 "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)
    assert result["state"] == "ready" and port.commands == ["movej_p"]


def test_motion_controller_prepare_jog_crosses_zero_with_rotated_tcp():
    controller, port, _obs, _config = motion_setup()
    feedback = lambda _event: None
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, feedback)
    assert prepared["state"] == "ready" and prepared["confirmed_mm"] == pytest.approx(40)
    np.testing.assert_allclose(port.targets[0][1][:3, 3], [.012, .003, .02], atol=1e-9)
    expected_offsets = [20, 0, -10, 10]
    for delta, final in [(-20, 20), (-20, 0), (-10, -10), (20, 10)]:
        state = controller.jog({"client_id": "client", "session_id": prepared["session_id"],
                                "step_mm": delta}, feedback)
        assert state["state"] == "ready"
        assert state["confirmed_mm"] == pytest.approx(final)
    assert len(port.targets) == 5
    assert port.commands == ["movej_p", "movel", "movel", "movel", "movel"]
    assert port.released == []
    assert controller.stop("client", prepared["session_id"])["lease_retained"] is False
    assert port.released == ["token"]


def test_prepare_uses_the_screened_135_degree_contact_roll_for_robot_target():
    controller, port, obs, config = motion_setup()
    base_camera = np.eye(4)
    base_angle = np.deg2rad(25.)
    base_camera[:3, :3] = [[np.cos(base_angle), -np.sin(base_angle), 0.],
                           [np.sin(base_angle), np.cos(base_angle), 0.],
                           [0., 0., 1.]]
    base_camera[:3, 3] = [.1, -.05, .2]
    obs["T_base_camera"] = base_camera

    roll = np.deg2rad(135.)
    screened_contact_camera = np.eye(4)
    screened_contact_camera[:3, :3] = [[np.cos(roll), -np.sin(roll), 0.],
                                       [np.sin(roll), np.cos(roll), 0.],
                                       [0., 0., 1.]]
    screened_contact_camera[:3, 3] = [.02, -.01, .03]
    controller.review[2][0]["T_camera_contact"] = screened_contact_camera.tolist()
    controller.review[2][0]["roll_degrees"] = 135

    contact_base = rigid(base_camera @ screened_contact_camera)
    expected = tcp_target(contact_base, -contact_base[:3, 2], config["prepare_distance_m"],
                          configured_transform(config["T_contact_tcp"]))
    original_contact, original_normal = suction_pose(
        base_camera @ np.asarray(obs["result"]["T_camera_object"]),
        controller.review[2][0]["contact_region"])
    original_annotation_target = tcp_target(
        original_contact, original_normal, config["prepare_distance_m"],
        configured_transform(config["T_contact_tcp"]))

    prepared = controller.prepare({"client_id": "client", "observation_id": "obs",
                                   "result_id": "result", "grasp_id": "g1",
                                   "review_confirmed": True}, lambda _event: None)

    assert prepared["state"] == "ready"
    np.testing.assert_allclose(port.targets[0][1], expected, atol=1e-9)
    assert not np.allclose(port.targets[0][1][:3, :3], original_annotation_target[:3, :3])


def test_motion_controller_rejects_preparation_with_no_joint_limit_valid_ik():
    controller, port, _obs, _config = motion_setup()
    controller.review[2][0]["pregrasp_ik"] = {
        "checked": True,
        "reachable": False,
        "valid_solution_count": 0,
        "reason": "ALL_SOLUTIONS_OUT_OF_JOINT_LIMITS",
    }

    with pytest.raises(ValueError, match="all SDK IK branches exceed the configured joint limits"):
        controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                            "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)

    assert port.commands == []
    assert port.busy is False
    assert controller.status()["session_id"] == ""


def test_auto_suction_rejects_known_unreachable_final_pose_before_power_or_motion():
    controller, port, _obs, _config = motion_setup()
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)
    controller.session["grasp"]["analytic_ik"] = {
        "checked": True,
        "reachable": False,
        "valid_solution_count": 0,
        "reason": "ALL_SOLUTIONS_OUT_OF_JOINT_LIMITS",
    }

    with pytest.raises(ValueError, match="suction target has no executable IK solution"):
        controller.auto_suction({"client_id": "client", "session_id": prepared["session_id"]}, lambda _event: None)

    assert port.commands == ["movej_p"]
    assert port.operations == [("movej_p", 10)]
    assert controller.status()["state"] == "ready"


@pytest.mark.parametrize("home_source", ["controller", "yaml"])
def test_automatic_suction_uses_configured_points_speeds_and_returns_after_release(home_source):
    controller, port, _obs, config = motion_setup()
    home_joints = port.home_joints
    if home_source == "yaml":
        home_joints = np.array([8., 11., 105., -2., 54., 9.])
        config["home_joint_degrees"] = home_joints.tolist()
        port.joint_poses[tuple(home_joints)] = port.home_pose
        port.initial_joints = lambda: pytest.fail("YAML home must override the controller posture")
    config["workspace_m"][0][1] = -.252385  # Placement lies outside the grasp workspace.
    check_path = port.check_path

    def check_workspace(actual, target, session, guard):
        screen_workspace([actual, target], config, controller.suction, guard)
        check_path(actual, target, session, guard)

    port.check_path = check_workspace
    feedback = lambda _event: None
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, feedback)
    assert prepared["auto_suction_ready"] is True
    with pytest.raises(ValueError, match="identity"):
        controller.auto_suction({"client_id": "other", "session_id": prepared["session_id"]}, feedback)
    assert controller.status()["state"] == "ready"

    complete = controller.auto_suction({"client_id": "client", "session_id": prepared["session_id"]}, feedback)
    assert complete["state"] == "completed"
    automatic_timings = controller.automatic_timing_snapshot()
    assert set(automatic_timings) == {
        "vacuum_enable_ms", "approach_contact_ms", "lift_home_place_ms",
        "vacuum_disable_ms", "return_home_ms",
    }
    assert all(value >= 0 for value in automatic_timings.values())
    assert complete["confirmed_mm"] is None and complete["auto_suction_ready"] is False
    assert port.commands == ["movej_p", "movel", "movel", "movel", "movej", "movej", "movej"]
    assert port.velocities == [10, 20, 5, 10, 11, 12, 13]
    assert port.operations == ([("movej_p", 10), ("power", True), ("movel", 20),
                               ("movel", 5)]
                              + ([("initial_joints", None)] if home_source == "controller" else [])
                              + [("place_fk", None), ("stream", True),
                                 ("power", False), ("movej", 13)])
    assert complete["tool_power"]["voltage_v"] == 0
    first, contact, lift = [target for _actual, target in port.targets[1:]]
    place = port.place_pose
    np.testing.assert_array_equal(port.executed_targets[-3], home_joints)
    np.testing.assert_array_equal(port.executed_targets[-2], config["place_joint_degrees"])
    np.testing.assert_array_equal(port.executed_targets[-1], home_joints)
    assert port.streams == [(True, 100, 5)]
    assert port.approach_trajectories[0][2] == 100
    assert np.linalg.norm(first[:3, 3] - port.targets[0][1][:3, 3]) == pytest.approx(.035)
    assert np.linalg.norm(contact[:3, 3] - first[:3, 3]) == pytest.approx(.01)
    assert contact[2, 3] == pytest.approx(first[2, 3] - .01)
    np.testing.assert_allclose(lift[:3, 3] - contact[:3, 3], [0, 0, .05], atol=1e-9)
    np.testing.assert_allclose(port.pose, port.home_pose, atol=1e-9)
    assert not np.allclose(place[:3, :3], port.home_pose[:3, :3])
    assert not np.allclose(place[:3, :3], lift[:3, :3])
    assert place[1, 3] < config["workspace_m"][0][1]
    with pytest.raises(ValueError, match="workspace"):
        screen_workspace([place], config, controller.suction)
    with pytest.raises(ValueError, match="signed travel"):
        controller.jog({"client_id": "client", "session_id": prepared["session_id"], "step_mm": -1}, feedback)


def test_automatic_suction_without_object_turns_off_and_returns_to_initial_posture():
    controller, port, _obs, _config = motion_setup(holding=False)
    feedback = lambda _event: None
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, feedback)

    complete = controller.auto_suction({"client_id": "client", "session_id": prepared["session_id"]}, feedback)

    assert complete["state"] == "missed" and complete["tool_power"]["voltage_v"] == 0
    assert port.commands == ["movej_p", "movel", "movel", "movel", "movej"]
    assert port.operations[-2:] == [("stream", False), ("power", False)]
    assert ("power", False) in port.operations
    assert len(port.targets) == 4
    np.testing.assert_allclose(port.pose, port.home_pose, atol=1e-9)


def test_automatic_suction_does_not_check_vacuum_or_transit_after_short_lift():
    controller, port, _obs, _config = motion_setup()
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)
    def short_lift(target, lift_start_z, *_args, **_kwargs):
        port.pose = target.copy()
        port.pose[2, 3] -= .02
        raise ValueError("vertical lift height 0.030000 m is below the configured minimum 0.040000 m")

    port.execute_lift_home_place_stream = short_lift
    with pytest.raises(ValueError, match="below the configured minimum 0.040000 m"):
        controller.auto_suction({"client_id": "client", "session_id": prepared["session_id"]}, lambda _: None)

    assert controller.status()["state"] == "blocked"
    assert port.streams == []
    assert not any(operation[0] == "stream" for operation in port.operations)
    assert controller.status()["tool_power"]["voltage_v"] == 24


def test_automatic_prepare_treats_wapr_screening_as_diagnostic():
    controller, port, _obs, _config = motion_setup()
    controller.review[1]["result"]["screening"] = {"status": "insufficient_evidence"}

    ready = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                "grasp_id": "g1"}, lambda _event: None, automatic=True)

    assert ready["state"] == "ready"
    assert port.commands == ["movej_p"]


def test_completed_automatic_cycle_closes_without_interrupting_robot():
    controller, port, _obs, _config = motion_setup(holding=False)
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)
    missed = controller.auto_suction({"client_id": "client", "session_id": prepared["session_id"]},
                                     lambda _event: None)

    closed = controller.close_completed("client", missed["session_id"])

    assert closed["session_id"] == "" and closed["lease_retained"] is False
    assert port.interrupted == 0 and port.released == ["token"]


@pytest.mark.parametrize("failure", ["action", "position", "orientation", "stop"])
def test_final_return_requires_power_off_and_confirmed_arrival_before_completion(failure):
    controller, port, _obs, _config = motion_setup()
    events = []
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, events.append)
    execute = port.execute

    def fail_return(target, token, cancel, feedback, **kwargs):
        returning = controller.status()["state"] == "returning_after_place"
        if returning:
            assert controller.status()["tool_power"]["voltage_v"] == 0
            assert port.operations[-1] == ("power", False)
            if failure == "action":
                raise RuntimeError("final return action failed")
            if failure == "stop":
                controller.stop("client", prepared["session_id"])
        execute(target, token, cancel, feedback, **kwargs)
        if returning and failure == "position":
            port.pose[0, 3] += .01
        if returning and failure == "orientation":
            port.pose[:3, :3] = port.pose[:3, :3] @ np.diag([-1, -1, 1])

    port.execute = fail_return
    with pytest.raises((RuntimeError, ValueError), match="final|canceled"):
        controller.auto_suction({"client_id": "client", "session_id": prepared["session_id"]}, events.append)
    assert controller.status()["state"] == "blocked"
    assert controller.status()["tool_power"]["voltage_v"] == 0
    assert not any(event["state"] == "completed" for event in events)
    assert [op for op in port.operations if op[0] == "power"] == [("power", True), ("power", False)]


def test_automatic_suction_with_unknown_vacuum_state_keeps_power_on_and_blocks():
    controller, port, _obs, _config = motion_setup(holding=None)
    feedback = lambda _event: None
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, feedback)

    with pytest.raises(ValueError, match="真空状态仍未知"):
        controller.auto_suction({"client_id": "client", "session_id": prepared["session_id"]}, feedback)

    assert controller.status()["state"] == "blocked"
    assert controller.status()["tool_power"]["voltage_v"] == 24
    assert port.commands == ["movej_p", "movel", "movel", "movel", "movej"]
    assert port.operations[-1] == ("stream", None)


@pytest.mark.parametrize("failure", ["action", "position", "orientation", "stop"])
def test_automatic_suction_place_requires_confirmed_arrival_before_power_off(failure):
    controller, port, _obs, _config = motion_setup()
    feedback = lambda _event: None
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, feedback)
    execute = port.execute_lift_home_place_stream

    def fail_place(lift, start_z, home, place, token, cancel, callback, **kwargs):
        placing = controller.status()["state"] == "transiting_to_place"
        if placing and failure == "action":
            raise RuntimeError("conditional place trajectory failed")
        if placing and failure == "stop":
            controller.stop("client", prepared["session_id"])
        holding, actual = execute(lift, start_z, home, place, token, cancel, callback, **kwargs)
        if placing and failure == "position":
            actual[0, 3] += .01
        if placing and failure == "orientation":
            actual[:3, :3] = actual[:3, :3] @ np.diag([-1, -1, 1])
        return holding, actual

    port.execute_lift_home_place_stream = fail_place
    with pytest.raises((RuntimeError, ValueError), match="place|trajectory|canceled"):
        controller.auto_suction({"client_id": "client", "session_id": prepared["session_id"]}, feedback)

    assert controller.status()["state"] == "blocked"
    assert controller.status()["tool_power"]["voltage_v"] == 24
    assert ("power", False) not in port.operations


@pytest.mark.parametrize("failure", ["initial_query", "action", "position", "orientation", "place_fk", "stop"])
def test_automatic_suction_requires_valid_transit_targets_before_power_off(failure):
    controller, port, _obs, _config = motion_setup()
    feedback = lambda _event: None
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, feedback)
    execute_trajectory = port.execute_lift_home_place_stream

    def fail_trajectory(lift, start_z, home, place, token, cancel, callback, **kwargs):
        transiting = controller.status()["state"] == "transiting_to_place"
        if transiting and failure == "action":
            raise RuntimeError("conditional lift-home-place trajectory failed")
        if transiting and failure == "stop":
            controller.stop("client", prepared["session_id"])
        holding, actual = execute_trajectory(lift, start_z, home, place, token, cancel, callback, **kwargs)
        if transiting and failure == "position":
            actual[0, 3] += .01
        if transiting and failure == "orientation":
            actual[:3, :3] = actual[:3, :3] @ np.diag([-1, -1, 1])
        return holding, actual

    def fail_query(*_args):
        raise ValueError("initial posture or placement FK unavailable")

    port.execute_lift_home_place_stream = fail_trajectory
    if failure == "initial_query":
        port.initial_joints = fail_query
    if failure == "place_fk":
        forward_kinematics = port.forward_kinematics
        def fail_place_fk(joints):
            if np.array_equal(joints, port.place_joints):
                return fail_query()
            return forward_kinematics(joints)
        port.forward_kinematics = fail_place_fk
    with pytest.raises((RuntimeError, ValueError), match="home|place|trajectory|initial posture|canceled"):
        controller.auto_suction({"client_id": "client", "session_id": prepared["session_id"]}, feedback)
    assert len(port.streams) <= (0 if failure in ("initial_query", "place_fk") else 1)
    assert controller.status()["state"] == "blocked"
    assert controller.status()["tool_power"]["voltage_v"] == 24
    assert ("power", False) not in port.operations


def test_automatic_suction_failure_blocks_session_without_retrying():
    controller, port, _obs, _config = motion_setup()
    feedback = lambda _event: None
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, feedback)
    def fail_at_contact(*_args, **_kwargs):
        raise RuntimeError("contact segment failed")

    port.execute_approach_contact_trajectory = fail_at_contact
    request = {"client_id": "client", "session_id": prepared["session_id"]}
    with pytest.raises(RuntimeError, match="contact segment failed"):
        controller.auto_suction(request, feedback)
    assert controller.status()["state"] == "blocked"
    assert port.commands == ["movej_p"]
    assert controller.status()["tool_power"]["voltage_v"] == 24
    assert [operation for operation in port.operations if operation[0] == "power"] == [("power", True)]
    with pytest.raises(ValueError, match="preparation position"):
        controller.auto_suction(request, feedback)
    assert port.commands == ["movej_p"]


@pytest.mark.parametrize("fail_enabled", [True, False])
def test_automatic_suction_power_failure_blocks_without_retrying_or_claiming_success(fail_enabled):
    controller, port, _obs, _config = motion_setup()
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)
    set_power = port.set_tool_power

    def fail_power(enabled, token):
        if enabled == fail_enabled:
            raise TimeoutError("power response lost")
        return set_power(enabled, token)

    port.set_tool_power = fail_power
    with pytest.raises(TimeoutError, match="power response lost"):
        controller.auto_suction({"client_id": "client", "session_id": prepared["session_id"]}, lambda _event: None)
    status = controller.status()
    assert status["state"] == "blocked"
    assert status["auto_suction_ready"] is False
    assert status["tool_power"]["available"] is False
    assert "power response lost" in status["tool_power"]["message"]
    assert port.commands == (["movej_p"] if fail_enabled else
                             ["movej_p", "movel", "movel", "movel", "movej", "movej"])


def test_automatic_suction_stop_during_lift_keeps_vacuum_on():
    controller, port, _obs, _config = motion_setup()
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)
    execute = port.execute_lift_home_place_stream

    def stop_lift(lift, start_z, home, place, token, cancel, callback, **kwargs):
        if controller.status()["state"] == "transiting_to_place":
            controller.stop("client", prepared["session_id"])
        return execute(lift, start_z, home, place, token, cancel, callback, **kwargs)

    port.execute_lift_home_place_stream = stop_lift
    with pytest.raises(RuntimeError, match="canceled"):
        controller.auto_suction({"client_id": "client", "session_id": prepared["session_id"]}, lambda _event: None)
    assert controller.status()["state"] == "blocked"
    assert controller.status()["tool_power"]["voltage_v"] == 24
    assert [operation for operation in port.operations if operation[0] == "power"] == [("power", True)]


def test_automatic_suction_releases_power_after_lift_even_when_browser_disconnects():
    controller, port, _obs, _config = motion_setup()
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)
    execute = port.execute_lift_home_place_stream

    def disconnect(lift, start_z, home, place, token, cancel, callback, **kwargs):
        controller.detach("client")
        return execute(lift, start_z, home, place, token, cancel, callback, **kwargs)

    port.execute_lift_home_place_stream = disconnect
    result = controller.auto_suction({"client_id": "client", "session_id": prepared["session_id"]}, lambda _event: None)
    assert result["state"] == "completed" and result["tool_power"]["voltage_v"] == 0
    assert port.operations[-2:] == [("power", False), ("movej", 13)]
    controller.tick()
    assert port.released == ["token"]


def test_motion_rejects_wrong_owner_and_out_of_range_without_poisoning_ready_session():
    controller, _port, _obs, _config = motion_setup()
    feedback = lambda _event: None
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, feedback)
    with pytest.raises(ValueError, match="identity"):
        controller.jog({"client_id": "other", "session_id": prepared["session_id"], "step_mm": -1}, feedback)
    with pytest.raises(ValueError, match="signed travel"):
        controller.jog({"client_id": "client", "session_id": prepared["session_id"], "step_mm": -61}, feedback)
    assert controller.status()["state"] == "ready"
    with pytest.raises(ValueError, match="existing motion session"):
        controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                            "grasp_id": "g1", "review_confirmed": True}, feedback)
    assert controller.status()["state"] == "ready"


def test_motion_action_failure_blocks_and_retains_unknown_lease_until_stop():
    controller, port, _obs, _config = motion_setup(execute_error="result lost", unknown=True)
    with pytest.raises(RuntimeError, match="result lost"):
        controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                            "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)
    status = controller.status()
    assert status["state"] == "blocked" and status["lease_retained"] is True
    assert status["cancel_reason"] == "motion operation failed: RuntimeError: result lost"
    assert port.released == []
    closed = controller.stop("client", status["session_id"])
    assert closed["session_id"] == "" and closed["lease_retained"] is False
    assert port.interrupted == 1


def test_motion_watchdog_preserves_validation_exception_as_cancel_reason():
    controller, port, _obs, _config = motion_setup()
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)

    def fail_validation(_token):
        raise TimeoutError("ROS service /r/task_control (STATUS) timed out after 8s")

    port.validate = fail_validation
    error = controller.tick()

    assert isinstance(error, TimeoutError)
    assert str(error) == "ROS service /r/task_control (STATUS) timed out after 8s"
    assert controller.cancel.is_set()
    assert controller.status()["cancel_reason"] == (
        "watchdog validation failed: TimeoutError: ROS service /r/task_control (STATUS) timed out after 8s")
    with pytest.raises(ValueError, match="session stopped; infer again: watchdog validation failed: TimeoutError"):
        controller._guard()
    assert port.interrupted == 1


def test_motion_watchdog_ignores_expected_lease_revocation_during_stop():
    controller, port, _obs, _config = motion_setup()
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)

    def revoked_during_validation(_token):
        controller.cancel.set()
        raise ValueError("driver task lease status is not valid: token was revoked by stop")

    port.validate = revoked_during_validation

    assert controller.tick() is None
    assert controller.status()["cancel_reason"] == ""
    assert controller.status()["state"] == "ready"
    assert controller.status()["session_id"] == prepared["session_id"]


def test_motion_does_not_stop_or_poison_another_owner_when_lease_is_refused():
    controller, port, _obs, _config = motion_setup()
    port.acquire = lambda *_args: (_ for _ in ()).throw(ValueError("arm already has another owner"))
    with pytest.raises(ValueError, match="another owner"):
        controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                            "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)
    assert port.interrupted == 0
    status = controller.status()
    controller.stop("client", status["session_id"])
    assert port.interrupted == 0


def test_motion_requires_explicit_confirmation_for_screening_warning():
    controller, port, obs, _config = motion_setup()
    obs["result"]["screening"]["status"] = "insufficient_evidence"
    with pytest.raises(ValueError, match="warning"):
        controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                            "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)
    assert port.targets == []


def test_motion_lease_renews_without_browser_heartbeat():
    now = [10.]
    controller, port, _obs, _config = motion_setup(clock=lambda: now[0])
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)
    now[0] += 2.1
    controller.tick()
    assert controller.status()["state"] == "ready"
    assert controller.status()["lease_retained"] is True
    assert port.interrupted == 0


def test_watchdog_ignores_reply_for_a_session_closed_and_replaced_while_checking():
    controller, port, obs, _config = motion_setup()
    grasps = controller.review[2]
    command = {"client_id": "client", "observation_id": "obs", "result_id": "result",
               "grasp_id": "g1", "review_confirmed": True}
    controller.prepare(command, lambda _: None)
    entered, finish = threading.Event(), threading.Event()
    errors = []

    def stale_validation(_token):
        entered.set()
        assert finish.wait(2)
        raise ValueError("task token is absent, expired, or does not own this arm")

    port.validate = stale_validation
    watchdog = threading.Thread(target=lambda: errors.append(controller.tick()))
    watchdog.start()
    try:
        assert entered.wait(1)
        controller.session["jog"].state = "completed"
        controller.close_completed("client", controller.session["id"])
        port.validate = lambda _: None
        controller.load("client", obs, grasps, "result")
        controller.prepare(command, lambda _: None)
        new_session = controller.session["id"]
    finally:
        finish.set()
        watchdog.join(2)
    assert errors == [None]
    assert controller.session["id"] == new_session
    assert controller.status()["cancel_reason"] == ""
    assert not controller.cancel.is_set() and port.interrupted == 0


def test_watchdog_does_not_inspect_a_pending_acquire():
    controller, port, _obs, _config = motion_setup()
    entered, finish = threading.Event(), threading.Event()
    result = []
    original_context = port.context

    def acquire(*args):
        entered.set()
        assert finish.wait(2)
        return "token"

    port.acquire = acquire
    worker = threading.Thread(target=lambda: result.append(controller.prepare({
        "client_id": "client", "observation_id": "obs", "result_id": "result",
        "grasp_id": "g1", "review_confirmed": True}, lambda _: None)))
    worker.start()
    try:
        assert entered.wait(1)
        port.context = lambda: (_ for _ in ()).throw(AssertionError("ACQUIRE is still pending"))
        assert controller.tick() is None
        assert not controller.cancel.is_set()
    finally:
        port.context = original_context
        finish.set()
        worker.join(2)
    assert result[0]["state"] == "ready"


def test_watchdog_skips_validation_while_completed_lease_is_being_released():
    controller, port, _obs, _config = motion_setup()
    controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                        "grasp_id": "g1", "review_confirmed": True}, lambda _: None)
    controller.session["jog"].state = "completed"
    entered, finish = threading.Event(), threading.Event()
    original_release = port.release

    def release(token):
        entered.set()
        assert finish.wait(2)
        original_release(token)

    port.release = release
    port.validate = lambda _: (_ for _ in ()).throw(AssertionError("must not validate a closing token"))
    worker = threading.Thread(target=controller.close_completed, args=("client", controller.session["id"]))
    worker.start()
    try:
        assert entered.wait(1)
        assert controller.tick() is None
        assert not controller.cancel.is_set()
    finally:
        finish.set()
        worker.join(2)
    assert controller.session is None


def test_watchdog_renews_before_status_query_can_consume_remaining_ttl():
    now = [10.]
    controller, port, _obs, _config = motion_setup(clock=lambda: now[0])
    controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                        "grasp_id": "g1", "review_confirmed": True}, lambda _: None)
    order = []
    port.renew = lambda *a: order.append("renew")
    port.validate = lambda *a: order.append("status")
    now[0] += 2.1
    assert controller.tick() is None
    assert order == ["renew", "status"]


def test_disconnect_does_not_interrupt_active_prepare_and_releases_after_completion():
    controller, port, _obs, _config = motion_setup()
    entered, finish = threading.Event(), threading.Event()
    original_execute = port.execute

    def slow_execute(target, token, cancel, feedback, *, command="movel", velocity_percent=None):
        entered.set()
        assert finish.wait(3)
        original_execute(target, token, cancel, feedback, command=command, velocity_percent=velocity_percent)

    port.execute = slow_execute
    outcome = []
    worker = threading.Thread(target=lambda: outcome.append(controller.prepare(
        {"client_id": "client", "observation_id": "obs", "result_id": "result",
         "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)))
    worker.start()
    try:
        assert entered.wait(2)
        controller.detach("client")
        controller.tick()
        assert not controller.cancel.is_set()
        assert port.interrupted == 0 and port.released == []
    finally:
        finish.set()
        worker.join(3)
    assert not worker.is_alive() and outcome[0]["state"] == "ready"
    controller.tick()
    assert port.released == ["token"] and port.interrupted == 0
    assert controller.status()["session_id"] == ""


def test_detached_session_keeps_lease_when_release_is_uncertain():
    controller, port, _obs, _config = motion_setup(unknown=True)
    controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                        "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)
    controller.detach("client")
    controller.tick()
    assert controller.status()["lease_retained"] is True
    assert controller.status()["session_id"] and port.interrupted == 0


def test_observation_has_no_time_expiry_before_prepare_or_during_jog():
    now = [10.]
    controller, port, obs, _config = motion_setup(clock=lambda: now[0])
    obs["captured_at"] = -10000.
    now[0] += 3600
    assert controller.readiness()[0]
    command = {"client_id": "client", "observation_id": "obs", "result_id": "result",
               "grasp_id": "g1", "review_confirmed": True}
    prepared = controller.prepare(command, lambda _: None)
    now[0] += 3600
    moved = controller.jog({"client_id": "client", "session_id": prepared["session_id"], "step_mm": -1}, lambda _: None)
    assert moved["confirmed_mm"] == pytest.approx(39)


def test_motion_context_change_blocks_session():
    controller, port, _obs, _config = motion_setup()
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)
    port.context = lambda: {"tool": "other", "motion_allowed": True}
    with pytest.raises(ValueError, match="context changed"):
        controller.jog({"client_id": "client", "session_id": prepared["session_id"], "step_mm": -1}, lambda _event: None)
    assert controller.status()["state"] == "blocked"


def test_motion_rejects_second_jog_while_action_is_in_flight():
    controller, port, _obs, _config = motion_setup()
    prepared = controller.prepare({"client_id": "client", "observation_id": "obs", "result_id": "result",
                                   "grasp_id": "g1", "review_confirmed": True}, lambda _event: None)
    entered, finish = threading.Event(), threading.Event()
    original_execute = port.execute

    def slow_execute(target, token, cancel, feedback, *, command="movel", velocity_percent=None):
        entered.set()
        finish.wait(1)
        original_execute(target, token, cancel, feedback, command=command, velocity_percent=velocity_percent)

    port.execute = slow_execute
    outcome = []
    thread = threading.Thread(target=lambda: outcome.append(controller.jog(
        {"client_id": "client", "session_id": prepared["session_id"], "step_mm": -1}, lambda _event: None)))
    thread.start()
    assert entered.wait(1)
    with pytest.raises(ValueError, match="not queued"):
        controller.jog({"client_id": "client", "session_id": prepared["session_id"], "step_mm": -1}, lambda _event: None)
    finish.set(); thread.join(1)
    assert not thread.is_alive() and outcome[0]["confirmed_mm"] == pytest.approx(39)


def test_suction_workspace_checks_body_and_tcp():
    _controller, _port, _obs, config = motion_setup()
    config["T_contact_tcp"] = np.eye(4).tolist()
    suction = {"cup_diameter_m": .01, "body_radius_m": .008, "body_length_m": .04}
    pose = np.eye(4)
    screen_workspace([pose], config, suction)
    config["workspace_m"][0][2] = -.04
    with pytest.raises(ValueError, match="workspace"):
        screen_workspace([pose], config, suction)
    config["workspace_m"][0][2] = -1
    pose[0, 3] = 1.01
    with pytest.raises(ValueError, match="workspace"):
        screen_workspace([pose], config, suction)


def test_history_request_carries_capture_identity_and_instance_metadata():
    store = ObservationStore()
    oid = store.freeze(rgb=np.zeros((2, 2, 3), np.uint8), depth_m=np.ones((2, 2), np.float32),
                       K=np.eye(3), timestamp_ns=1794470462051315677, camera_frame='right_optical')
    store.set_mask(oid, np.ones((2, 2), np.uint8))
    _, request = store.request(oid, object_id='plug', model_sha256='hash')
    assert request['capture_timestamp_ns'] == '1794470462051315677'
    assert request['camera_frame'] == 'right_optical'
    assert request['mask_source'] == 'manual'
    assert request['instance_id'] is None
