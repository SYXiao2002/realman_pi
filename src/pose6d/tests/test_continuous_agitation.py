"""Continuous scene recovery. Fake services only; no physical feeder or arm."""

import copy
import threading
from types import SimpleNamespace

import numpy as np
import pytest

from pose6d.continuous import (batch_rejection_summary, no_candidate_action,
                               select_highest_suction_candidate)


def low_pose():
    return {"status": "ok", "pose_reliable": False, "selection_status": "deprecated",
            "selection_reason": "WITHIN_GROUP_BELOW_THRESHOLD", "instance_id": "instance"}


def rejected_pose(reason="DOWN_ANGLE_EXCEEDED", **extra):
    return {"status": "ok", "pose_reliable": True, "selection_status": "no_candidate",
            "suction_screening_rejections": [{"reason": reason, **extra}], "instance_id": "instance"}


@pytest.mark.parametrize("rows,cooled,expected", [
    ([low_pose()], 0, "agitate"),
    ([low_pose(), rejected_pose()], 0, "agitate"),
    ([rejected_pose("SUCTION_PATH_COLLISION")], 0, "agitate"),
    ([rejected_pose("NO_ROLL_WITH_CONTACT_AND_PREPARE_IK")], 0, "agitate"),
    ([rejected_pose("PREPARE_WORKSPACE_INVALID", workspace_valid=False)], 0, "agitate"),
    ([low_pose()], 1, "cooldown"),
    ([], 0, "retry"),
    ([{"status": "error"}, low_pose()], 0, "retry"),
    ([{"status": "ok", "selection_status": "unavailable"}], 0, "unavailable"),
    ([rejected_pose("SUCTION_CHECK_UNAVAILABLE")], 0, "unavailable"),
    ([rejected_pose("PREPARE_WORKSPACE_INVALID", workspace_reason="workspace 检查配置无效")], 0, "unavailable"),
    ([rejected_pose("ANNOTATION_DEPRECATED")], 0, "unavailable"),
])
def test_only_scene_rejections_request_agitation(rows, cooled, expected):
    assert no_candidate_action(rows, cooled) == expected


def test_batch_rejection_summary_names_instances_stages_and_measurements():
    summary = batch_rejection_summary([
        {**low_pose(), "within_group": 8.75, "reliability_threshold": 10.0},
        {**rejected_pose(), "instance_id": "observation:12",
         "suction_screening_rejections": [
             {"grasp_id": "side", "reason": "DOWN_ANGLE_EXCEEDED",
              "down_angle_deg": 72.3, "maximum_down_angle_deg": 60.0},
             {"grasp_id": "top", "reason": "SUCTION_PATH_COLLISION",
              "suction_collision": {"reason": "吸取路径上有物体"}},
         ]},
    ])

    assert summary == (
        "实例 #instance：位姿可靠性筛选未通过（within_group 8.750 < 10.000）；"
        "实例 #12：吸取位 side 下压角 72.3° 超过上限 60.0°；"
        "实例 #12：吸取位 top 吸取通道碰撞（吸取路径上有物体）")


def test_batch_rejection_summary_explains_incomplete_ik_check():
    summary = batch_rejection_summary([{
        "instance_id": "observation:2", "selection_status": "unavailable",
        "suction_screening_rejections": [{
            "grasp_id": "top", "reason": "SUCTION_CHECK_UNAVAILABLE",
            "check_failures": [{"stage": "contact_ik", "roll_degrees": 45,
                                "reason": "SDK_UNAVAILABLE"}],
        }],
    }])
    assert summary == "实例 #2：吸取位 top IK 可达性检查未完成（接触位 IK roll 45°：SDK_UNAVAILABLE）"


def test_batch_rejection_summary_shows_each_failed_roll_stage():
    summary = batch_rejection_summary([rejected_pose(
        "NO_ROLL_WITH_CONTACT_AND_PREPARE_IK",
        grasp_id="top",
        roll_rejections={"contact_ik_unreachable_rolls": [0, 45],
                         "prepare_ik_unreachable_rolls": [90, 135]},
    )])
    assert summary == (
        "实例 #instance：吸取位 top 八种 roll 均未通过（接触位 IK 无解：0°、45°；"
        "准备位 IK 无解：90°、135°）")


def test_highest_base_contact_candidate_wins_then_joint_travel_breaks_height_ties():
    candidates = [
        {"instance_id": "lower", "suction_contact_z_base_m": .3,
         "suction_joint_travel_score_deg": 1.},
        {"instance_id": "high_slow", "suction_contact_z_base_m": .5,
         "suction_joint_travel_score_deg": 80.},
        {"instance_id": "high_fast", "suction_contact_z_base_m": .5,
         "suction_joint_travel_score_deg": 12.},
    ]

    selected = select_highest_suction_candidate(candidates)

    assert selected["instance_id"] == "high_fast"


def make_runner(rows=None, *, detection=True):
    pytest.importorskip("rclpy")
    pytest.importorskip("realman_msgs")
    from pose6d_bridge.node import PoseBridge, validate_continuous_config

    events, operations, logs = [], [], []
    run = {"run_id": "run", "request_id": "request", "client_id": "client", "object_id": "obj",
           "state": "running", "cycle": 0, "success_count": 0, "miss_count": 0, "empty_count": 0,
           "consecutive_agitations": 0, "agitation_count": 0}
    busy = threading.Lock()
    busy.acquire()
    bridge = SimpleNamespace(
        continuous_config=validate_continuous_config({
            "empty_scene_wait_sec": .001, "service_retry_wait_sec": .001,
            "agitation": {"enabled": True, "settle_sec": 0, "maximum_consecutive": 3},
        }),
        motion_config={"lease_ttl_sec": 15., "service_timeout_sec": 3., "timeout_sec": 10.},
        continuous_lock=threading.RLock(), continuous_stop=threading.Event(), continuous_run=run,
        continuous_last={},
        observation_owner="client", active_review_client="client", owner_lock=threading.Lock(),
        disconnected_clients=set(), connected_clients={"client"}, busy=busy,
        store=SimpleNamespace(clear=lambda: operations.append("clear"),
                              get=lambda _: {"T_base_camera": np.eye(4)}),
        motion=SimpleNamespace(status=lambda: {"session_id": "", "lease_retained": False},
                               invalidate_review=lambda _: operations.append("invalidate")),
        motion_port=SimpleNamespace(acquire=lambda *_: (operations.append("acquire") or "token"),
                                    assert_feeder_clear=lambda: operations.append("guard"),
                                    renew=lambda *_: operations.append("renew"),
                                    release=lambda _: operations.append("release")),
        feeder_port=SimpleNamespace(trigger=lambda _: (operations.append("trigger") or {"pulse_ms": 1})),
        emit=lambda client, request, event: events.append(event),
        get_logger=lambda: SimpleNamespace(error=logs.append),
        capture=lambda _: (operations.append("capture") or {"observation_id": "obs", "T_base_camera": np.eye(4)}),
        segment=lambda *a, **kw: {"detections": [{"status": "ok", "valid_depth_pixels": 4}] if detection else []},
        batch_infer=lambda *a: {"results": copy.deepcopy([low_pose()] if rows is None else rows)},
    )
    bridge._continuous_update = lambda run, **fields: PoseBridge._continuous_update(bridge, run, **fields)
    bridge.agitate_continuous = lambda run: PoseBridge.agitate_continuous(bridge, run)
    return bridge, run, events, operations


def test_first_unsuitable_scene_triggers_once_then_recaptures_and_caps_at_three():
    from pose6d_bridge.node import PoseBridge

    bridge, run, events, ops = make_runner()
    PoseBridge.run_continuous(bridge, run)
    assert ops.count("trigger") == 3 and ops.count("capture") == 4
    assert run["state"] == "fault" and "连续柔振 3 次" in run["last_error"]
    assert run["agitation_count"] == 3
    assert ops.index("capture") < ops.index("acquire") < ops.index("guard") < ops.index("trigger")
    assert ops.index("trigger") < ops.index("release") < ops.index("capture", ops.index("capture") + 1)
    assert any(e.get("stage") == "agitation_settling" for e in events)
    assert not bridge.busy.locked()


@pytest.mark.parametrize("rows", [
    [{"status": "error"}],
    [{"status": "ok", "selection_status": "unavailable"}],
    [rejected_pose("SUCTION_CHECK_UNAVAILABLE")],
])
def test_vision_and_check_errors_never_pulse(rows):
    from pose6d_bridge.node import PoseBridge

    bridge, run, _events, ops = make_runner(rows)
    PoseBridge.run_continuous(bridge, run)
    assert "trigger" not in ops and run["state"] == "fault"


def test_empty_segmentation_waits_without_pulsing():
    from pose6d_bridge.node import PoseBridge

    bridge, run, _events, ops = make_runner(detection=False)
    bridge.segment = lambda *a, **kw: (bridge.continuous_stop.set() or {"detections": []})
    PoseBridge.run_continuous(bridge, run)
    assert run["state"] == "stopped" and "trigger" not in ops


def test_cooldown_only_waits_without_pulsing(monkeypatch):
    from pose6d_bridge.node import PoseBridge

    bridge, run, _events, ops = make_runner()

    def filter_batch(*args):
        bridge.continuous_stop.set()
        return [], 1

    monkeypatch.setattr("pose6d_bridge.node.MissedTargetCooldown.filter_batch", filter_batch)
    PoseBridge.run_continuous(bridge, run)
    assert run["candidate_reason"] == "cooldown" and "trigger" not in ops


@pytest.mark.parametrize("stop_at", ["before", "guard", "trigger"])
def test_stopping_does_not_start_another_capture_or_pulse(stop_at):
    from pose6d_bridge.node import PoseBridge

    bridge, run, _events, ops = make_runner()
    if stop_at == "before":
        bridge.continuous_stop.set()
    elif stop_at == "guard":
        bridge.motion_port.assert_feeder_clear = lambda: bridge.continuous_stop.set()
    else:
        bridge.feeder_port.trigger = lambda _: (bridge.continuous_stop.set() or ops.append("trigger") or {"pulse_ms": 1})
    PoseBridge.run_continuous(bridge, run)
    assert ops.count("trigger") == (1 if stop_at == "trigger" else 0)
    assert ops.count("capture") == (0 if stop_at == "before" else 1)
    assert run["state"] == "stopped"


def test_failed_trigger_pauses_without_retrying():
    from pose6d_bridge.node import PoseBridge

    bridge, run, _events, ops = make_runner()

    def fail(_):
        ops.append("trigger")
        raise TimeoutError("结果未知")

    bridge.feeder_port.trigger = fail
    PoseBridge.run_continuous(bridge, run)
    assert ops.count("trigger") == 1 and ops.count("capture") == 1
    assert run["state"] == "fault" and "结果未知" in run["last_error"]
    assert ops[-1] == "invalidate"
    assert "release" in ops


def test_guard_failure_prevents_vibration():
    from pose6d_bridge.node import PoseBridge

    bridge, run, _events, ops = make_runner()
    bridge.motion_port.assert_feeder_clear = lambda: (_ for _ in ()).throw(ValueError("未在初始位"))
    PoseBridge.run_continuous(bridge, run)
    assert "trigger" not in ops and "release" in ops
    assert "未在初始位" in run["last_error"]


def test_agitation_clears_old_position_cooldown_and_eligible_scene_resets_limit(tmp_path):
    import json

    from pose6d_bridge.node import PoseBridge

    good = {"status": "ok", "pose_reliable": True, "selection_status": "eligible",
            "suction_ready": True, "suction_grasp_id": "top", "instance_id": "instance",
            "T_camera_object": np.eye(4).tolist(), "screening_status": "pass_screening",
            "suction_contact_z_base_m": .3, "suction_joint_travel_score_deg": 1.}
    bridge, run, _events, ops = make_runner()
    bridge.continuous_cycle_log = tmp_path / "pose6d_vision" / "continuous_cycles.jsonl"
    bridge.continuous_cycle_log_lock = threading.Lock()
    bridge.batch_infer = lambda *a: {"results": [low_pose() if run["cycle"] == 2 else good]}
    bridge.select_batch_result = lambda *a: {"result_id": "result"}
    bridge.motion.prepare = lambda *a, **kw: (ops.append("prepare") or {"session_id": "session"})

    def suction(*args):
        if run["cycle"] == 1:
            return {"state": "missed"}
        bridge.continuous_stop.set()
        return {"state": "completed"}

    bridge.motion.auto_suction = suction
    bridge.motion.close_completed = lambda *a: {"state": "closed"}
    original_capture = bridge.capture

    def capture(object_id):
        if run["cycle"] > 3:
            bridge.continuous_stop.set()
        return original_capture(object_id)

    bridge.capture = capture
    PoseBridge.run_continuous(bridge, run)
    assert ops.count("trigger") == 1 and ops.count("prepare") == 2
    assert run["cycle"] == 3 and run["miss_count"] == run["success_count"] == 1
    assert run["consecutive_agitations"] == 0
    records = [json.loads(line) for line in bridge.continuous_cycle_log.read_text().splitlines()]
    assert [record["status"] for record in records] == ["miss", "no_candidate", "success"]
    success = records[-1]
    assert success["run_id"] == run["run_id"] and success["cycle"] == 3
    assert success["elapsed_ms"] >= sum(success["timings_ms"].values()) - 1
    assert {"capture_ms", "segment_ms", "batch_infer_ms", "candidate_filter_ms",
            "select_target_ms", "prepare_ms", "auto_suction_ms", "close_session_ms"} <= set(
                success["timings_ms"])


def test_waits_actual_returned_pulse_plus_settle_before_recapture(monkeypatch):
    from pose6d_bridge.node import PoseBridge
    import pose6d_bridge.node as module

    bridge, run, _events, ops = make_runner()
    now = [0.]
    monkeypatch.setattr(module.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(module.time, "sleep", lambda seconds: now.__setitem__(0, now[0] + seconds))
    bridge.continuous_stop.wait = lambda seconds: (now.__setitem__(0, now[0] + seconds) or False)
    bridge.continuous_config["agitation"]["settle_sec"] = .5
    bridge.feeder_port.trigger = lambda _: {"pulse_ms": 200}
    assert PoseBridge.agitate_continuous(bridge, run)
    assert now[0] == pytest.approx(.7)
    assert run["agitation_pulse_ms"] == 200 and ops[-1] == "release"


@pytest.mark.parametrize("values", [{"enabled": "true"}, {"settle_sec": -1},
                                    {"maximum_consecutive": 0}, {"service_timeout_sec": 0}])
def test_invalid_agitation_configuration_rejected(values):
    from pose6d_bridge.node import validate_continuous_config

    with pytest.raises(ValueError, match="agitation"):
        validate_continuous_config({"agitation": values})
