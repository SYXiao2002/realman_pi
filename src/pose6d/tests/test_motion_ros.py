"""ROS action boundary tests use fake futures and never connect to robot services."""

from types import SimpleNamespace
import json
import time

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("realman_msgs")

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from realman_msgs.action import ExecuteMotion, ExecuteTrajectory
from realman_msgs.msg import MotionWaypoint
from realman_msgs.srv import AppendTrajectoryWaypoints, SetToolPower
from std_msgs.msg import String
from std_srvs.srv import Trigger

from pose6d_bridge.motion_ros import MotionExecutionError, MotionRosPort


class Future:
    def __init__(self, value=None, *, finished=True):
        self.value, self.finished, self.callbacks = value, finished, []

    def done(self):
        return self.finished

    def result(self):
        if not self.finished:
            raise RuntimeError("future is pending")
        if isinstance(self.value, Exception):
            raise self.value
        return self.value

    def add_done_callback(self, callback):
        self.callbacks.append(callback)
        if self.finished:
            callback(self)

    def finish(self, value):
        self.value, self.finished = value, True
        for callback in list(self.callbacks):
            callback(self)


class Client:
    def __init__(self, response=None):
        self.response = response
        self.requests = []
        self.waits = []

    def wait_for_service(self, timeout_sec):
        self.waits.append(timeout_sec)
        return True

    def call_async(self, request):
        self.requests.append(request)
        return Future(self.response)


class Handle:
    accepted = True

    def __init__(self, wrapped):
        self.wrapped = wrapped
        self.cancel_count = 0

    def get_result_async(self):
        return Future(self.wrapped)

    def cancel_goal_async(self):
        self.cancel_count += 1
        return Future(SimpleNamespace())


class Action:
    def __init__(self, handle=None, *, pending=False):
        self.handle = handle
        self.pending = pending
        self.goal = None
        self.future = None

    def wait_for_server(self, timeout_sec):
        return True

    def send_goal_async(self, goal):
        self.goal = goal
        if self.pending:
            self.future = Future(finished=False)
            return self.future
        return Future(self.handle)


class Node:
    def __init__(self, stop_client):
        self.stop_client = stop_client
        self.client_names = []
        self.now_ns = 10_000_000_000
        self.logs = []

    def create_client(self, _type, name, callback_group=None):
        self.client_names.append(name)
        if name.endswith("/stop"):
            return self.stop_client
        return Client()

    def create_subscription(self, *_args, **_kwargs):
        return object()

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=self.now_ns))

    def get_logger(self):
        return SimpleNamespace(info=self.logs.append, warning=self.logs.append)


def port(monkeypatch, action, timeout=.03, selectable_tool_names=()):
    stop = Client(Trigger.Response(success=True, message="stopped"))
    monkeypatch.setattr("pose6d_bridge.motion_ros.ActionClient", lambda *_args, **_kwargs: action)
    config = {"service_timeout_sec": timeout, "timeout_sec": .1, "velocity_percent": 7}
    return MotionRosPort(Node(stop), "r", config, {"cup_diameter_m": .01},
                         selectable_tool_names=selectable_tool_names), stop


@pytest.mark.parametrize("position,voltage,allowed", [(0., 0, True), (1., 0, False), (0., 24, False)])
def test_feeder_guard_requires_stationary_home_and_power_off(position, voltage, allowed):
    adapter = SimpleNamespace(
        config={"home_joint_degrees": [0.] * 6, "joint_tolerance_deg": .25},
        context=lambda: {}, _joint_vector=MotionRosPort._joint_vector,
        _settled_joints=lambda: __import__("numpy").deg2rad([position, 0, 0, 0, 0, 0]),
        tool_power_status=object(),
        _service=lambda *a, **kw: Trigger.Response(success=True, message=json.dumps({
            "available": True, "voltage_v": voltage})),
    )
    if allowed:
        MotionRosPort.assert_feeder_clear(adapter)
    else:
        with pytest.raises(ValueError, match="柔振前"):
            MotionRosPort.assert_feeder_clear(adapter)


def delayed_client(monkeypatch, response, delay):
    timer = {"now": 0.0}
    monkeypatch.setattr("pose6d_bridge.motion_ros.time.monotonic", lambda: timer["now"])
    monkeypatch.setattr("pose6d_bridge.motion_ros.time.sleep",
                        lambda seconds: timer.update(now=timer["now"] + seconds))

    class DelayedFuture(Future):
        def done(self):
            return timer["now"] >= delay

        def result(self):
            assert self.done()
            return response

    client = Client(response)
    def call(request):
        client.requests.append(request)
        return DelayedFuture()
    client.call_async = call
    return client, timer


@pytest.mark.parametrize("query", ["pose", "fk", "init_pose"])
def test_read_queries_accept_delayed_reply_with_separate_timeout_without_resubmitting(monkeypatch, query):
    import numpy as np
    adapter, _stop = port(monkeypatch, Action(), timeout=3)
    adapter.config["read_service_timeout_sec"] = 8
    adapter._settled_joints = lambda: np.zeros(6)
    response = SimpleNamespace(success=True, api2_status=0, current_joint_degrees=[0.] * 6,
        pose_position_m=[0., 0., 0.], pose_quaternion_wxyz=[1., 0., 0., 0.],
        message='{"api2_status":0,"joint_degrees":[0,0,0,0,0,0]}')
    client, timer = delayed_client(monkeypatch, response, delay=4)
    setattr(adapter, query, client)
    if query == "pose":
        adapter.context = lambda: None
        np.testing.assert_allclose(adapter.current(), np.eye(4))
    elif query == "fk":
        np.testing.assert_allclose(adapter.forward_kinematics([0] * 6), np.eye(4))
    else:
        np.testing.assert_array_equal(adapter.initial_joints(), [0] * 6)
    assert 4 <= timer["now"] < 8
    assert len(client.requests) == 1
    assert any("slow ROS service /r/" in message for message in adapter.node.logs)


@pytest.mark.parametrize("budget, delay, succeeds", [(8, 9, False), (4, 4, True)])
def test_read_timeout_names_endpoint_and_budget_and_accepts_reply_at_deadline(monkeypatch, budget, delay, succeeds):
    adapter, _stop = port(monkeypatch, Action(), timeout=3)
    adapter.config["read_service_timeout_sec"] = budget
    response = Trigger.Response(success=True, message='{"api2_status":0,"joint_degrees":[0,0,0,0,0,0]}')
    adapter.init_pose, _timer = delayed_client(monkeypatch, response, delay)
    if succeeds:
        assert list(adapter.initial_joints()) == [0] * 6
    else:
        with pytest.raises(TimeoutError, match=r"/r/get_init_pose.*after 8s.*elapsed.*read-only response unavailable"):
            adapter.initial_joints()
    assert len(adapter.init_pose.requests) == 1


def test_task_status_uses_read_only_timeout_without_retrying(monkeypatch):
    adapter, _stop = port(monkeypatch, Action(), timeout=3)
    adapter.config["read_service_timeout_sec"] = 8
    response = SimpleNamespace(success=True, leased=True, expired=False, message="valid")
    client, timer = delayed_client(monkeypatch, response, delay=4)
    adapter.task = client

    assert adapter._task_status("private-token").leased is True

    assert 4 <= timer["now"] < 8
    assert len(client.requests) == 1
    assert client.waits == [8]
    assert any("slow ROS service /r/task_control (STATUS)" in message
               for message in adapter.node.logs)


def test_task_status_timeout_reports_read_only_budget(monkeypatch):
    adapter, _stop = port(monkeypatch, Action(), timeout=3)
    adapter.config["read_service_timeout_sec"] = 8
    response = SimpleNamespace(success=True, leased=True, expired=False, message="valid")
    client, timer = delayed_client(monkeypatch, response, delay=9)
    adapter.task = client

    with pytest.raises(TimeoutError, match=r"/r/task_control \(STATUS\).*after 8s.*read-only response unavailable"):
        adapter._task_status("private-token")

    assert 8 <= timer["now"] < 9
    assert len(client.requests) == 1
    assert client.waits == [8]


@pytest.mark.parametrize("operation", ["power", "renew", "acquire"])
def test_read_budget_does_not_extend_control_deadlines_or_retry_commands(monkeypatch, operation):
    adapter, _stop = port(monkeypatch, Action(), timeout=3)
    adapter.config["read_service_timeout_sec"] = 8
    client, timer = delayed_client(monkeypatch, SimpleNamespace(success=True), delay=4)
    if operation == "power":
        adapter.tool_power = client
        call = lambda: adapter.set_tool_power(True, "private-token")
        endpoint = "/r/tool_power_control"
    else:
        adapter.task = client
        call = {"status": lambda: adapter._task_status("private-token"),
                "renew": lambda: adapter.renew("private-token", 15),
                "acquire": lambda: adapter.acquire("owner", 15)}[operation]
        endpoint = f"/r/task_control ({operation.upper()})"
    with pytest.raises(TimeoutError) as error:
        call()
    assert endpoint in str(error.value)
    assert "after 3s" in str(error.value) and "private-token" not in str(error.value)
    assert 3 <= timer["now"] < 4
    assert len(client.requests) == 1
    if operation == "acquire":
        assert adapter.unknown_lease is True


def test_motion_ros_port_selects_only_idle_configured_tool(monkeypatch):
    adapter, _stop = port(monkeypatch, Action(), selectable_tool_names={"tcpgrip", "tcpsuck"})
    adapter.coordinates = {"current_tool": "tcpgrip", "expected_tool": "tcpgrip", "tool_matched": True,
                           "matched": True, "motion_allowed": True}
    adapter.coordinates_at = time.monotonic()
    adapter._task_status = lambda: SimpleNamespace(leased=False, command_busy=False)
    adapter._service = lambda client, request: SimpleNamespace(
        success=True, api2_status=0, active_name=request.name, message="verified")

    def publish_selected(name):
        adapter.coordinates = {"current_tool": name, "expected_tool": name, "tool_matched": True,
                               "matched": True, "motion_allowed": True}
        adapter.coordinates_at = time.monotonic()

    original_service = adapter._service
    def select(client, request):
        response = original_service(client, request)
        publish_selected(request.name)
        return response
    adapter._service = select
    assert adapter.select_tool("tcpsuck") == {"current_tool": "tcpsuck", "motion_allowed": True}

    adapter._task_status = lambda: SimpleNamespace(leased=True, command_busy=False)
    with pytest.raises(ValueError, match="arm is busy"):
        adapter.select_tool("tcpgrip")


@pytest.mark.parametrize("enabled", [True, False])
def test_motion_ros_tool_power_uses_task_token_and_verified_readback(monkeypatch, enabled):
    import json

    adapter, _stop = port(monkeypatch, Action())
    state = {"available": True, "voltage_v": 24 if enabled else 0}
    adapter.tool_power = Client(SetToolPower.Response(success=True, message=json.dumps(state)))
    assert adapter.set_tool_power(enabled, "lease-token") == state
    request = adapter.tool_power.requests[0]
    assert request.enabled == enabled and request.task_token == "lease-token"
    assert "/r/tool_power_control" in adapter.node.client_names


@pytest.mark.parametrize(("enabled", "voltage"), [(True, 24), (False, 0)])
def test_motion_ros_tool_power_reconciles_timeout_when_readback_confirms_target(monkeypatch, enabled, voltage):
    import json

    adapter, _stop = port(monkeypatch, Action())
    adapter.tool_power = Client()
    adapter.tool_power_status = Client(Trigger.Response(
        success=True,
        message=json.dumps({"available": True, "voltage_v": voltage}),
    ))
    calls = []

    def service(client, request, **kwargs):
        calls.append((client, request, kwargs))
        if client is adapter.tool_power:
            raise TimeoutError("ROS service /r/tool_power_control timed out after 3s")
        return client.response

    adapter._service = service
    state = adapter.set_tool_power(enabled, "lease-token")

    assert state["voltage_v"] == voltage
    assert len(calls) == 2
    assert calls[0][0] is adapter.tool_power
    assert calls[1][0] is adapter.tool_power_status
    assert calls[1][2] == {"read_only": True}
    assert "readback confirmed" in adapter.node.logs[-1]


def test_motion_ros_tool_power_timeout_stays_unknown_when_readback_disagrees(monkeypatch):
    import json

    adapter, _stop = port(monkeypatch, Action())
    adapter.tool_power = Client()
    adapter.tool_power_status = Client(Trigger.Response(
        success=True,
        message=json.dumps({"available": True, "voltage_v": 24}),
    ))

    def service(client, request, **kwargs):
        if client is adapter.tool_power:
            raise TimeoutError("ROS service /r/tool_power_control timed out after 3s")
        return client.response

    adapter._service = service
    with pytest.raises(TimeoutError, match="did not confirm 0 V"):
        adapter.set_tool_power(False, "lease-token")


@pytest.mark.parametrize(("success", "payload"), [
    (False, '{"available":true,"voltage_v":24,"message":"lease denied"}'),
    (True, '{"available":true,"voltage_v":0}'),
    (True, '{"available":false,"voltage_v":24}'),
    (True, 'not-json'),
])
def test_motion_ros_tool_power_rejects_unverified_output(monkeypatch, success, payload):
    adapter, _stop = port(monkeypatch, Action())
    adapter.tool_power = Client(SetToolPower.Response(success=success, message=payload))
    with pytest.raises(ValueError):
        adapter.set_tool_power(True, "lease-token")


def test_motion_ros_vacuum_holding_requires_fresh_available_switch_state(monkeypatch):
    import json
    from std_msgs.msg import String

    adapter, _stop = port(monkeypatch, Action())
    event = {"type": "vacuum_state", "arm": "r", "enabled": True, "available": True,
             "holding": False, "stamp_ns": adapter.node.now_ns, "stale_after_sec": 2.0}
    adapter._vacuum_state_event(String(data=json.dumps(event)))
    assert adapter.vacuum_holding() is False

    event["holding"] = True
    adapter._vacuum_state_event(String(data=json.dumps(event)))
    assert adapter.vacuum_holding() is True

    adapter.vacuum_state_at -= 3
    assert adapter.vacuum_holding() is None

    event["available"] = False
    adapter._vacuum_state_event(String(data=json.dumps(event)))
    assert adapter.vacuum_holding() is None

    event["available"] = True
    event["stamp_ns"] -= 2_000_000_000
    adapter._vacuum_state_event(String(data=json.dumps(event)))
    assert adapter.vacuum_holding() is None


@pytest.mark.parametrize(("updates", "expected", "elapsed"), [
    ([(.2, False), (.4, True), (.6, True)], True, .6),
    ([(.2, False), (.4, False), (.8, True), (1.0, True)], True, 1.0),
    ([(.2, False), (.4, False), (.6, False)], False, 1.5),
    ([(.2, True), (.4, False), (.6, False)], False, 1.5),
    ([(.2, True)], None, 1.5),
    ([(.2, False)], None, 1.5),
    ([], None, 1.5),
    ([(.2, False), (.4, False), (.6, None)], None, 1.5),
])
def test_post_lift_vacuum_confirmation_waits_for_distinct_new_samples(
        monkeypatch, updates, expected, elapsed):
    import json
    from std_msgs.msg import String

    adapter, _stop = port(monkeypatch, Action())
    adapter.config["vacuum_confirm_timeout_sec"] = 1.5
    started_ns = adapter.node.now_ns
    timer = {"now": 10.0}
    schedule = list(updates)
    monkeypatch.setattr("pose6d_bridge.motion_ros.time.monotonic", lambda: timer["now"])
    # A cached holding result before lift is not evidence of the state after lift.
    cached = {"type": "vacuum_state", "arm": "r", "enabled": True, "available": True,
              "holding": True, "raw_input": 0, "active_level": 0, "io": 1,
              "stamp_ns": started_ns - 1, "stale_after_sec": 2.0}
    adapter._vacuum_state_event(String(data=json.dumps(cached)))

    class Cancel:
        def is_set(self): return False
        def wait(self, delay):
            timer["now"] += delay
            passed = round(timer["now"] - 10, 6)
            adapter.node.now_ns = started_ns + round(passed * 1e9)
            while schedule and schedule[0][0] <= passed:
                stamp_sec, holding = schedule.pop(0)
                event = {**cached, "stamp_ns": started_ns + round(stamp_sec * 1e9),
                         "holding": holding, "available": holding is not None,
                         "raw_input": 0 if holding else 1}
                adapter._vacuum_state_event(String(data=json.dumps(event)))

    result = adapter.wait_vacuum_holding(Cancel())
    assert result is expected
    assert timer["now"] - 10 == pytest.approx(elapsed, abs=.03)
    assert f"result={expected}" in adapter.node.logs[-1]


def test_post_lift_vacuum_confirmation_can_be_stopped(monkeypatch):
    import threading

    adapter, _stop = port(monkeypatch, Action())
    cancel = threading.Event()
    cancel.set()
    with pytest.raises(ValueError, match="session stopped"):
        adapter.wait_vacuum_holding(cancel)


def goal_result(status=GoalStatus.STATUS_SUCCEEDED, *, success=True, terminal=ExecuteMotion.Result.SUCCEEDED):
    result = ExecuteMotion.Result()
    result.success, result.terminal_state, result.api2_status, result.message = success, terminal, 0, "done"
    return SimpleNamespace(status=status, result=result)


def trajectory_result(status=GoalStatus.STATUS_SUCCEEDED, *, success=True,
                      terminal=ExecuteTrajectory.Result.SUCCEEDED, completed=2):
    result = ExecuteTrajectory.Result()
    result.success, result.terminal_state, result.api2_status = success, terminal, 0
    result.completed_waypoints, result.message = completed, "done"
    result.final_joint_degrees = [0.] * 6
    return SimpleNamespace(status=status, result=result)


@pytest.mark.parametrize("holding", [True, False, None])
@pytest.mark.parametrize("pose_source", ["topic", "service"])
def test_lift_stream_waits_for_measured_clearance_then_appends_vacuum_branch(
        monkeypatch, holding, pose_source):
    import numpy as np
    import threading

    class PendingHandle:
        accepted = True

        def __init__(self):
            self.result_future = Future(finished=False)

        def get_result_async(self):
            return self.result_future

        def cancel_goal_async(self):
            return Future(SimpleNamespace())

    handle = PendingHandle()

    class StreamingAction(Action):
        def send_goal_async(self, goal):
            self.goal = goal
            return Future(handle)

    action = StreamingAction(handle)
    adapter, _stop = port(monkeypatch, Action(), timeout=.03)
    adapter.trajectory_action = action
    via = np.array([.786, -2.05, 86.885, -6.722, 26.397, 10.13])
    adapter.config.update({"timeout_sec": .2, "joint_tolerance_deg": .25,
                           "home_place_via_joint_degrees": via.tolist(),
                           "home_place_via_blend_radius_percent": 65})
    adapter.state_timeout_sec = 1
    start_ns = adapter.node.now_ns
    home = np.array([10., 12., 106., -1., 55., 10.])
    place = np.array([95.045, 11.965, 106.228, -1.437, 54.787, 10.14])
    final_pose = np.eye(4)
    final_pose[2, 3] = .4 if holding is True else .3
    adapter._settled_joints = lambda: np.deg2rad(place if holding is True else home)
    adapter.current = lambda: final_pose.copy()
    requests = []
    timer = {"now": 100.0, "sleeps": 0, "vacuum_samples": 0}
    append_at = []
    pose_polls = []

    def append(client, request, **_kwargs):
        if client is adapter.pose:
            pose_polls.append(timer["sleeps"])
            z = .24 if timer["sleeps"] < 3 else .28
            adapter.node.now_ns = start_ns + timer["sleeps"] * 10_000_000
            return SimpleNamespace(success=True, api2_status=0, pose_position_m=[0., 0., z])
        requests.append(request)
        append_at.append(timer["sleeps"])
        handle.result_future.finish(trajectory_result(completed=5 if holding is True else 3))
        return SimpleNamespace(success=True, submitted_waypoints=len(request.waypoints), message="appended")

    adapter._service = append
    monkeypatch.setattr("pose6d_bridge.motion_ros.time.monotonic", lambda: timer["now"])

    def publish_pose(z, stamp_ns):
        adapter.node.now_ns = stamp_ns
        message = PoseStamped()
        message.header.frame_id = "r/base_link"
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        message.pose.position.z = z
        adapter._current_pose_state(message)

    def publish_vacuum(value, stamp_ns):
        adapter.node.now_ns = stamp_ns
        event = {"type": "vacuum_state", "arm": "r", "enabled": True, "available": True,
                 "holding": value, "stamp_ns": stamp_ns, "stale_after_sec": .5}
        adapter._vacuum_state_event(String(data=json.dumps(event)))

    def advance(seconds):
        timer["now"] += seconds
        timer["sleeps"] += 1
        # Two sensor samples arrive during lift motion, before measured clearance.
        z = .28 if timer["sleeps"] >= 3 else .24
        adapter.node.now_ns = start_ns + timer["sleeps"] * 10_000_000
        if pose_source == "topic":
            publish_pose(z, adapter.node.now_ns)
        if timer["sleeps"] < 3:
            assert not requests
        if timer["sleeps"] >= 3 and holding is not None:
            timer["vacuum_samples"] += 1
            publish_vacuum(holding, adapter.node.now_ns + 1)

    monkeypatch.setattr("pose6d_bridge.motion_ros.time.sleep", advance)
    monkeypatch.setattr("pose6d_bridge.motion_ros.time.time", lambda: timer["now"])

    lift_target = np.eye(4)
    lift_target[2, 3] = .3
    selected, actual = adapter.execute_lift_home_place_stream(
        lift_target, .2, home, place, "lease-token", threading.Event(),
        lambda _feedback: None, lift_velocity_percent=30, lift_blend_radius_percent=100,
        home_velocity_percent=40, place_velocity_percent=25, home_blend_radius_percent=80,
        minimum_lift_height_m=.08, vacuum_confirm_timeout_sec=.04,
    )

    assert selected is holding
    np.testing.assert_allclose(actual, final_pose)
    sent = action.goal
    assert sent.allow_append is True and len(sent.waypoints) == 2
    launch, lift = sent.waypoints
    assert launch.command == lift.command == ExecuteTrajectory.Goal.MOVEL
    assert launch.blend_radius_percent == lift.blend_radius_percent == 100
    assert list(launch.pose_position_m) == pytest.approx([0., 0., .22])
    assert list(lift.pose_position_m) == pytest.approx([0., 0., .3])
    assert len(requests) == 1 and requests[0].final is True
    assert pose_polls if pose_source == "service" else not pose_polls
    route = "place" if holding is True else "home" if holding is False else "home_unknown"
    assert any(f"branch={route}" in message for message in adapter.node.logs)
    appended = requests[0].waypoints
    assert appended[0].command == ExecuteTrajectory.Goal.MOVEJ
    assert list(appended[0].joint_degrees) == pytest.approx(home)
    assert appended[0].blend_radius_percent == (80 if holding is True else 0)
    if holding is True:
        assert len(appended) == 3
        assert appended[1].command == ExecuteTrajectory.Goal.MOVEJ
        assert list(appended[1].joint_degrees) == pytest.approx(via)
        assert appended[1].velocity_percent == 40
        assert appended[1].blend_radius_percent == 65
        assert appended[2].command == ExecuteTrajectory.Goal.MOVEJ
        assert list(appended[2].joint_degrees) == pytest.approx(place)
        assert appended[2].blend_radius_percent == 0
        assert timer["vacuum_samples"] >= 2
    else:
        assert len(appended) == 1
        assert timer["vacuum_samples"] >= (2 if holding is False else 0)
    assert adapter.action_uncertain() is False


def test_lift_stream_timeout_cancels_before_stop_and_retains_primary_failure(monkeypatch):
    import numpy as np
    import threading

    class PendingHandle:
        accepted = True

        def __init__(self):
            self.result_future = Future(finished=False)
            self.cancel_count = 0

        def get_result_async(self):
            return self.result_future

        def cancel_goal_async(self):
            self.cancel_count += 1
            return Future(SimpleNamespace())

    handle = PendingHandle()

    class StreamingAction(Action):
        def send_goal_async(self, goal):
            self.goal = goal
            return Future(handle)

    adapter, _stop = port(monkeypatch, Action(), timeout=.03)
    adapter.trajectory_action = StreamingAction(handle)
    adapter.config["timeout_sec"] = .2
    timer = {"now": 100.0, "sleeps": 0}
    start_ns = adapter.node.now_ns
    monkeypatch.setattr("pose6d_bridge.motion_ros.time.monotonic", lambda: timer["now"])

    def read_pose(client, request, **_kwargs):
        assert client is adapter.pose
        return SimpleNamespace(success=True, api2_status=0, pose_position_m=[0., 0., .2])

    adapter._service = read_pose
    stop_saw_cancel = []
    interrupt = adapter.interrupt

    def interrupt_after_cancel():
        stop_saw_cancel.append(cancel.is_set())
        interrupt()

    adapter.interrupt = interrupt_after_cancel

    def advance(seconds):
        timer["now"] += seconds
        timer["sleeps"] += 1
        adapter.node.now_ns = start_ns + timer["sleeps"] * 10_000_000

    monkeypatch.setattr("pose6d_bridge.motion_ros.time.sleep", advance)
    cancel = threading.Event()
    lift_target = np.eye(4)
    lift_target[2, 3] = .3

    with pytest.raises(TimeoutError, match="last measured Z delta=0.000 m"):
        adapter.execute_lift_home_place_stream(
            lift_target, .2, [0.] * 6, [1.] * 6, "lease-token", cancel,
            lambda _feedback: None, lift_velocity_percent=30, lift_blend_radius_percent=100,
            home_velocity_percent=40, place_velocity_percent=25, home_blend_radius_percent=80,
            minimum_lift_height_m=.08, vacuum_confirm_timeout_sec=.04,
        )

    assert cancel.is_set()
    assert stop_saw_cancel == [True]
    assert handle.cancel_count == 1


def test_home_place_trajectory_blends_home_and_stops_at_verified_place(monkeypatch):
    import numpy as np
    import threading

    action = Action(Handle(trajectory_result()))
    adapter, _stop = port(monkeypatch, Action())
    adapter.trajectory_action = action
    adapter.config.update({"timeout_sec": 30, "joint_tolerance_deg": .25})
    place = np.array([95.045, 11.965, 106.228, -1.437, 54.787, 10.14])
    adapter._settled_joints = lambda: np.deg2rad(place)

    adapter.execute_home_place_trajectory(
        [10., 12., 106., -1., 55., 10.], place, "lease-token", threading.Event(),
        lambda _feedback: None, home_velocity_percent=30, place_velocity_percent=20,
        home_blend_radius_percent=5)

    sent = action.goal
    assert sent.reference_type == ExecuteTrajectory.Goal.BASE and sent.reference_name == "base"
    assert sent.timeout_sec == 60. and sent.task_token == "lease-token"
    assert len(sent.waypoints) == 2
    home, target = sent.waypoints
    assert home.command == target.command == ExecuteTrajectory.Goal.MOVEJ
    assert list(home.joint_degrees) == pytest.approx([10., 12., 106., -1., 55., 10.])
    assert home.velocity_percent == 30 and home.blend_radius_percent == 5
    assert list(target.joint_degrees) == pytest.approx(place)
    assert target.velocity_percent == 20 and target.blend_radius_percent == 0
    assert adapter.action_uncertain() is False


def test_approach_contact_trajectory_blends_second_prepare_and_stops_at_contact(monkeypatch):
    import numpy as np
    import threading

    action = Action(Handle(trajectory_result(completed=2)))
    adapter, _stop = port(monkeypatch, Action())
    adapter.trajectory_action = action
    adapter.config["timeout_sec"] = 10
    approach, contact = np.eye(4), np.eye(4)
    approach[:3, 3] = [.1, .2, .3]
    contact[:3, 3] = [.1, .2, .285]
    adapter.current = lambda: contact.copy()

    actual = adapter.execute_approach_contact_trajectory(
        approach, contact, "lease-token", threading.Event(), lambda _feedback: None,
        approach_velocity_percent=90, approach_blend_radius_percent=75,
        contact_velocity_percent=20)

    np.testing.assert_allclose(actual, contact)
    goal = action.goal
    assert goal.reference_type == ExecuteTrajectory.Goal.BASE
    assert goal.task_token == "lease-token" and goal.timeout_sec == 20
    assert len(goal.waypoints) == 2
    approach_waypoint, contact_waypoint = goal.waypoints
    assert approach_waypoint.command == contact_waypoint.command == ExecuteTrajectory.Goal.MOVEL
    assert list(approach_waypoint.pose_position_m) == pytest.approx([.1, .2, .3])
    assert approach_waypoint.velocity_percent == 90
    assert approach_waypoint.blend_radius_percent == 75
    assert list(contact_waypoint.pose_position_m) == pytest.approx([.1, .2, .285])
    assert contact_waypoint.velocity_percent == 20
    assert contact_waypoint.blend_radius_percent == 0
    assert adapter.action_uncertain() is False


@pytest.mark.parametrize(("completed", "readback", "message"), [
    (1, [95.045, 11.965, 106.228, -1.437, 54.787, 10.14], "both waypoints"),
    (2, [95.5, 11.965, 106.228, -1.437, 54.787, 10.14], "joint readback"),
])
def test_home_place_trajectory_rejects_partial_or_inaccurate_place(
        monkeypatch, completed, readback, message):
    import numpy as np
    import threading

    action = Action(Handle(trajectory_result(completed=completed)))
    adapter, _stop = port(monkeypatch, Action())
    adapter.trajectory_action = action
    adapter._settled_joints = lambda: np.deg2rad(readback)
    place = [95.045, 11.965, 106.228, -1.437, 54.787, 10.14]

    with pytest.raises((MotionExecutionError, ValueError), match=message):
        adapter.execute_home_place_trajectory(
            [10., 12., 106., -1., 55., 10.], place, "lease-token", threading.Event(),
            lambda _feedback: None, home_velocity_percent=30, place_velocity_percent=20,
            home_blend_radius_percent=5)


def test_approach_contact_trajectory_blends_preparation_pose_and_stops_at_contact(monkeypatch):
    import numpy as np
    import threading

    action = Action(Handle(trajectory_result(completed=2)))
    adapter, _stop = port(monkeypatch, Action())
    adapter.trajectory_action = action
    adapter.config["timeout_sec"] = 10
    approach, contact = np.eye(4), np.eye(4)
    approach[:3, 3] = [.1, .2, .3]
    contact[:3, 3] = [.1, .2, .285]
    adapter.current = lambda: contact.copy()

    actual = adapter.execute_approach_contact_trajectory(
        approach, contact, "lease-token", threading.Event(), lambda _feedback: None,
        approach_velocity_percent=90, approach_blend_radius_percent=75,
        contact_velocity_percent=20)

    np.testing.assert_allclose(actual, contact)
    goal = action.goal
    assert goal.reference_type == ExecuteTrajectory.Goal.BASE
    assert goal.task_token == "lease-token" and goal.timeout_sec == 20
    assert len(goal.waypoints) == 2
    approach_waypoint, contact_waypoint = goal.waypoints
    assert approach_waypoint.command == contact_waypoint.command == ExecuteTrajectory.Goal.MOVEL
    assert list(approach_waypoint.pose_position_m) == pytest.approx([.1, .2, .3])
    assert approach_waypoint.velocity_percent == 90
    assert approach_waypoint.blend_radius_percent == 75
    assert list(contact_waypoint.pose_position_m) == pytest.approx([.1, .2, .285])
    assert contact_waypoint.velocity_percent == 20
    assert contact_waypoint.blend_radius_percent == 0
    assert adapter.action_uncertain() is False


def test_motion_path_checks_workspace_without_ik_service(monkeypatch):
    import numpy as np

    adapter, _stop = port(monkeypatch, Action())
    adapter.config.update({"cartesian_sample_step_m": .005, "angular_sample_step_rad": .05,
                           "workspace_m": [[-1, -1, -1], [1, 1, 1]],
                           "T_contact_tcp": np.eye(4).tolist(), "collision_margin_m": .001})
    adapter.suction.update({"body_radius_m": .005, "body_length_m": .04})
    assert "/r/solve_ik" not in adapter.node.client_names
    start, target = np.eye(4), np.eye(4)
    target[0, 3] = .01
    adapter.check_path(start, target, {}, lambda: None)
    target[0, 3] = 1.01
    with pytest.raises(ValueError, match="workspace"):
        adapter.check_path(start, target, {}, lambda: None)


@pytest.mark.parametrize(("command", "expected"), [
    ("movel", ExecuteMotion.Goal.MOVEL),
    ("movej_p", ExecuteMotion.Goal.MOVEJ_P),
])
def test_motion_ros_port_sends_selected_base_command_with_token_and_requires_terminal_success(
        monkeypatch, command, expected):
    action = Action(Handle(goal_result()))
    adapter, _stop = port(monkeypatch, action)
    adapter.config["timeout_sec"] = 30
    target = [[1, 0, 0, .1], [0, 1, 0, .2], [0, 0, 1, .3], [0, 0, 0, 1]]
    import numpy as np
    adapter.execute(np.asarray(target), "lease-token", __import__("threading").Event(), lambda _f: None,
                    command=command, velocity_percent=13)
    sent = action.goal
    assert sent.command == expected
    assert sent.reference_type == ExecuteMotion.Goal.BASE and sent.reference_name == "base"
    assert sent.velocity_percent == 13 and sent.blend_radius_percent == 0 and not sent.connect
    assert sent.timeout_sec == 30.0
    assert sent.task_token == "lease-token" and list(sent.pose_position_m) == pytest.approx([.1, .2, .3])
    assert adapter.action_uncertain() is False


def test_motion_ros_port_accepts_integer_lease_ttl(monkeypatch):
    adapter, _stop = port(monkeypatch, Action())
    adapter.task = Client(SimpleNamespace(success=True, task_token="token", leased=True,
                                          expired=False, message=""))
    assert adapter.acquire("client", 6) == "token"
    adapter.renew("token", 6)
    assert [request.ttl_sec for request in adapter.task.requests] == [6.0, 6.0]


@pytest.mark.parametrize("readback_error", [0, .3])
def test_movej_uses_six_joint_targets_and_requires_settled_joint_arrival(monkeypatch, readback_error):
    import numpy as np
    import threading

    action = Action(Handle(goal_result()))
    adapter, _stop = port(monkeypatch, action)
    joints = np.array([95.045, 11.965, 106.228, -1.437, 54.787, 10.14])
    adapter._settled_joints = lambda: np.deg2rad(joints + readback_error)
    if readback_error:
        with pytest.raises(ValueError, match="joint readback"):
            adapter.execute(joints, "lease-token", threading.Event(), lambda _f: None, command="movej")
    else:
        adapter.execute(joints, "lease-token", threading.Event(), lambda _f: None, command="movej")
    assert action.goal.command == ExecuteMotion.Goal.MOVEJ
    assert list(action.goal.joint_degrees) == pytest.approx(joints)
    assert action.goal.task_token == "lease-token"
    assert adapter.action_uncertain() is False


@pytest.mark.parametrize("joints", [[1] * 5, [float("nan")] * 6])
def test_movej_rejects_invalid_joint_targets_before_submitting(monkeypatch, joints):
    import threading

    action = Action(Handle(goal_result()))
    adapter, _stop = port(monkeypatch, action)
    with pytest.raises(ValueError, match="six finite"):
        adapter.execute(joints, "token", threading.Event(), lambda _f: None, command="movej")
    assert action.goal is None


@pytest.mark.parametrize("payload, success, valid", [
    ('{"api2_status":0,"joint_degrees":[1,2,3,4,5,6]}', True, True),
    ('{"api2_status":-2,"joint_degrees":[]}', False, False),
    ('{"api2_status":0,"joint_degrees":[1,2]}', True, False),
    ('invalid', True, False),
])
def test_initial_posture_query_validates_controller_reply(monkeypatch, payload, success, valid):
    adapter, _stop = port(monkeypatch, Action())
    adapter.init_pose = Client(Trigger.Response(success=success, message=payload))
    if valid:
        assert list(adapter.initial_joints()) == [1, 2, 3, 4, 5, 6]
    else:
        with pytest.raises(ValueError):
            adapter.initial_joints()


@pytest.mark.parametrize("success", [True, False])
def test_fixed_joint_target_fk_uses_exact_configured_degrees(monkeypatch, success):
    import numpy as np
    from realman_msgs.srv import ForwardKinematics
    from grasp_bridge.geometry import to_pose

    adapter, _stop = port(monkeypatch, Action())
    expected = np.diag([1., -1., -1., 1.])
    expected[:3, 3] = [.064173, -.274147, .040462]
    position, quaternion = to_pose(expected)
    joints = [95.045, 11.965, 106.228, -1.437, 54.787, 10.14]
    adapter.fk = Client(ForwardKinematics.Response(success=success, api2_status=0 if success else -2,
        pose_position_m=position, pose_quaternion_wxyz=quaternion, message="FK unavailable"))
    if success:
        np.testing.assert_allclose(adapter.forward_kinematics(joints), expected)
    else:
        with pytest.raises(ValueError, match="forward kinematics failed"):
            adapter.forward_kinematics(joints)
    sent = adapter.fk.requests[0]
    assert list(sent.joint_degrees) == joints
    assert sent.reference_type == sent.BASE and sent.reference_name == "base"


def test_motion_ros_port_quarantines_pending_goal_and_stops_without_retry(monkeypatch):
    action = Action(pending=True)
    adapter, stop = port(monkeypatch, action, timeout=.01)
    import numpy as np
    import threading
    target = np.eye(4)
    adapter.config["read_service_timeout_sec"] = 8
    with pytest.raises(TimeoutError, match=r"/r/execute_motion \(MOVEL\) goal acceptance.*after 0.01s.*unknown"):
        adapter.execute(target, "lease-token", threading.Event(), lambda _f: None)
    assert adapter.action_uncertain() is True
    assert len(stop.requests) == 1 and len(action.goal.pose_position_m) == 3
    rejected = Handle(goal_result())
    rejected.accepted = False
    action.future.finish(rejected)
    assert adapter.action_uncertain() is False


def test_motion_ros_port_rejects_action_without_success_status(monkeypatch):
    wrapped = goal_result(GoalStatus.STATUS_ABORTED, success=False,
                          terminal=ExecuteMotion.Result.TIMEOUT)
    wrapped.result.message = (
        "motion timed out and stopped; motion timeout: observed_active=False "
        "trajectory_active=False completion_event=None; pose proof unavailable"
    )
    action = Action(Handle(wrapped))
    adapter, _stop = port(monkeypatch, action)
    import numpy as np
    import threading
    with pytest.raises(MotionExecutionError, match="confirmed success") as error:
        adapter.execute(np.eye(4), "lease-token", threading.Event(), lambda _f: None, command="movej_p")
    assert error.value.api2_status == 0
    assert "API2 status 0" not in str(error.value)
    assert "motion timed out and stopped" in str(error.value)
    assert adapter.action_uncertain() is False


def test_motion_ros_port_surfaces_api2_status_on_movej_p_failure(monkeypatch):
    result = ExecuteMotion.Result()
    result.success, result.terminal_state, result.api2_status = False, ExecuteMotion.Result.ABORTED, -32
    result.message = "motion submission failed with API2 status -32"
    action = Action(Handle(SimpleNamespace(status=GoalStatus.STATUS_ABORTED, result=result)))
    adapter, _stop = port(monkeypatch, action)
    import numpy as np
    import threading
    with pytest.raises(MotionExecutionError) as error:
        adapter.execute(np.eye(4), "lease-token", threading.Event(), lambda _f: None, command="movej_p")
    # The numeric controller code must survive as structured data, not only text,
    # so the browser can explain why the inverse kinematics failed.
    assert error.value.api2_status == -32
    assert error.value.command == "MOVEJ_P"
    assert isinstance(error.value, ValueError)
    assert "-32" in str(error.value)
    assert adapter.action_uncertain() is False
