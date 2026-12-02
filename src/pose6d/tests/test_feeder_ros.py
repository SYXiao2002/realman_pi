import json
import threading
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")
from std_srvs.srv import Trigger

from pose6d_bridge.feeder_ros import FeederRosPort


class Future:
    def __init__(self, value=None, finished=True):
        self.value, self.finished = value, finished

    def done(self):
        return self.finished

    def result(self):
        return self.value


class Client:
    def __init__(self, state=None, *, success=True, pending=False):
        self.future = Future(Trigger.Response(success=success, message=json.dumps(state)), not pending)
        self.requests = []
        self.removed = []

    def wait_for_service(self, timeout_sec):
        return True

    def call_async(self, request):
        self.requests.append(request)
        return self.future

    def remove_pending_request(self, future):
        self.removed.append(future)


def adapter():
    status = Client({"available": True, "busy": False, "pulse_ms": 20})
    trigger = Client({"available": True, "busy": True, "pulse_ms": 200})
    node = SimpleNamespace(create_client=lambda _, name, **kw: status if name.endswith("/status") else trigger)
    return FeederRosPort(node, .02), status, trigger


def test_trigger_uses_empty_request_and_actual_service_duration():
    port, status, trigger = adapter()
    result = port.trigger(threading.Event())
    assert result["pulse_ms"] == 200
    assert len(status.requests) == len(trigger.requests) == 1
    assert Trigger.Request.get_fields_and_field_types() == {}


@pytest.mark.parametrize("state", [
    {"available": False, "busy": False, "pulse_ms": 20},
    {"available": True, "busy": True, "pulse_ms": 20},
    {"available": True, "busy": False, "pulse_ms": 0},
])
def test_offline_busy_or_invalid_feeder_does_not_trigger(state):
    port, status, trigger = adapter()
    status.future.value.message = json.dumps(state)
    with pytest.raises(ValueError):
        port.trigger(threading.Event())
    assert not trigger.requests


def test_timed_out_write_is_not_retried_or_treated_as_cancelled():
    port, _, trigger = adapter()
    trigger.future.finished = False
    with pytest.raises(TimeoutError, match="触发结果未知"):
        port.trigger(threading.Event())
    assert len(trigger.requests) == 1 and trigger.removed == [trigger.future]


def test_stop_before_dispatch_sends_nothing():
    port, status, trigger = adapter()
    stop = threading.Event()
    stop.set()
    with pytest.raises(InterruptedError):
        port.trigger(stop)
    assert not status.requests and not trigger.requests
