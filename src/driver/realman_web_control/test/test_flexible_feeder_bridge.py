from concurrent.futures import Future
import json
import threading
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")
from std_srvs.srv import Trigger

from realman_web_control.protocol import ProtocolError
from realman_web_control.web_control_node import WebControlNode


class Client:
    def __init__(self):
        self.ready = True
        self.requests = []
        self.future = Future()
        self.removed = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.requests.append(request)
        return self.future

    def remove_pending_request(self, future):
        self.removed.append(future)


def bridge(*, read_only=False):
    client = Client()
    events = []
    node = SimpleNamespace(
        _control_lock=threading.RLock(),
        _flexible_feeder_clients={"trigger": client, "status": client},
        _flexible_feeder_requests={},
        _server=SimpleNamespace(read_only=read_only, send_event=lambda event, who: events.append((event, who))),
    )
    node._flexible_feeder_result = lambda *a: WebControlNode._flexible_feeder_result(node, *a)
    return node, client, events


def test_bridge_calls_empty_trigger_and_forwards_sent_result_to_requesting_browser():
    node, client, events = bridge()
    WebControlNode._flexible_feeder_command(node, "browser-1", {
        "type": "flexible_feeder_trigger", "request_id": "trigger-1",
    })
    assert isinstance(client.requests[0], Trigger.Request)
    assert Trigger.Request.get_fields_and_field_types() == {}
    client.future.set_result(SimpleNamespace(success=True, message=json.dumps({
        "available": True, "pulse_ms": 20, "message": "已发送触发命令（20 ms）",
    })))
    event, recipient = events[-1]
    assert recipient == "browser-1"
    assert event == {
        "type": "flexible_feeder_state", "operation": "trigger", "request_id": "trigger-1",
        "available": True, "pulse_ms": 20, "success": True, "message": "已发送触发命令（20 ms）",
    }
    assert node._flexible_feeder_requests == {}


def test_read_only_and_missing_service_cannot_trigger():
    node, client, _ = bridge(read_only=True)
    message = {"type": "flexible_feeder_trigger", "request_id": "trigger-1"}
    with pytest.raises(ProtocolError, match="read-only"):
        WebControlNode._flexible_feeder_command(node, "browser-1", message)
    assert not client.requests
    client.ready = False
    with pytest.raises(ProtocolError, match="未启动"):
        WebControlNode._flexible_feeder_command(node, "browser-1", {
            "type": "flexible_feeder_status", "request_id": "status-1",
        })


def test_timeout_removes_pending_request_and_never_resends():
    node, client, events = bridge()
    WebControlNode._flexible_feeder_command(node, "browser-1", {
        "type": "flexible_feeder_trigger", "request_id": "trigger-1",
    })
    key = ("browser-1", "trigger-1")
    node._flexible_feeder_requests[key] = (client.future, client, 0, "trigger")
    WebControlNode._expire_flexible_feeder_requests(node)
    assert client.removed == [client.future]
    assert len(client.requests) == 1
    assert "结果未知" in events[-1][0]["message"]
    client.future.set_result(SimpleNamespace(success=True, message='{"available":true}'))
    assert len(events) == 1
