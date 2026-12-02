"""Fixed-duration feeder requests from the continuous runner's worker thread."""

import json
import time

from rclpy.callback_groups import ReentrantCallbackGroup
from std_srvs.srv import Trigger


class FeederRosPort:
    def __init__(self, node, timeout_sec):
        self.timeout_sec = timeout_sec
        self.group = ReentrantCallbackGroup()
        self.status = node.create_client(Trigger, "/flexible_feeder/status", callback_group=self.group)
        self.trigger_client = node.create_client(Trigger, "/flexible_feeder/trigger", callback_group=self.group)

    def _call(self, client, cancel, *, write=False):
        deadline = time.monotonic() + self.timeout_sec
        while not client.wait_for_service(timeout_sec=min(.05, max(0., deadline - time.monotonic()))):
            if cancel.is_set():
                raise InterruptedError("已停止，未发送柔振命令")
            if time.monotonic() >= deadline:
                raise TimeoutError("柔振器服务未启动或不可用")
        if cancel.is_set():
            raise InterruptedError("已停止，未发送柔振命令")
        future = client.call_async(Trigger.Request())
        # Discovery and the reply share a budget. A submitted Trigger cannot be
        # cancelled in ROS; await its result even if the user requests stop.
        while not future.done():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                client.remove_pending_request(future)
                detail = "触发结果未知，未自动重发" if write else "状态查询超时，未发送触发"
                raise TimeoutError(f"柔振器服务响应超时；{detail}")
            if not write and cancel.wait(min(.01, remaining)):
                client.remove_pending_request(future)
                raise InterruptedError("已停止，未发送柔振命令")
            if write:
                time.sleep(min(.01, remaining))
        response = future.result()
        try:
            payload = json.loads(response.message)
            if not isinstance(payload, dict):
                raise ValueError("expected status object")
        except (TypeError, ValueError) as error:
            raise ValueError("柔振器响应无效，未自动重发") from error
        if not response.success or payload.get("available") is not True:
            raise ValueError("柔振器不可用：" + str(payload.get("message", "unknown")))
        pulse_ms = payload.get("pulse_ms")
        if type(pulse_ms) is not int or not 1 <= pulse_ms <= 0xffffffff:
            raise ValueError("柔振器返回了无效脉冲时长，未自动重发")
        return payload

    def trigger(self, cancel):
        status = self._call(self.status, cancel)
        if status.get("busy") is not False:
            raise ValueError("柔振器正在振动，未追加触发")
        # The response's duration is authoritative, even after a feeder restart.
        return self._call(self.trigger_client, cancel, write=True)
