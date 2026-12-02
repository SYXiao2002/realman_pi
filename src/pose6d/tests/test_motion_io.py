"""Control replies must run independently of the RGB-D Context and executor."""

import threading

import pytest

pytest.importorskip("rclpy")
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_srvs.srv import Trigger

from pose6d_bridge.motion_io import MotionIoRuntime


def test_control_runtime_has_own_context_and_completes_services_without_image_executor():
    rclpy.init()
    server = Node("motion_io_test_service")
    main_executor = SingleThreadedExecutor()
    main_executor.add_node(server)
    server.create_service(Trigger, "/motion_io_test/status", lambda req, res: Trigger.Response(success=True))
    runtime = MotionIoRuntime()
    try:
        assert runtime.context is not server.context
        assert runtime.node.context is runtime.context
        client = runtime.node.create_client(Trigger, "/motion_io_test/status")
        assert client.wait_for_service(timeout_sec=3)
        future = client.call_async(Trigger.Request())
        main_executor.spin_once(timeout_sec=1)  # Only the server receives the request here.
        received = threading.Event()
        future.add_done_callback(lambda _: received.set())
        assert received.wait(3)  # Reply is dispatched by the control runtime.
        assert future.result().success
    finally:
        runtime.close()
        main_executor.shutdown()
        server.destroy_node()
        rclpy.shutdown()
    assert not runtime.thread.is_alive() and not runtime.context.ok()
