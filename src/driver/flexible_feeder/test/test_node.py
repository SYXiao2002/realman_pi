import json
import os
from pathlib import Path
import pty
import select

import pytest
import yaml

pytest.importorskip("rclpy")
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger

from flexible_feeder.node import FlexibleFeederNode


def test_ros_empty_trigger_uses_yaml_duration_and_status_never_writes(tmp_path):
    master, slave = pty.openpty()
    source = Path(__file__).resolve().parents[4] / "config/ros/flexible_feeder.yaml"
    config = yaml.safe_load(source.read_text())
    config["flexible_feeder"]["ros__parameters"]["serial_port"] = os.ttyname(slave)
    config_file = tmp_path / "feeder.yaml"
    config_file.write_text(yaml.safe_dump(config))
    rclpy.init(args=["--ros-args", "--params-file", str(config_file)])
    feeder = client_node = executor = None
    try:
        feeder = FlexibleFeederNode()
        client_node = Node("feeder_test_client")
        executor = SingleThreadedExecutor()
        executor.add_node(feeder)
        executor.add_node(client_node)
        status = client_node.create_client(Trigger, "/flexible_feeder/status")
        trigger = client_node.create_client(Trigger, "/flexible_feeder/trigger")
        assert status.wait_for_service(timeout_sec=3)
        assert trigger.wait_for_service(timeout_sec=3)
        future = status.call_async(Trigger.Request())
        executor.spin_until_future_complete(future, timeout_sec=3)
        state = json.loads(future.result().message)
        assert state["available"] and state["pulse_ms"] == 20
        assert select.select([master], [], [], 0)[0] == []
        result = feeder.set_parameters([Parameter("pulse_ms", value=500)])[0]
        assert not result.successful and "read-only" in result.reason
        future = trigger.call_async(Trigger.Request())
        executor.spin_until_future_complete(future, timeout_sec=3)
        assert future.result().success
        assert select.select([master], [], [], 1)[0] == [master]
        assert os.read(master, 12).hex() == "a55a0600011514000000ff2e"
    finally:
        if executor is not None:
            executor.shutdown()
        if client_node is not None:
            client_node.destroy_node()
        if feeder is not None:
            feeder.destroy_node()
        rclpy.shutdown()
        os.close(master)
        os.close(slave)
