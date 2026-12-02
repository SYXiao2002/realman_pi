"""ROS Trigger services; pulse duration is owned exclusively by node configuration."""

import json

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger

from .driver import Feeder, Settings


class FlexibleFeederNode(Node):
    def __init__(self):
        super().__init__("flexible_feeder")
        values = {}
        for name, kind in (
            ("serial_port", Parameter.Type.STRING),
            ("baudrate", Parameter.Type.INTEGER),
            ("pulse_ms", Parameter.Type.INTEGER),
            ("write_timeout_sec", Parameter.Type.DOUBLE),
            ("reconnect_interval_sec", Parameter.Type.DOUBLE),
        ):
            # No second set of production defaults: the launch always loads the YAML.
            self.declare_parameter(name, kind, ParameterDescriptor(read_only=True))
            values[name] = self.get_parameter(name).value
        self._feeder = Feeder(Settings(**values))
        self._last_connection = None
        self._trigger_service = self.create_service(Trigger, "~/trigger", self._trigger)
        self._status_service = self.create_service(Trigger, "~/status", self._status)
        self._poll_timer = self.create_timer(0.1, self._poll)
        self._poll()

    def _poll(self):
        self._feeder.poll()
        state = self._feeder.snapshot()
        if state["available"] != self._last_connection:
            self._last_connection = state["available"]
            if state["available"]:
                self.get_logger().info(f"Flexible feeder: {state['message']}")
            else:
                self.get_logger().warning(f"Flexible feeder: {state['message']}")

    def _trigger(self, request, response):
        response.success, state = self._feeder.trigger()
        response.message = json.dumps(state, ensure_ascii=False)
        if response.success:
            self.get_logger().info(state["message"])
        else:
            self.get_logger().warning(state["message"])
        return response

    def _status(self, request, response):
        response.success = True  # Status was read; availability is a separate field.
        response.message = json.dumps(self._feeder.snapshot(), ensure_ascii=False)
        return response

    def destroy_node(self):
        self._feeder.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = FlexibleFeederNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
