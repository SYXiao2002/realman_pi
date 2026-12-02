"""Keep robot service/Action replies off the RGB-D participant's UDP receive queue."""

import threading

import rclpy
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node


class MotionIoRuntime:
    """An independent DDS participant and executor for low-volume control traffic.

    A second Node in the image node's Context would still share its Fast DDS
    participant/socket. A separate Context is required to isolate receive queues.
    """

    def __init__(self):
        self.context = Context()
        rclpy.init(args=[], context=self.context)
        self.node = Node("pose6d_motion_io", context=self.context)
        self.executor = MultiThreadedExecutor(num_threads=3, context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, name="pose6d-motion-io", daemon=True)
        self.thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except ExternalShutdownException:
            pass

    def close(self):
        self.executor.shutdown()
        self.thread.join(timeout=2)
        self.node.destroy_node()
        if self.context.ok():
            self.context.shutdown()
