"""Common ROS publisher for joystick samples and motion heartbeats."""

import time

from rclpy.node import Node
from nira_interfaces.msg import JoystickRequest

from nira_teleop.controller_state import ControllerState, PayloadTracker


class ControllerNode(Node):
    def __init__(self, name):
        super().__init__(name)
        self.state = ControllerState()
        self.tracker = PayloadTracker()
        self.pub = self.create_publisher(JoystickRequest, 'joystick_request', 10)

    @staticmethod
    def now_seconds():
        return time.monotonic()

    def publish_state(self, force=False):
        payload = self.tracker.outgoing(self.state.sample(self.now_seconds()), force)
        if payload is not None:
            msg = JoystickRequest(**payload)
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(msg)
