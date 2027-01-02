#!/usr/bin/env python3
"""Feed the latest complete pose to Gazebo at the joint broadcaster's cadence."""

import math

import rclpy
from controller_manager_msgs.msg import ControllerManagerActivity
from lifecycle_msgs.msg import State
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


def positions(msg, names):
    if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
        return None
    values = dict(zip(msg.name, msg.position))
    if any(name not in values or not math.isfinite(values[name]) for name in names):
        return None
    return [values[name] for name in names]


class JointStateBridge(Node):
    def __init__(self):
        super().__init__('joint_state_bridge')
        self.names = self.declare_parameter('joint_names', rclpy.Parameter.Type.STRING_ARRAY).value
        if not self.names or len(set(self.names)) != len(self.names):
            raise RuntimeError('Expected unique joint names in controller order')
        # Allow two feedback frames to arrive in one controller period. The
        # model limits all joints to 6 rad/s and the controller runs at 100 Hz.
        self.step = self.declare_parameter('max_step_rad', 0.03).value
        if not math.isfinite(self.step) or self.step <= 0:
            raise ValueError('max_step_rad must be positive and finite')
        self.target = None
        self.previous = None
        self.active = False
        self.pub = self.create_publisher(Float64MultiArray, 'forward_position_controller/commands', 1)
        self.create_subscription(JointState, 'target_joint_states', self.on_target, 1)
        self.create_subscription(JointState, 'joint_states', self.on_feedback, qos_profile_sensor_data)
        self.create_subscription(
            ControllerManagerActivity, 'controller_manager/activity', self.on_activity,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_activity(self, msg):
        self.active = any(c.name == 'forward_position_controller'
                          and c.state.id == State.PRIMARY_STATE_ACTIVE for c in msg.controllers)
        if not self.active:
            self.previous = None

    def on_target(self, msg):
        target = positions(msg, self.names)
        if target is None:
            self.get_logger().warning('Ignoring invalid joint target')
            return
        self.target = target

    def on_feedback(self, msg):
        if not self.active or self.target is None or not self.pub.get_subscription_count():
            self.previous = None
            return
        measured = positions(msg, self.names)
        if measured is None:
            return
        # Ramp from the actual pose after activation, then from the last setpoint.
        start = self.previous if self.previous is not None else measured
        self.previous = [max(p - self.step, min(p + self.step, target))
                         for p, target in zip(start, self.target)]
        self.pub.publish(Float64MultiArray(data=self.previous))


def main(args=None):
    rclpy.init(args=args)
    node = JointStateBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
