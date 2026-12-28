#!/usr/bin/env python3
"""Give the offline RViz map view a single timestamp for the moving robot."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException


class MapRobotTF:
    """Pair each complete robot_state_publisher update with interpolated odometry."""

    def __init__(self):
        self.odometry = Buffer()
        self.pending = None

    def update(self, message):
        # The offline joint publisher sends all moving links in one message.
        # Keep only the newest pose if joints arrive faster than odometry.
        output = []
        joints = []
        for transform in message.transforms:
            if transform.header.frame_id == 'odom' and transform.child_frame_id == 'base_link':
                self.odometry.set_transform(transform, 'offline_odometry')
            elif transform.child_frame_id.endswith(('_coxa_link', '_femur_link', '_tibia_link')) or (
                    transform.child_frame_id in ('head_yaw_link', 'head_pitch_link')):
                joints.append(transform)
            else:
                output.append(transform)
        if joints:
            self.pending = joints
        if self.pending:
            stamp = Time.from_msg(self.pending[0].header.stamp)
            try:
                base = self.odometry.lookup_transform('odom', 'base_link', stamp)
            except TransformException:
                # The next odometry sample can bracket this joint timestamp.
                return output
            output.extend([base, *self.pending])
            self.pending = None
        return output


class MapRobotTFNode(Node):
    def __init__(self):
        super().__init__('map_robot_tf')
        self.frames = MapRobotTF()
        self.publisher = self.create_publisher(TFMessage, '/rviz_tf', 100)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 100)

    def on_tf(self, message):
        transforms = self.frames.update(message)
        if transforms:
            self.publisher.publish(TFMessage(transforms=transforms))


def main():
    with rclpy.init():
        node = MapRobotTFNode()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()


if __name__ == '__main__':
    main()
