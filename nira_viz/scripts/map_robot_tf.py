#!/usr/bin/env python3
"""Give the offline RViz map view a single timestamp for the moving robot."""

from time import monotonic

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException


MOVING_LINKS = frozenset(
    f'{side}_{position}_{segment}_link'
    for side in ('left', 'right')
    for position in ('front', 'mid', 'back')
    for segment in ('coxa', 'femur', 'tibia')
) | {'head_yaw_link', 'head_pitch_link'}


class MapRobotTF:
    """Match complete joint batches with odometry at the same timestamp."""

    def __init__(self, *, clock=monotonic, timeout=0.5):
        self.odometry = Buffer()
        self.pending = {}
        self.last_sent = -1
        self.clock = clock
        self.timeout = timeout

    def expire(self):
        """Bound delays even when odometry stops or ROS time is paused."""
        cutoff = self.clock() - self.timeout
        reasons = set()
        for stamp, (received, joints) in list(self.pending.items()):
            if received <= cutoff:
                del self.pending[stamp]
                missing = MOVING_LINKS.difference(joints)
                reasons.add('missing joints: ' + ', '.join(sorted(missing)) if missing else 'missing odometry')
        return reasons

    def update(self, message):
        output = []
        for transform in message.transforms:
            child = transform.child_frame_id
            if transform.header.frame_id == 'odom' and child == 'base_link':
                self.odometry.set_transform(transform, 'offline_odometry')
            elif child in MOVING_LINKS:
                stamp = Time.from_msg(transform.header.stamp).nanoseconds
                if stamp > self.last_sent:
                    _, joints = self.pending.setdefault(stamp, (self.clock(), {}))
                    joints[child] = transform
            else:
                output.append(transform)

        # A newer pose may still be waiting for its second odometry sample.
        # Publish the newest ready pose, never mixing links across timestamps.
        for stamp in sorted(self.pending, reverse=True):
            received, joints = self.pending[stamp]
            if len(joints) != len(MOVING_LINKS) or self.clock() - received >= self.timeout:
                continue
            try:
                base = self.odometry.lookup_transform('odom', 'base_link', Time(nanoseconds=stamp))
            except TransformException:
                continue
            output.extend([base, *joints.values()])
            self.last_sent = stamp
            self.pending = {t: item for t, item in self.pending.items() if t > stamp}
            break
        return output


class MapRobotTFNode(Node):
    def __init__(self):
        super().__init__('map_robot_tf')
        self.frames = MapRobotTF()
        self.publisher = self.create_publisher(TFMessage, '/rviz_tf', 100)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 100)
        self.create_timer(0.1, self.check_delay)

    def check_delay(self):
        reasons = self.frames.expire()
        if reasons:
            self.get_logger().warning(
                'Skipped stale RViz poses due to ' + ', '.join(sorted(reasons)),
                throttle_duration_sec=5.0,
            )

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
