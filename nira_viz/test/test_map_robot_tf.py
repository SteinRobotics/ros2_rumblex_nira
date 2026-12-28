"""Check the RViz map transform stream with staggered odometry and joint updates."""

from pathlib import Path
import sys

import pytest
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from map_robot_tf import MapRobotTF


def frame(parent, child, ms, x):
    tf = TransformStamped()
    tf.header.frame_id = parent
    tf.child_frame_id = child
    tf.header.stamp = Time(seconds=1, nanoseconds=ms * 1_000_000).to_msg()
    tf.transform.translation.x = x
    tf.transform.rotation.w = 1.0
    return tf


def test_newer_odometry_does_not_detach_coxa():
    sync = MapRobotTF()
    view = Buffer()

    def feed(*transforms):
        for tf in sync.update(TFMessage(transforms=list(transforms))):
            view.set_transform(tf, 'rviz')

    def check_pose(expected):
        torso = view.lookup_transform('odom', 'base_link', Time())
        hip = view.lookup_transform('odom', 'left_front_coxa_link', Time())
        assert torso.header.stamp == hip.header.stamp
        assert torso.transform.translation.x == pytest.approx(expected)
        assert hip.transform.translation.x - torso.transform.translation.x == pytest.approx(0.11476587931)

    feed(frame('odom', 'base_link', 0, 0.0))
    feed(frame('base_link', 'left_front_coxa_link', 0, 0.11476587931))
    check_pose(0.0)
    feed(frame('odom', 'base_link', 20, 0.003))
    check_pose(0.0)
    feed(frame('base_link', 'left_front_coxa_link', 10, 0.11476587931))
    check_pose(0.0015)
    feed(frame('base_link', 'left_front_coxa_link', 30, 0.11476587931))
    check_pose(0.0015)
    feed(frame('odom', 'base_link', 40, 0.006))
    check_pose(0.0045)


def test_preserves_other_transforms_and_joint_batch():
    sync = MapRobotTF()
    joints = [frame('base_link', name, 5, 0.0) for name in (
        'left_front_coxa_link', 'right_mid_femur_link', 'left_back_tibia_link',
        'head_yaw_link', 'head_pitch_link')]
    other = frame('map', 'landmark', 1, 0.0)
    assert sync.update(TFMessage(transforms=[other, *joints])) == [other]
    base = frame('odom', 'base_link', 5, 0.0)
    assert sync.update(TFMessage(transforms=[base])) == [base, *joints]
