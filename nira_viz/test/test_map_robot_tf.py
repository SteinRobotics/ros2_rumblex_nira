from pathlib import Path
import math
import sys

import pytest
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from map_robot_tf import MOVING_LINKS, MapRobotTF


def frame(parent, child, ms, x=0.0, yaw=0.0):
    tf = TransformStamped()
    tf.header.frame_id = parent
    tf.child_frame_id = child
    tf.header.stamp = Time(seconds=1, nanoseconds=ms * 1_000_000).to_msg()
    tf.transform.translation.x = x
    tf.transform.rotation.z = math.sin(yaw / 2)
    tf.transform.rotation.w = math.cos(yaw / 2)
    return tf


def pose(ms, angle=0.0):
    result = []
    for child in sorted(MOVING_LINKS):
        prefix, segment, _ = child.rsplit('_', 2)
        parent = {'coxa': 'base_link', 'femur': f'{prefix}_coxa_link',
                  'tibia': f'{prefix}_femur_link', 'yaw': 'base_link', 'pitch': 'head_yaw_link'}[segment]
        result.append(frame(parent, child, ms, 0.11476587931 if segment == 'coxa' else 0.0, angle))
    return result


def test_newer_odometry_does_not_detach_coxa():
    sync = MapRobotTF()
    view = Buffer()

    def feed(*transforms):
        for tf in sync.update(TFMessage(transforms=list(transforms))):
            view.set_transform(tf, 'rviz')

    def check_pose(expected, yaw, leg_angle):
        torso = view.lookup_transform('odom', 'base_link', Time())
        hip = view.lookup_transform('odom', 'left_front_coxa_link', Time())
        assert torso.header.stamp == hip.header.stamp
        assert torso.transform.translation.x == pytest.approx(expected)
        assert hip.transform.translation.x == pytest.approx(expected + 0.11476587931 * math.cos(yaw))
        assert hip.transform.translation.y == pytest.approx(0.11476587931 * math.sin(yaw))
        assert hip.transform.rotation.z == pytest.approx(math.sin((yaw + leg_angle) / 2))

    feed(frame('odom', 'base_link', 0), *pose(0))
    check_pose(0.0, 0.0, 0.0)
    feed(frame('odom', 'base_link', 20, 0.003, 0.2))
    check_pose(0.0, 0.0, 0.0)
    feed(*pose(10, -0.3))
    check_pose(0.0015, 0.1, -0.3)
    feed(*pose(30, 0.5))
    check_pose(0.0015, 0.1, -0.3)
    feed(frame('odom', 'base_link', 40, 0.006, 0.4))
    check_pose(0.0045, 0.3, 0.5)


def test_partial_duplicate_and_mixed_timestamp_batches():
    sync = MapRobotTF()
    joints = pose(5)
    assert len(joints) == 20
    other = frame('map', 'landmark', 1)
    base = frame('odom', 'base_link', 5)
    partial = [other, base, *joints[:-1], joints[0], pose(6)[-1]]
    assert sync.update(TFMessage(transforms=partial)) == [other]
    assert sync.update(TFMessage(transforms=[joints[-1]])) == [base, *joints]
    assert not sync.update(TFMessage(transforms=joints))


def test_delayed_odometry_releases_newest_ready_pose():
    sync = MapRobotTF()
    assert not sync.update(TFMessage(transforms=[frame('odom', 'base_link', 0), *pose(5)]))
    assert not sync.update(TFMessage(transforms=pose(15)))
    result = sync.update(TFMessage(transforms=[frame('odom', 'base_link', 10)]))
    assert result[1:] == pose(5)
    result = sync.update(TFMessage(transforms=[frame('odom', 'base_link', 20)]))
    assert result[1:] == pose(15)


def test_missing_inputs_expire_and_recover():
    clock = [0.0]
    sync = MapRobotTF(clock=lambda: clock[0])
    joints = pose(10)
    assert not sync.update(TFMessage(transforms=[*joints[:-1], *pose(20)]))
    clock[0] = 0.51
    assert sync.expire() == {'missing joints: ' + joints[-1].child_frame_id, 'missing odometry'}
    assert not sync.pending
    assert not sync.update(TFMessage(transforms=[frame('odom', 'base_link', 20)]))
    result = sync.update(TFMessage(transforms=[frame('odom', 'base_link', 30), *pose(30)]))
    assert result[1:] == pose(30)
