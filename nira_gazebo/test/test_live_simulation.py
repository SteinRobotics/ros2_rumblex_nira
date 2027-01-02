"""Opt-in Gazebo integration test. Run in a bounded scope with a dedicated ROS domain."""

import math
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import pytest

pytestmark = pytest.mark.skipif(os.getenv('NIRA_LIVE_GAZEBO') != '1', reason='requires a dedicated Gazebo scope')


def make_world(path):
    # A finite return is required by the navigation controller even in an empty room.
    tree = ET.parse(Path(__file__).resolve().parents[1] / 'worlds/empty.sdf')
    tree.find('world').append(ET.fromstring("""
        <model name="test_wall"><static>true</static><pose>2 0 0.5 0 0 0</pose>
          <link name="wall">
            <collision name="collision"><geometry><box><size>0.1 4 1</size></box></geometry></collision>
            <visual name="visual"><geometry><box><size>0.1 4 1</size></box></geometry></visual>
          </link>
        </model>"""))
    tree.write(path)


@pytest.fixture
def simulation(tmp_path, monkeypatch):
    import rclpy

    assert int(os.environ.get('ROS_DOMAIN_ID', '0')) > 0, 'Use a dedicated non-default ROS domain'
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('GZ_PARTITION', f'nira_test_{os.getpid()}')
    monkeypatch.setenv('GZ_IP', '127.0.0.1')
    world = tmp_path / 'test.sdf'
    make_world(world)
    log = tmp_path / 'launch.log'
    print(f'Gazebo launch log: {log}', flush=True)
    with rclpy.init(), log.open('w') as stream:
        node = rclpy.create_node('nira_gazebo_test')
        time.sleep(1.0)  # Allow local discovery before publishing any motion commands.
        assert node.get_node_names() == [node.get_name()], 'ROS domain already in use'
        proc = subprocess.Popen([
            'ros2', 'launch', 'nira_gazebo', 'simulation_gazebo.launch.py',
            'gui:=false', 'enable_communication:=false', 'enable_navigation:=true',
            'spawn_x:=0.0', 'spawn_y:=0.0', f'world:={world}',
        ], stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            yield node, proc
        finally:
            node.destroy_node()
            stop_launch(proc)


def stop_launch(proc):
    # ros2 launch may exit while the Gazebo server is still running under its Ruby wrapper.
    if proc.poll() is None:
        try:
            subprocess.run([
                'gz', 'service', '-s', '/server_control', '--reqtype', 'gz.msgs.ServerControl',
                '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', 'stop: true',
            ], timeout=4, check=True)
            proc.wait(timeout=5)
        except (OSError, subprocess.SubprocessError):
            proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=12)
        except subprocess.TimeoutExpired:
            pass
    for sig, grace in ((signal.SIGTERM, 5), (signal.SIGKILL, 3)):
        try:
            os.killpg(proc.pid, sig)
            deadline = time.monotonic() + grace
            while time.monotonic() < deadline:
                proc.poll()
                os.killpg(proc.pid, 0)
                time.sleep(0.1)
        except ProcessLookupError:
            proc.wait(timeout=2)
            return
    pytest.fail(f'Gazebo process group {proc.pid} survived shutdown')


def test_navigation_and_watchdog(simulation):
    import rclpy
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu, JointState, LaserScan
    from std_msgs.msg import Float64MultiArray
    from rclpy.qos import qos_profile_sensor_data

    node, proc = simulation
    latest = {}
    counts = {}

    def seconds(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def record(topic, msg):
        latest[topic] = msg
        counts[topic] = counts.get(topic, 0) + 1

    topics = {'simulation/ground_truth': Odometry, 'clock': Clock, 'scan': LaserScan, 'bno055/imu': Imu, 'odom': Odometry,
              'joint_states': JointState, 'forward_position_controller/commands': Float64MultiArray,
              'movement_velocity': Twist, 'cmd_vel': Twist}
    for topic, kind in topics.items():
        node.create_subscription(kind, topic, lambda msg, key=topic: record(key, msg), qos_profile_sensor_data)
    drive = node.create_publisher(Twist, 'cmd_vel', 1)
    goals = node.create_publisher(PoseStamped, 'goal_pose', 1)

    def wait_for(label, predicate, timeout=10, send=None):
        deadline = time.monotonic() + timeout
        next_send = 0
        while time.monotonic() < deadline:
            assert proc.poll() is None, f'Launch exited during {label}'
            if send and time.monotonic() >= next_send:
                send()
                next_send = time.monotonic() + 0.1
            rclpy.spin_once(node, timeout_sec=0.05)
            if predicate():
                print(f'{label} at {seconds(latest["clock"].clock):.2f} s', flush=True)
                return
        pytest.fail(f'Timed out waiting for {label}. Samples: {counts}')

    wait_for('simulation ready', lambda: all(counts.get(key, 0) >= 3 for key in topics if key != 'cmd_vel')
             and latest['clock'].clock.sec >= 2 and node.count_subscribers('forward_position_controller/commands') >= 2
             and drive.get_subscription_count() == 2 and goals.get_subscription_count() == 1, 45)
    assert 'cmd_vel' not in latest

    for topic in ('scan', 'bno055/imu', 'odom', 'simulation/ground_truth'):
        assert abs(seconds(latest[topic].header.stamp) - seconds(latest['clock'].clock)) < 0.5, topic
    assert latest['scan'].header.frame_id == 'lidar_link'
    assert latest['bno055/imu'].header.frame_id == 'imu_link'
    assert latest['odom'].header.frame_id == 'odom'
    assert latest['odom'].child_frame_id == 'base_link'
    assert len(latest['forward_position_controller/commands'].data) == 20
    initial = dict(zip(latest['joint_states'].name, latest['joint_states'].position))
    assert len(initial) == 20 and all(math.isfinite(x) for x in initial.values())
    command = Twist()
    command.linear.x = 0.03
    last_publish = None
    before_stop = None

    def position():
        return latest['simulation/ground_truth'].pose.pose.position

    def send_drive():
        nonlocal last_publish, before_stop
        before_stop = position()
        last_publish = time.monotonic()
        drive.publish(command)

    wait_for('brain walking', lambda: latest['movement_velocity'].linear.x > 0,
             20, send_drive)
    walking = position()
    until = seconds(latest['clock'].clock) + 2.5
    wait_for('sustained gait', lambda: seconds(latest['clock'].clock) >= until,
             15, send_drive)
    distance = position().x - walking.x
    print(f'Gazebo forward travel: {distance:.3f} m', flush=True)
    assert distance > 0.015
    wait_for('watchdog stop', lambda: latest['movement_velocity'] == Twist(), 3)
    delay = time.monotonic() - last_publish
    print(f'Watchdog delay from last command: {delay:.3f} s', flush=True)
    assert 0.45 <= delay < 1.0
    until = seconds(latest['clock'].clock) + 1.5
    wait_for('gait settles', lambda: seconds(latest['clock'].clock) >= until)
    settled = position()
    travel = math.hypot(settled.x - before_stop.x, settled.y - before_stop.y)
    print(f'Travel after input loss: {travel:.3f} m', flush=True)
    assert travel < 0.06
    until += 0.5
    wait_for('stationary base', lambda: seconds(latest['clock'].clock) >= until)
    assert math.hypot(position().x - settled.x, position().y - settled.y) < 0.005
    actual = latest['joint_states']
    assert any(abs(initial[name] - value) > 0.05 for name, value in zip(actual.name, actual.position))
    goal = PoseStamped()
    goal.header.frame_id = 'odom'
    goal.pose.position.x = 0.6
    goal.pose.orientation.w = 1.0
    latest.pop('cmd_vel', None)
    goals.publish(goal)
    wait_for('navigation drives', lambda: 'cmd_vel' in latest and latest['cmd_vel'].linear.x > 0)
    wait_for('brain follows navigation', lambda: latest['movement_velocity'].linear.x > 0)
    # Move the wall into the forward sector using Gazebo's world service.
    wall_x = position().x + 0.30
    result = subprocess.run([
        'gz', 'service', '-s', '/world/hexapod_world/set_pose', '--reqtype', 'gz.msgs.Pose',
        '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req',
        f'name: "test_wall", position: {{x: {wall_x}, y: 0, z: 0.5}}, orientation: {{w: 1}}',
    ], check=True, capture_output=True, text=True, timeout=6)
    assert 'true' in result.stdout, result

    def obstacle_ahead():
        scan = latest['scan']
        return any(0 < distance < 0.2 for i, distance in enumerate(scan.ranges)
                   if abs(scan.angle_min + i * scan.angle_increment) < math.radians(15))

    wait_for('obstacle avoidance', lambda: obstacle_ahead() and latest['cmd_vel'].linear.x == 0
             and abs(latest['cmd_vel'].angular.z) > 0)
    wait_for('brain turns', lambda: abs(latest['movement_velocity'].angular.z) > 0)
    goal.pose = latest['odom'].pose.pose
    goals.publish(goal)
    wait_for('goal reached', lambda: latest['cmd_vel'] == Twist() and latest['movement_velocity'] == Twist())
