"""Run Nira's offline motion stack against Gazebo and ros2_control."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def include(package, filename, *, enabled=None, **args):
    path = os.path.join(get_package_share_directory(package), 'launch', filename)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=args.items(),
        condition=IfCondition(LaunchConfiguration(enabled)) if enabled else None,
    )


def generate_launch_description():
    share = get_package_share_directory('nira_gazebo')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'worlds', 'empty.sdf')),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_navigation', default_value='false'),
        DeclareLaunchArgument('enable_communication', default_value='true'),
        DeclareLaunchArgument('enable_map', default_value='false'),
        DeclareLaunchArgument('spawn_x', default_value='-2.26'),
        DeclareLaunchArgument('spawn_y', default_value='-2.13'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        SetParameter(name='use_sim_time', value=True),
        include('nira_gazebo', 'simulation_mesh.launch.py', model='nira', enable_joint_bridge='true',
                **{name: LaunchConfiguration(name) for name in
                   ('world', 'gui', 'spawn_x', 'spawn_y', 'spawn_yaw')}),
        include('nira_movement', 'movement_offline_launch.py', joint_states_topic='target_joint_states'),
        include('nira_brain', 'brain_launch.py'),
        include('nira_communication', 'communication_launch.py', enabled='enable_communication'),
        include('nira_navigation', 'navigation_launch.py', enabled='enable_navigation',
                enable_map=LaunchConfiguration('enable_map')),
    ])
