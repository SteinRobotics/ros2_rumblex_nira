"""Launch a Nira model in Gazebo with controllers and sensor bridges."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import xacro
import yaml


def _after_success(actions, stage):

    def on_exit(event, context):
        if event.returncode != 0:
            return [
                EmitEvent(
                    event=Shutdown(reason=f"{stage} failed (exit {event.returncode})")
                )
            ]
        return actions

    return on_exit


def _launch_robot(context):
    description_share = get_package_share_directory("nira_description")
    gazebo_share = get_package_share_directory("nira_gazebo")
    model = LaunchConfiguration("model", default="nira_mesh").perform(context)
    robot_description = xacro.process_file(
        os.path.join(description_share, "urdf", f"{model}.urdf.xacro"),
        mappings={"use_sim": "true"},
    ).toxml()
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
            )
        ),
        launch_arguments={
            "on_exit_shutdown": "true",
            "gz_args": [
                (
                    "-r "
                    if LaunchConfiguration("gui").perform(context) == "true"
                    else "-r -s --headless-rendering "
                ),
                LaunchConfiguration("world"),
            ]
        }.items(),
    )
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            model,
            "-x",
            LaunchConfiguration("spawn_x"),
            "-y",
            LaunchConfiguration("spawn_y"),
            "-Y",
            LaunchConfiguration("spawn_yaw"),
            "-z",
            "0.07",
        ],
        output="screen",
    )
    jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        output="screen",
    )
    config = os.path.join(gazebo_share, "config", "nira", "joint_controllers.yaml")
    with open(config) as stream:
        joints = yaml.safe_load(stream)["forward_position_controller"]["ros__parameters"]["joints"]
    joint_bridge = Node(
        package="nira_gazebo",
        executable="joint_state_bridge.py",
        parameters=[{"joint_names": joints, "use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("enable_joint_bridge")),
    )
    position = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "forward_position_controller",
            "--param-file",
            config,
        ],
        output="screen",
    )
    sensor_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        remappings=[("/lidar_scan", "/scan"), ("/imu/data", "/bno055/imu")],
        arguments=[
            "/simulation/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/lidar_scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            "/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU",
        ],
    )
    return [
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn, on_exit=_after_success([jsb], "Robot spawn")
            )
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=jsb,
                on_exit=_after_success([position], "Joint state broadcaster"),
            )
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=position,
                on_exit=_after_success([], "Position controller"),
            )
        ),
        gazebo,
        rsp,
        spawn,
        sensor_bridge,
        joint_bridge,
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gui", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument("enable_joint_bridge", default_value="false"),
            DeclareLaunchArgument("model", default_value="nira_mesh", choices=["nira", "nira_mesh"]),
            DeclareLaunchArgument("world", default_value=os.path.join(
                get_package_share_directory("nira_gazebo"), "worlds", "empty.sdf")),
            DeclareLaunchArgument("spawn_x", default_value="-2.26"),
            DeclareLaunchArgument("spawn_y", default_value="-2.13"),
            DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
            OpaqueFunction(function=_launch_robot),
        ]
    )
