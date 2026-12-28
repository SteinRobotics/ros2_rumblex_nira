"""Display a Nira mesh model in RViz."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node
import xacro


def _launch_nodes():
    share = get_package_share_directory("nira_description")
    xacro_file = os.path.join(share, "urdf", "nira_mesh.urdf.xacro")
    if not os.path.isfile(xacro_file):
        raise RuntimeError(f"Nira has no mesh model: {xacro_file}")
    description = xacro.process_file(xacro_file, mappings={"use_sim": "false"}).toxml()
    sync = LaunchConfiguration("synchronize_map_tf")
    return [
        Node(
            package="nira_viz",
            executable="map_robot_tf.py",
            condition=IfCondition(sync),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": description}],
            remappings=[("joint_states", LaunchConfiguration("joint_states_topic"))],
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            remappings=[("joint_states", LaunchConfiguration("joint_states_topic"))],
            condition=IfCondition(LaunchConfiguration("joint_state_publisher_gui")),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            remappings=[("/tf", IfElseSubstitution(sync, "/rviz_tf", "/tf"))],
            arguments=[
                "-d",
                os.path.join(get_package_share_directory("nira_viz"), "rviz", "model.rviz"),
                "-f",
                LaunchConfiguration("fixed_frame"),
            ],
            additional_env={
                "QT_QPA_PLATFORM": "xcb",
                "QT_ENABLE_HIGHDPI_SCALING": "0",
                "QT_AUTO_SCREEN_SCALE_FACTOR": "0",
                "QT_SCALE_FACTOR": "1",
                "QT_SCREEN_SCALE_FACTORS": "1",
            },
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "synchronize_map_tf",
                default_value="false",
                description="Align offline odometry with joint transforms for the map view",
            ),
            DeclareLaunchArgument(
                "joint_states_topic",
                default_value="joint_states",
                description="Joint states used to display the robot",
            ),
            DeclareLaunchArgument(
                "fixed_frame", default_value="base_link", description="RViz fixed frame"
            ),
            DeclareLaunchArgument(
                "joint_state_publisher_gui",
                default_value="true",
                description="Show sliders for manually setting joint angles",
            ),
            *_launch_nodes(),
        ]
    )
