"""Check composition and command routing without starting the simulator."""

import importlib.util
from pathlib import Path
from unittest.mock import patch
import xml.etree.ElementTree as ET

import pytest
from launch import LaunchContext
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

ROOT = Path(__file__).resolve().parents[2]


def load(package, filename):
    spec = importlib.util.spec_from_file_location(
        filename, ROOT / package / "launch" / filename
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_composes_test_stack_without_duplicate_display():
    module = load("nira_gazebo", "test_gazebo_launch.py")
    group = next(
        a
        for a in module.generate_launch_description().entities
        if isinstance(a, GroupAction)
    )
    includes = [
        a for a in group.get_sub_entities() if isinstance(a, IncludeLaunchDescription)
    ]
    assert len(includes) == 2
    ctx = LaunchContext()
    ctx.launch_configurations.update(
        robot="nira", start_x="-2.26", start_y="-2.13", start_yaw="0.0"
    )
    args = {
        key: perform_substitutions(ctx, normalize_to_list_of_substitutions(value))
        for key, value in includes[1].launch_arguments
    }
    assert args == {
        "use_sim_time": "true",
        "enable_display": "false",
        "movement_joint_states_topic": "target_joint_states",
        "publish_gazebo_map": "true",
        "enable_camera": "false",
        "enable_face_tracking": "false",
        "start_x": "-2.26",
        "start_y": "-2.13",
        "start_yaw": "0.0",
    }
    spawn_args = {
        key: perform_substitutions(ctx, normalize_to_list_of_substitutions(value))
        for key, value in includes[0].launch_arguments
    }
    assert spawn_args == {
        "enable_joint_bridge": "true",
        "spawn_x": args["start_x"],
        "spawn_y": args["start_y"],
        "spawn_yaw": args["start_yaw"],
    }


def test_gazebo_test_launch_spawns_map_without_rviz():
    module = load("nira_gazebo", "test_gazebo_launch.py")
    with patch.object(module, "Node", wraps=module.Node) as node:
        module.generate_launch_description()
    nodes = [call.kwargs for call in node.call_args_list]
    assert all(n["package"] != "rviz2" for n in nodes)
    spawn = next(n for n in nodes if n["executable"] == "create")
    assert spawn["arguments"][:2] == ["-topic", "gazebo_map_description"]


def test_gazebo_house_spawns_packaged_furniture_in_world_frame():
    module = load("nira_gazebo", "test_gazebo_launch.py")
    with patch.object(module, "Node", wraps=module.Node) as node:
        module.generate_launch_description()
    furniture = next(
        call.kwargs
        for call in node.call_args_list
        if call.kwargs.get("name") == "spawn_house_furniture"
    )
    args = furniture["arguments"]
    assert furniture["package"] == "ros_gz_sim" and furniture["executable"] == "create"
    assert args[0] == "-file"
    with patch(
        "launch_ros.substitutions.find_package.get_package_share_directory",
        side_effect=lambda name: str(ROOT / name),
    ):
        path = Path(args[1].perform(LaunchContext()))
    assert path == ROOT / "nira_gazebo/models/house_furniture.sdf"
    assert path.is_file()
    assert args[2:] == ["-name", "house_furniture", "-world", "hexapod_world"]


def test_offline_movement_routes_commands_to_requested_topic():
    module = load("nira_movement", "movement_offline_launch.py")
    with patch.object(module, "Node") as node:
        module.generate_launch_description()
    source, target = node.call_args.kwargs["remappings"][0]
    ctx = LaunchContext()
    ctx.launch_configurations["joint_states_topic"] = "target_joint_states"
    assert source == "joint_states"
    assert target.perform(ctx) == "target_joint_states"


@pytest.mark.parametrize("model", ["nira", "nira_mesh"])
def test_simulation_controller_and_bridges(model):
    module = load("nira_gazebo", "simulation_mesh.launch.py")
    ctx = LaunchContext()
    ctx.launch_configurations.update(model=model, gui="false")
    # Keep real launch actions, but capture node construction without processes.
    with patch.object(
        module, "get_package_share_directory", side_effect=lambda name: str(ROOT / name)
    ), patch(
        "xacro.substitution_args._eval_find", side_effect=lambda name: str(ROOT / name)
    ), patch.object(
        module, "Node", wraps=module.Node
    ) as node:
        module._launch_robot(ctx)
    nodes = {call.kwargs["executable"]: call.kwargs for call in node.call_args_list}
    names = nodes["joint_state_bridge.py"]["parameters"][0]["joint_names"]
    description = ET.fromstring(nodes["robot_state_publisher"]["parameters"][0]["robot_description"])
    assert len(names) == len(set(names))
    assert set(names) == {joint.get("name") for joint in description.findall("ros2_control/joint")}
    assert description.findtext("gazebo/plugin/odom_topic") == "/simulation/ground_truth"
    sensors = nodes["parameter_bridge"]
    assert dict(sensors["remappings"]) == {"/lidar_scan": "/scan", "/imu/data": "/bno055/imu"}
    assert "/simulation/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry" in sensors["arguments"]
    controller = next(
        call.kwargs
        for call in node.call_args_list
        if call.kwargs.get("arguments", [None])[0] == "forward_position_controller"
    )
    assert controller["arguments"][1:] == [
        "--param-file",
        str(ROOT / "nira_gazebo" / "config" / "nira" / "joint_controllers.yaml"),
    ]


def test_failed_controller_stops_launch():
    from types import SimpleNamespace
    from launch.actions import EmitEvent

    module = load("nira_gazebo", "simulation_mesh.launch.py")
    callback = module._after_success(["next"], "controller")
    assert callback(SimpleNamespace(returncode=0), None) == ["next"]
    assert isinstance(callback(SimpleNamespace(returncode=1), None)[0], EmitEvent)


def test_bridge_holds_complete_command_for_late_controller():
    from types import SimpleNamespace
    from unittest.mock import Mock
    from sensor_msgs.msg import JointState

    path = ROOT / "nira_gazebo/scripts/joint_state_bridge.py"
    spec = importlib.util.spec_from_file_location("joint_bridge", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    from lifecycle_msgs.msg import State
    bridge = SimpleNamespace(names=["a", "b"], target=None, previous=None, step=0.1,
                             active=False, pub=Mock(), get_logger=Mock())
    bridge.pub.get_subscription_count.return_value = 1
    feedback = JointState(name=["b", "a"], position=[0.1, 0.0])
    module.JointStateBridge.on_target(bridge, JointState(name=["b", "a"], position=[0.4, 0.2]))
    module.JointStateBridge.on_feedback(bridge, feedback)
    bridge.pub.publish.assert_not_called()
    active = SimpleNamespace(name="forward_position_controller",
                             state=SimpleNamespace(id=State.PRIMARY_STATE_ACTIVE))
    module.JointStateBridge.on_activity(bridge, SimpleNamespace(controllers=[active]))
    module.JointStateBridge.on_feedback(bridge, feedback)
    assert list(bridge.pub.publish.call_args.args[0].data) == pytest.approx([0.1, 0.2])
    for msg in (
        JointState(name=["a"], position=[0.1]),
        JointState(name=["a", "b"], position=[float("nan"), 0.1]),
        JointState(name=["a", "b"], position=[0.1]),
        JointState(name=["a", "b", "b"], position=[0.1, 0.1, 0.2]),
    ):
        module.JointStateBridge.on_target(bridge, msg)
        module.JointStateBridge.on_feedback(bridge, msg)
    assert bridge.pub.publish.call_count == 1
    assert bridge.target == [0.2, 0.4]
    for _ in range(4):
        module.JointStateBridge.on_feedback(bridge, feedback)
    assert list(bridge.pub.publish.call_args.args[0].data) == [0.2, 0.4]
    module.JointStateBridge.on_activity(bridge, SimpleNamespace(controllers=[]))
    assert bridge.previous is None
