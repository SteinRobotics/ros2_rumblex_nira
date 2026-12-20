# Nira Android bridge

See the companion rumblex_nira_android README for setup and the [pinned protocol](../protocol/README.md) for framing. Pair the authorized Galaxy with BlueZ. Use the phone's Bluetooth address as the ROS string parameter `phone`. The bridge registers a custom authenticated RFCOMM profile on channel 17. Only one phone may connect.

Standalone `ros2 run nira_teleop_android bridge --ros-args -p phone:=AA:BB:CC:DD:EE:FF` defaults to diagnostics without publishing commands. Live bringup requires `teleop_source:=android android_phone:=AA:BB:CC:DD:EE:FF` on nira_bringup target_launch.py. Stop any diagnostic bridge first. The default teleop source is ps3.

The Pi bridge and brain must run on the same host. The bridge adds its monotonic poll timestamp to validated input on android_input. The brain reports selection on android_state, and movement_name supplies the last requested activity. All three are std_msgs/String. Keep the ROS graph isolated from untrusted publishers. The Android brain path accepts no concurrent voice, cmd_vel, sequence_request or joystick_request inputs. It reuses the coordinator's joystick and sequence handlers internally.

Run the package tests with the sourced Nira workspace and initialized protocol submodule using the [resource guide](../nira_doc/BUILD_AND_TEST.md). Hardware disconnect timing and stopping behavior require separate supervised checks.
