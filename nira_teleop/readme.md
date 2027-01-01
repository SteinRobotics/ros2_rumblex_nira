# Simulated controller

Build `nira_teleop` and source the workspace, then launch the PS3-style GUI:

```bash
ros2 launch nira_teleop teleop_simulated_launch.py
```

It also starts by default with `ros2 launch nira_bringup test_launch.py`.
For headless test bringup, add `enable_simulated_teleop:=false`.
The GUI requires a desktop display and uses the existing Pygame dependency;
no physical joystick is needed.

The GUI reads the installed `nira_brain/config/sequences` YAML catalog at
startup. On both controllers, tap **Cross (A)** for Follow Face or **Circle (B)**
for Level Torso. A second tap switches the same feature off. Both can run
together during stand-up, standing hold and walking. Each sequence-mapped controller button shows its exact sequence name underneath.
The **Additional sequences** panel provides a named button for every sequence
without an available controller mapping. Click and release a button to run it;
scroll within the panel when the list exceeds the visible area. Releasing outside
the button or losing focus cancels the click. New sequence buttons have no
long-press action or keyboard shortcut.

For equivalent terminal requests, see [COMMANDS.md](../COMMANDS.md#trigger-named-sequences).

These buttons publish the exact sequence name as `std_msgs/msg/String` on
`sequence_request` (queue depth 10). The brain executes the named sequence with
normal joystick priority (`standup` uses high priority); unknown names are logged
and ignored. Start remains reserved for gait cycling. Sequences assigned to Start,
unsupported triggers, or shadowed mappings receive separate buttons as well.

The simulated controller additionally requires `ament_index_python`, PyYAML
(`python3-yaml`), and the installed `nira_brain` catalog. Build/install changed
catalog files as needed and restart both the GUI and brain to pick up changes.
Catalog errors appear in the panel and node log; joystick controls remain usable.

Click and hold buttons, or drag either stick. Sticks return to center when
released. Keyboard and mouse inputs can be combined; dragging overrides the
keyboard for that stick until release. Keyboard directions use full deflection,
and opposite directions cancel.

| Control | Keyboard |
| --- | --- |
| Left stick | WASD |
| Right stick | IJKL |
| D-pad | Arrow keys |
| Cross (A), circle (B), square (X), triangle (Y) | Z, C, V, B |
| L1, R1, L2, R2 | Q, E, 1, 3 |
| Select, Start, Home | Backspace, Enter, Space |

The GUI publishes `nira_interfaces/msg/JoystickRequest` on `joystick_request`
with the same queue depth (10), 0.004 stick deadzone, and two-second long-press
threshold as the hardware node. A short press is emitted on release; holding a
button for two seconds activates its long-press field without a short press.
A/B taps publish on release so rapid taps remain distinct. Other changed states
are sampled at approximately 100 ms intervals, including cleared
button pulses and centered sticks. Focus loss and closing the window clear all
controls immediately without creating button actions.

Upward and rightward stick values are positive. While a stick is deflected,
both nodes repeat stick samples every 100 ms. Heartbeats omit button and D-pad
actions. The brain expires a silent controller after 500 ms.
The existing `teleop_launch.py` continues to launch the physical joystick node.

Run the focused input tests with:

```bash
python3 -m pytest nira_teleop/test
```

## Physical controller

The first connected device is selected at startup. The exact SDL device name
selects a layout in [controllers.yaml](config/nira/controllers.yaml).
Each stick lists the horizontal and vertical axis indices. Values from the
vertical axis are inverted before applying the deadzone. The first hat supplies
the D-pad when present.

After a disconnect, reconnect the controller and restart the node. To inspect
raw Linux device values, run `jstest /dev/input/js0` from the joystick package.
