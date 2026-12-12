# Nira handheld controller for Android

Build a landscape Android app for a phone mounted in the GXTrust GXT 1737
Rynox. Pair the gamepad to Android over Bluetooth and connect the phone to
Nira's Raspberry Pi 5 over local Wi-Fi. Keep the head camera visible while
the operator walks, changes gait, adjusts the pose or chooses a named sequence.
Support both touch and gamepad selection so the operator can keep both hands
on the grips.

## Operator experience

Use the camera as the home screen. Fit the full frame without stretching or
cropping. Put the primary actions near the grips and keep the center clear.
An example with the sequence drawer open follows.

```text
┌──────────────────────────────────────────────────────────────┐
│ Rynox connected     Nira online     Video 120 ms      11.8 V │
│                                        ┌─────────────────────┤
│                                        │ Sequences       ✕   │
│                                        │   standup       ↑   │
│           Head camera                  │   laydown       ↓   │
│                                        │ › leg_wave      Y   │
│                                        │   clap              │
│                                        │   high_five         │
│                                        │ A Run       B Back  │
│                                        └─────────────────────┤
│ [Gait · Tripod]   [Sequences]   Drive locked   [Stop walking]│
└──────────────────────────────────────────────────────────────┘
```

- **Drive.** Show the selected gait separately from the current movement.
  Display controller, robot and video health independently. Show supply
  voltage when available. Keep Stop walking reachable over every drawer.
- **Gaits.** Tap the gait label to choose Combined, Pose, Tripod, Ripple,
  Wave or Crawl. Start cycles in that same order, matching the
  [brain coordinator](../nira_brain/include/nira_brain/requester/coordinator.hpp).
  Highlight the robot-confirmed selection. Show a pending state while waiting.
  Selecting a gait alone must never start walking.
- **Sequences.** Show every installed sequence once, with its exact name and
  any available shortcut. Include the virtual controller's additional
  sequences. Scroll to browse, highlight to select and release on Run to
  submit once. Cancel on drag-away, Back or focus loss. Show whether the
  request was sent or rejected. Report completion only with robot confirmation.
- **Menu navigation.** Use a short Select press to open the drawer, shoulder
  buttons to switch tabs, D-pad to move focus, A to confirm and B to return.
  Consume menu inputs locally through release. Opening a drawer stops walking.
  Closing it requires centered sticks and a fresh drive-enable press.

## Rynox controls

Verify the following proposed mapping on the physical phone and controller.
Use the [virtual PS3 controller](../nira_teleop/readme.md) as the behavior
reference and derive shortcuts from the installed catalog.

| Input in drive view | Action |
| --- | --- |
| Left stick | Walk forward, backward or sideways. In Pose, shift the torso. |
| Right stick | Turn and adjust body height. In Pose, aim the head in yaw and pitch. |
| A / B | Toggle Follow Face / Level Torso on a short release. |
| Start | Request the next gait once per tap. |
| D-pad, X, Y, L1, R1, L2 | Use installed bindings, such as Up for `standup` and Y for `leg_wave`. |
| R2 / RT | Hold to enable continuous stick input. Release to stop walking or hold the current pose. |
| Select | Open the local menu. Consume long presses locally too. |

R2 currently triggers [a dance](../nira_brain/config/sequences/dance_hot_dogs_for_breakfast.yaml).
Keep that sequence in the drawer and suppress its R2 shortcut on Android.
Select normally cycles the robot OLED and long Select requests shutdown.
Never forward either event from the Android menu. Leave the existing physical
and virtual PS3 profiles intact.

## Implementation milestones

1. **Validate input on Android.** Start a Kotlin and Jetpack Compose project
   under `android/nira_remote/`. Build an offline input screen that shows
   device identity, axes, button codes and disconnects. Check both sticks,
   trigger range, D-pad hat versus key events, simultaneous presses and
   reconnects. Deduplicate trigger/key events and ignore key repeat. Measure
   center drift, normalize to [-1, 1] and map up and right to positive values
   as the virtual controller does. Verify Select reaches the app and provide
   a configurable menu binding if Android intercepts it.

2. **Expose authoritative robot state.** Add a gait-selection service and a
   transient-local selected-gait topic in `nira_brain`, with definitions in
   `nira_interfaces` as needed. Return the ordered supported modes and current
   selection on connection. Route direct selection and Start through one
   coordinator implementation. Publish at startup and on every change,
   including changes from other controllers. Validate mode IDs and reject
   mobile changes while walking until stopped. Avoid emulating a selection with
   repeated Start presses. `movement_name` describes the executing movement
   and cannot identify the selected gait while idle.

3. **Build the Pi bridge.** Add an opt-in `nira_mobile_bridge` package and
   launch option in `nira_bringup`. Use a versioned, authenticated WebSocket
   connection over TLS with a paired robot identity. Allow one controlling
   session and run one teleop source at a time. Offer a read-only connection
   when the virtual controller owns teleop. Expose only the following
   operations. Keep configuration under `config/nira/`.

   | Phone operation | Robot integration |
   | --- | --- |
   | Connect or reconnect | Send fresh gait state, sequence names, shortcuts and link status. Start locked. |
   | Drive or toggle an overlay | Wrap [JoystickRequest](../nira_interfaces/msg/JoystickRequest.msg) with a session ID, sample number and expiry on a dedicated mobile topic. Reuse the brain's joystick handler after validation. |
   | Choose a gait | Call the new service and forward selected-gait updates. |
   | Run a sequence | Validate the exact name and publish once to `/sequence_request` as `std_msgs/msg/String`. |
   | Observe status | Subscribe to `/movement_name` and optional `/supply_voltage`. Mark stale values unavailable. |

   Reuse [installed_catalog()](../nira_teleop/nira_teleop/sequence_catalog.py)
   for shortcut captions and additional sequences. Exclude the A/B overlay
   captions from sequence names. Preserve shadowed and unmapped entries.
   Resolve shortcuts and drawer actions through the same named request path
   so one press cannot dispatch twice. Use per-session command IDs to reject
   duplicates. Disable sequence actions on catalog errors and show the reason.

4. **Stream the head camera.** Subscribe to
   [`/camera/image_raw/compressed`](../nira_camera/README.md) on the Pi.
   Pass JPEG frames through a separate authenticated binary stream with a
   frame ID and timestamp. Keep only the newest pending frame and decode off
   the Android UI thread. Start at 15 fps and measure delay and Pi load before
   increasing the rate. Estimate clock offset before displaying frame age.
   Mark frozen video clearly, stop camera-guided walking and require a fresh
   enable press after recovery. Keep link status and Stop walking usable
   during video loss.

5. **Integrate the camera screen and motion timeout.** Send fresh stick
   samples at 20 Hz while enabled, including unchanged held positions.
   On trigger release, controller removal, app backgrounding or focus loss,
   clear held inputs and send neutral immediately. Start with a 300 ms
   freshness timeout enforced in the brain for mobile driving so a bridge
   crash also ends walking. Keep this timeout scoped to mobile sessions
   because current PS3 publishers send changes only. Discard delayed samples
   using the measured clock offset. Invalidate the session on timeout.
   Require a new handshake before
   resuming. Verify the stop reaches the walking controller even during a
   gait transition. [Publisher silence alone does not stop Nira](../COMMANDS.md).

   Label the action **Stop walking**. Neutral sticks preserve pose targets
   and a named sequence can continue independently. Show that distinction
   while a sequence runs. Treat sequence cancellation as a separate brain
   feature requiring explicit support and tests.

## Verification and release

Follow the [resource-limited build and test guide](../nira_doc/BUILD_AND_TEST.md)
for each build and test stage. Run the stages sequentially.

- **Automated checks.** Compare Android input traces with the virtual PS3
  mappings. Test axis signs, button releases, menu isolation, duplicate
  commands, invalid names, catalog failures and all six mode transitions.
  Verify a fresh connection reflects the robot's actual gait.
- **Desktop integration.** Use the simulated robot and desktop camera
  launch or recorded JPEG frames. Compare the drawer against the installed
  catalog, including an added unmapped sequence and the displaced R2 dance.
  Verify one request per activation and zero requests from browsing. Check
  Start on the virtual controller updates the phone while it observes.
- **Failure trials.** Release RT, disconnect Bluetooth, lock the phone,
  interrupt Wi-Fi, freeze video and terminate the bridge individually.
  Record time from last valid input to stop request and to actual standstill.
  Verify the timeout fires within its configured interval plus one control
  tick, and that reconnecting or replaying old packets cannot restart motion.
- **Phone and Pi 5 trial.** With Nira supported, verify stick directions and
  stand-up/lay-down commands before floor trials. Exercise each walking gait
  and Pose in a clear area. Measure camera delay and control responsiveness
  during streaming. Target a 95th-percentile camera delay below 250 ms on
  local Wi-Fi and document measured results, phone model, Android version,
  Rynox pairing mode and final timeout settings.
- **Handoff.** Provide a debug APK, pairing and launch instructions, the
  verified button map and a short troubleshooting guide for missing video,
  stale robot state and controller reconnection.
