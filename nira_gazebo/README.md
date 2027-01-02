# Nira simulation

From the workspace root, source the [built workspace](../BUILD.md), set the
platform limits and define `nira_limited` from the [resource guide](../nira_doc/BUILD_AND_TEST.md).
Check for existing jobs before each run. Use an unused ROS domain separate from
any robot. The examples use domain 165.

## Offline motion and navigation

```bash
nira_limited env ROS_DOMAIN_ID=165 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  GZ_PARTITION=nira_desktop ros2 launch nira_gazebo simulation_gazebo.launch.py \
  enable_navigation:=true enable_communication:=false
```

This launches the simplified model, brain, offline movement and reactive navigation.
Use `gui:=false` for headless rendering. Communication defaults to enabled.
Navigation and the optional map server default to disabled. With navigation enabled,
`enable_map:=true` publishes the static room map. Check alignment with the simulated
world before using that map. The default empty world has no walls, so the laser
may return only infinite ranges and navigation will wait. Supply a world with
visible obstacles via `world:=/absolute/path/to/world.sdf`.

Gazebo supplies the simulation clock, laser scans on `/scan` and IMU readings on
`/bno055/imu`. Navigation estimates `/odom` from the supporting feet. Compare
displacements with `/simulation/ground_truth` in the world frame, accounting for
the spawn pose. The joint bridge waits for an active position controller and
measured feedback, then ramps toward the latest complete target in controller order.

For the furnished mesh scene, use [the composed test launch](../LAUNCH.md).
Standalone `simulation_mesh.launch.py` starts the mesh model and controllers
with the joint bridge disabled by default.

## Live regression test

Run this separately from CTest. The test starts its own headless Gazebo server
in a private partition and sends motion commands. Leave the ROS domain empty.

```bash
nira_limited env ROS_DOMAIN_ID=165 NIRA_LIVE_GAZEBO=1 LIBGL_ALWAYS_SOFTWARE=1 \
  LP_NUM_THREADS=2 OMP_NUM_THREADS=1 python -m pytest -q -s \
  src/ros2_rumblex_nira/nira_gazebo/test/test_live_simulation.py
```

The test checks sensor timing, joint feedback, forward displacement over 2.5
simulated seconds and the watchdog delay in wall time. It measures travel from
the last command through settling, moves a temporary wall into the laser scan,
checks the turn command and sets a goal at the current odometry pose to verify
stopping. The printed launch log path helps diagnose failures. After interruption,
check the scope and surviving processes, including `gz-sim-main`, before retrying.
