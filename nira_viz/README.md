# Nira mesh display

Launch the standalone mesh view with `ros2 launch nira_viz display_mesh.launch.py`.
It defaults to `base_link`, the joint slider GUI, and the original `/tf` stream.

## Offline map motion

`ros2 launch nira_viz test_launch.py` enables `synchronize_map_tf` when
`publish_test_map_tf` is enabled. With external localization the launch
leaves that synchronization disabled.

To attach RViz directly to an existing offline odometry and joint source,
run the following after sourcing the workspace. Use only one robot state
publisher for the model.

```bash
ros2 launch nira_viz display_mesh.launch.py \
    fixed_frame:=map joint_state_publisher_gui:=false \
    joint_states_topic:=visualization_joint_states synchronize_map_tf:=true
```

The synchronizer expects a static map-to-odom transform, dynamic
`odom` → `base_link` samples, and the 20 moving links published by
`robot_state_publisher`. It groups joint transforms with the same timestamp
and interpolates odometry to the newest complete pose it can resolve.
The display holds the last coherent pose while waiting for missing data.
After 0.5 seconds the synchronizer drops stale batches and logs a throttled
warning. New complete batches resume the display automatically.

Only RViz subscribes to `/rviz_tf` in this mode. Navigation still uses
`/tf`, and static frames stay on `/tf_static`. To inspect a stalled display,
check `ros2 topic hz /tf` and `ros2 topic hz /rviz_tf`, then review the
`map_robot_tf` warnings for missing links or odometry.
