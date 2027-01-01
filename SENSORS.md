# Nira sensors

Sensor composition is owned by `nira_bringup/launch/sensors_launch.py`.
The BNO055 mount and measurement frame are defined in the robot URDF and
`nira_bringup/config/nira/bno055_params.yaml`.

`nira_lidar_2d` launches the external `ydlidar_ros2_driver` with `config/nira/lidar.yaml`, publishing planar `scan` data in `lidar_link`. Install the YDLidar SDK and SteinRobotics driver fork using `scripts/update_ydlidar_driver.sh`; the Raspberry Pi setup script includes these steps. Verify the serial port and tune navigation on hardware. The optional OBSBOT Meet SE camera uses `nira_camera`; camera calibration, device selection and desktop face preview are documented in that package and `nira_perception_face`.

```bash
ros2 launch nira_bringup sensors_launch.py
ros2 launch nira_navigation navigation_launch.py
```

Navigation does not launch sensor drivers itself. Hardware bringup composes the
sensor pipeline and enables navigation only when requested. The offline map-wall
range simulator is a single-beam approximation, not a physical sensor validation.


## Reactive navigation

Send finite planar coordinates on `/goal_pose`. An unsupported frame
cancels the previous goal. Use one of these frames.

- `odom` gives a fixed target in local odometry.
- `base_link` fixes a relative target using the latest fresh odometry at receipt.
- `map` keeps a target in the map as localization updates. Publish a TF
  between `map` and `odom`. The controller pauses if this transform is
  unavailable for a goal or the optional map. Publishing a map alone
  does not establish localization.

The optional occupancy grid accepts `odom` or `map` and supports rotated
grid origins. The reactive controller checks one cell ahead of the base.

During a goal the controller requires three timestamped inputs. The default
`sensor_timeout_s` is 0.5 seconds for both measurement age and reception age.

| Topic | Required feedback |
| --- | --- |
| `/odom` | Finite planar position and valid orientation from `odom` to `base_link` |
| `/scan` | At least one valid finite range in the forward sector of `lidar_link` |
| `/bno055/imu` | Valid orientation in `imu_link` within the tilt limit |

Missing or invalid feedback pauses driving. Fresh feedback permits motion
again until the goal expires. Use the same time source on all nodes.
Without a goal the controller publishes no velocity commands.

BNO055 Breakoutboard CJMCU-055
There are two solder pads for PS0 and PS1 which have to be bridged to either + or - pads to set the operating mode - I2C, UART serial etc. For I2C both are bridged to -.
The ATX pin is SDA, and the LRX pin SCL. The only catch is the pin marked I-++++++++++++++++++++++++2C which is connected to nothing other than the BNO055 and has to be grounded for the standard I2C address to apply.
