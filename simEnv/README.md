# sim_env

Gazebo 11 / ROS Noetic four-wheel skid-steer vehicle for testing FAST-LIO and
GPS odometry. The package is self-contained and does not require a Jackal or
Husky model download.

## Sensors and topics

| Topic | Type | Description |
|---|---|---|
| `/velodyne_points` | `sensor_msgs/PointCloud2` | 32-line, 20 Hz 3D LiDAR with `ring` and `time` fields |
| `/sim/lidar/points_raw` | `sensor_msgs/PointCloud` | Raw Gazebo LiDAR cloud |
| `/imu/data` | `sensor_msgs/Imu` | 200 Hz simulated IMU |
| `/gps/fix` | `sensor_msgs/NavSatFix` | 10 Hz GPS with configurable Gaussian noise |
| `/odometry/gps` | `nav_msgs/Odometry` | Local ENU position in the Gazebo `world` frame |
| `/wheel/odometry` | `nav_msgs/Odometry` | Wheel odometry |
| `/ground_truth/odometry` | `nav_msgs/Odometry` | Gazebo ground truth |
| `/ground_truth/path` | `nav_msgs/Path` | Gazebo ground-truth trajectory for RViz comparison |
| `/joint_states` | `sensor_msgs/JointState` | Four wheel joint positions for RobotModel TF |
| `/cmd_vel` | `geometry_msgs/Twist` | Vehicle command |

With `sim.launch`, TF is `world -> odom -> base_footprint -> base_link`, so RViz
can display both ground-truth and wheel odometry using `base_link`, `odom`, or
`world` as its fixed frame. `fastlio_demo.launch` disables the wheel odometry TF
and connects the robot model below FAST-LIO's `camera_init -> body` transform.

The simulated GPS is ideal by default: horizontal and vertical noise standard
deviations are both `0.0 m`. To restore the previous noisy receiver model:

```bash
roslaunch sim_env fastlio_demo.launch \
  gps_horizontal_noise_stddev:=0.30 \
  gps_vertical_noise_stddev:=0.60
```

Any non-negative standard deviation can be supplied through these two launch
arguments. The published `NavSatFix.position_covariance` is updated to match
the selected noise level.

## Build and run

```bash
cd /home/ys/fastlioGPS_ws
source /opt/ros/noetic/setup.zsh
catkin_make -DCATKIN_WHITELIST_PACKAGES="gps_to_odometry;sim_env"
source devel/setup.zsh
roslaunch sim_env sim.launch
```

Drive the vehicle from another terminal:

```bash
rosrun teleop_twist_keyboard teleop_twist_keyboard.py \
  _repeat_rate:=10.0 _key_timeout:=0.6
```

Use `j`/`l` for in-place left/right turns and `u`/`o` for forward turns. A
continuous command can also be sent with:

```bash
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist \
  "{linear: {x: 1.0}, angular: {z: 0.2}}"
```

For safety, a watchdog sends zero velocity if `/cmd_vel` is not refreshed for
1.0 second. The Gazebo drive plugin listens on the internal `/sim/cmd_vel`
topic; user controllers should publish only to `/cmd_vel`.

Inspect the main sensors:

```bash
rostopic hz /velodyne_points /imu/data /gps/fix
rostopic echo -n 1 /odometry/gps
```

To build and run FAST-LIO with the simulated Velodyne, Livox is not required.
Generate messages and build once with a single job (this avoids an Empy race
observed on this ROS Noetic installation):

```bash
catkin_make -j1 -l1 -DCMAKE_BUILD_TYPE=Release \
  -DCATKIN_WHITELIST_PACKAGES="gps_to_odometry;sim_env;fast_lio"
source devel/setup.zsh
```

Then run:

```bash
roslaunch sim_env fastlio_demo.launch
```

The active estimation pipeline is intentionally limited to:

```text
/gps/fix -> gps_to_odometry -> /odometry/gps
                                      |
/velodyne_points + /imu/data --------> FAST-LIO -> /Odometry, /path, /Laser_map
```

`gps_to_odometry` first provides ENU position and an initialized heading, then
GPS position is fused directly in the FAST-LIO front end. No pose-graph
optimizer and no wheel odometry constraint are launched. The simulation RViz
configuration shows the GPS-aided FAST-LIO result in orange, GPS observations
in yellow, and Gazebo ground truth in blue.

The point cloud adapter supplies the Velodyne-compatible fields required by the
current FAST-LIO preprocessing code. Gazebo's ray sensor produces each cloud at
one simulation instant, so `preprocess/point_time_enable` is disabled and
FAST-LIO does not apply artificial per-point motion deskewing. The simulation
also collects about two seconds of stationary IMU data to reject the model's
spawn/contact transient. Wait for `IMU Initial Done` before sending motion
commands.

The command watchdog ramps velocity commands at `1.0 m/s^2` linearly and
`2.0 rad/s^2` angularly by default. This prevents the skid-steer plugin from
creating an unrealistically abrupt velocity step that an IMU cannot sample
reliably. Override `max_linear_acceleration` and `max_angular_acceleration` in
either launch file when a different vehicle response is needed, for example:

```bash
roslaunch sim_env fastlio_demo.launch \
  max_linear_acceleration:=0.8 max_angular_acceleration:=1.5
```

FAST-LIO uses a bounded three-frame LiDAR buffer in this simulation. If the
computer temporarily cannot sustain 20 Hz, stale scans are discarded instead
of allowing the odometry timestamp to fall seconds behind Gazebo. The 32-line
sensor uses 360 horizontal samples per frame, while the cloud published for
RViz uses the configured 0.18 m voxel result. These settings keep estimation at
20 Hz without changing `point_filter_num: 1` or enabling simulated deskew.

The simulation uses `mapping/laser_point_cov: 0.005`, `acc_cov: 0.05`, and
`gyr_cov: 0.01`. Gazebo's regular wall and ground returns are strongly
correlated, so the upstream `0.001` LiDAR covariance can overpower velocity
propagation and pull a forward-moving estimate backward. Making LiDAR much
weaker also causes overshoot at stops; the configured middle value was tested
over an 11 m drive into the sparse southern part of the world. `/Odometry`
publishes the estimated body-frame linear velocity for direct comparison with
`/wheel/odometry`.

The simulation launch uses `/odometry/gps` as its only external horizontal
position observation. `gps_to_odometry` uses the simulated absolute IMU
orientation by default. On hardware without a reliable nine-axis orientation,
start with `gps_heading_source:=course` and drive straight forward for 5 m;
FAST-LIO waits until the odometry yaw covariance becomes valid. FAST-LIO no
longer estimates heading from its own GPS/LIO trajectory.

Each GPS fix is timestamped, covariance checked, innovation bounded, and
smoothed over a short motion-compensated window before it can correct x/y. GPS
does not change the FAST-LIO attitude or z estimate. A linear fit over 15 GPS
innovations is evaluated at the current timestamp, averaging fix noise without
the delay of a plain moving average. This keeps GPS as a drift reference while
LiDAR/IMU preserve short-term smoothness.
The configured GPS lever arm is the IMU-to-antenna vector
`[-0.15, 0.0, 0.08]` m in the body frame. It is included both when estimating
the ENU alignment and when applying every observation, so turns constrain the
IMU origin rather than making the antenna and IMU trajectories coincide.

Use pure LiDAR-inertial odometry with:

```bash
roslaunch sim_env fastlio_demo.launch gps_constraint:=false
```

Force GPS-course heading initialization with:

```bash
roslaunch sim_env fastlio_demo.launch gps_heading_source:=course
```

## GPS fusion regression test

The headless regression test starts the production `fastlio_demo.launch`,
waits for IMU and GPS-heading initialization, and then drives the simulated
vehicle through straight, in-place turn, and faster curved segments. It records
`/Odometry`, `/ground_truth/odometry`, `/odometry/gps`, `/gps/fix`, and
`/cmd_vel` while the vehicle moves.

```bash
source /opt/ros/noetic/setup.zsh
source devel/setup.zsh
GAZEBO_MASTER_URI=http://127.0.0.1:11355 \
  rostest sim_env gps_fusion_regression.test
```

Using a dedicated `GAZEBO_MASTER_URI` allows the test to coexist with an
unrelated Gazebo instance. Each run writes a timestamped bag under
`/tmp/fastlio_gps_regression/` and fails automatically when the driven distance
or accuracy limits in
`test/gps_fusion_regression.test` are violated.

The reported metrics are:

- **ATE RMSE / ATE maximum:** horizontal FAST-LIO-to-ground-truth error in the
  common ENU/world frame, without post-run trajectory alignment.
- **1 s translation RPE:** error in relative planar motion over one-second
  intervals.
- **1 s yaw RPE:** error in relative heading change over the same intervals.

For the default ideal GPS, the gates are 0.35 m ATE RMSE, 0.8 m maximum ATE,
0.20 m translation RPE RMSE, and 5 degrees yaw RPE RMSE over at least 8 m of
travel. These are regression limits rather than sensor specifications. Loosen
them when deliberately testing a noisy receiver model.

The LiDAR-to-IMU transform is known exactly from the URDF, so online extrinsic
estimation is disabled in the simulation configuration. Leaving it enabled in
this mostly planar scene lets the calibration absorb odometry error and causes
the map alignment to drift over longer runs.

The local FAST-LIO build treats `livox_ros_driver` as optional. When it is not
installed, Velodyne (`lidar_type: 2`) and Ouster (`lidar_type: 3`) remain
available; Livox (`lidar_type: 1`) reports a clear startup error.

## Outdoor forest bag

`Outdoor_forest_dataset.bag` contains Avia, Mid-360 and Ouster streams. The
provided launch uses the 128-line Ouster because its native PointCloud2 fields
match this FAST-LIO version without a Livox CustomMsg conversion:

```bash
roslaunch sim_env outdoor_forest_bag.launch
```

Useful playback options:

```bash
# Start 60 seconds into the bag, play at half speed, and do not start RViz.
roslaunch sim_env outdoor_forest_bag.launch start:=60 rate:=0.5 rviz:=false
```

The launch publishes only `/ouster/points` and `/ouster/imu` from the 24 GB bag.
FAST-LIO outputs `/Odometry`, `/path`, `/cloud_registered`, and `/Laser_map`.
This replay entry also starts only FAST-LIO. Use `camera_init` as the RViz fixed
frame; the supplied RViz configuration shows the registered cloud and FAST-LIO
path.

The simulation workspace uses the standalone `src/FAST-LIO` front end. SC-PGO
is not included or launched.
