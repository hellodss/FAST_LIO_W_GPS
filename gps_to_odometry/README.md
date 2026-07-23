# gps_to_odometry

ROS 1 package that converts `sensor_msgs/NavSatFix` (`/gps/fix`) to local
East-North-Up `nav_msgs/Odometry` (`/odometry/gps`) and resolves the initial
heading before a localization front end consumes it. It has no dependency on
`robot_localization` or GeographicLib.

The first valid fix becomes the local origin by default. Set
`origin_latitude`, `origin_longitude`, and `origin_altitude` in the YAML file
when a stable origin across restarts is required. GPS position covariance is
copied into the odometry position covariance.

## Heading initialization

`heading_source` selects who determines the ENU yaw:

- `auto`: use a recent, valid IMU orientation when its yaw covariance is
  acceptable; otherwise fall back to GPS course initialization.
- `imu`: require an absolute IMU orientation. Use this with a calibrated
  nine-axis IMU whose quaternion is expressed using the ROS ENU convention.
- `course`: ignore IMU orientation. Drive the vehicle straight **forward** for
  `course_min_distance` metres. A line fit over the GPS samples determines the
  forward direction; a curved initialization trajectory is rejected.

Before heading is initialized, position odometry is still published but
`pose.covariance[35]` is `-1`, meaning yaw is unknown. Once ready, the output
contains a yaw quaternion and non-negative yaw variance. FAST-LIO uses this
orientation once to relate the ENU odometry frame to its local map frame.

`sensor_msgs/Imu` does not identify whether a sensor is six-axis or nine-axis.
Therefore `auto` judges only the quaternion and its reported covariance. If a
six-axis driver publishes a drifting yaw with an unrealistically small
covariance, explicitly select `heading_source:=course`.

`imu_yaw_offset` is a fixed correction in radians for sensor mounting and
magnetic-declination calibration. Convert NED-oriented IMU output to ROS ENU
in the sensor driver before using it here.

```bash
catkin_make
source devel/setup.zsh
roslaunch gps_to_odometry gps_to_odometry.launch gps_topic:=/gps/fix
rostopic echo /odometry/gps
```

Force straight-course initialization when no reliable absolute heading is
available:

```bash
roslaunch gps_to_odometry gps_to_odometry.launch \
  heading_source:=course imu_topic:=/imu/data
```

Important parameters:

- `zero_altitude`: force output Z to zero.
- `publish_tf`: publish `odom_frame -> child_frame` (disabled by default to
  avoid conflicting with an existing localization TF).
- `reject_no_fix`: reject messages whose status is `STATUS_NO_FIX`.
- `odom_frame`, `child_frame`: output frame IDs.
- `heading_source`: `auto`, `imu`, or `course`.
- `imu_topic`, `imu_yaw_offset`: absolute orientation input and fixed yaw
  correction.
- `course_min_distance`: required straight forward GPS baseline.

Advanced quality thresholds have safe defaults and normally do not need to be
set: `imu_max_age`, `imu_max_yaw_variance`, `course_min_linearity`, and
`course_sample_distance`.

## Automated tests

Build and run both the C++ unit tests and the ROS synthetic-message test with:

```bash
source /opt/ros/noetic/setup.zsh
catkin_make --pkg gps_to_odometry
source devel/setup.zsh
catkin_make run_tests_gps_to_odometry
catkin_test_results build/test_results
```

The GTest suite checks WGS84-to-ENU conversion, quaternion/yaw handling,
straight-course fitting, the minimum initialization baseline, and rejection of
a curved initialization path.

The rostest launches real `gps_to_odometry_node` processes and publishes
synthetic `NavSatFix` and `Imu` messages. It verifies that:

- yaw covariance stays negative before heading is known;
- an IMU orientation with excessive covariance is rejected;
- a valid 60-degree nine-axis IMU yaw and its covariance reach odometry;
- a straight 1.1 m northbound GPS course initializes a 90-degree yaw;
- ENU position, frame IDs, and the GPS covariance mapping remain correct.

Run only the ROS-level test with:

```bash
rostest gps_to_odometry navsat_transform.test
```
