#ifndef GPS_TO_ODOMETRY_NAVSAT_TRANSFORM_H
#define GPS_TO_ODOMETRY_NAVSAT_TRANSFORM_H

#include <array>
#include <mutex>
#include <string>

#include "gps_to_odometry/navigation_math.h"

#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/NavSatFix.h>
#include <tf2_ros/transform_broadcaster.h>

namespace gps_to_odometry
{

class NavSatTransform
{
public:
  NavSatTransform(ros::NodeHandle nh, ros::NodeHandle private_nh);

private:
  void fixCallback(const sensor_msgs::NavSatFixConstPtr& fix);
  void imuCallback(const sensor_msgs::ImuConstPtr& imu);
  void setOrigin(double latitude, double longitude, double altitude);
  bool validFix(const sensor_msgs::NavSatFix& fix) const;
  bool updateHeading(const ros::Time& fix_stamp, const std::array<double, 3>& enu);
  bool initializeHeadingFromImu(const ros::Time& fix_stamp);
  bool initializeHeadingFromCourse(const std::array<double, 3>& enu);

  ros::Subscriber fix_subscriber_;
  ros::Subscriber imu_subscriber_;
  ros::Publisher odometry_publisher_;
  tf2_ros::TransformBroadcaster transform_broadcaster_;

  bool zero_altitude_;
  bool publish_tf_;
  bool reject_no_fix_;
  bool heading_initialized_;
  bool heading_from_imu_;
  double heading_yaw_;
  double heading_variance_;
  double latest_imu_yaw_;
  double latest_imu_yaw_variance_;
  double imu_yaw_offset_;
  double imu_max_age_;
  double imu_max_yaw_variance_;
  LocalEnuConverter enu_converter_;
  CourseHeadingEstimator course_heading_estimator_;
  ros::Time latest_imu_stamp_;
  std::mutex imu_mutex_;
  std::string odom_frame_;
  std::string child_frame_;
  std::string heading_source_;
};

}  // namespace gps_to_odometry

#endif  // GPS_TO_ODOMETRY_NAVSAT_TRANSFORM_H
