#include "gps_to_odometry/navsat_transform.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include <geometry_msgs/TransformStamped.h>

namespace gps_to_odometry
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
}  // namespace

NavSatTransform::NavSatTransform(ros::NodeHandle nh, ros::NodeHandle private_nh)
  : zero_altitude_(false),
    publish_tf_(false),
    reject_no_fix_(true),
    heading_initialized_(false),
    heading_from_imu_(false),
    heading_yaw_(0.0),
    heading_variance_(-1.0),
    latest_imu_yaw_(0.0),
    latest_imu_yaw_variance_(-1.0),
    imu_yaw_offset_(0.0),
    imu_max_age_(0.2),
    imu_max_yaw_variance_(0.25)
{
  private_nh.param("odom_frame", odom_frame_, std::string("odom"));
  private_nh.param("child_frame", child_frame_, std::string("gps_link"));
  private_nh.param("zero_altitude", zero_altitude_, false);
  private_nh.param("publish_tf", publish_tf_, false);
  private_nh.param("reject_no_fix", reject_no_fix_, true);
  private_nh.param("heading_source", heading_source_, std::string("auto"));
  private_nh.param("imu_yaw_offset", imu_yaw_offset_, 0.0);
  private_nh.param("imu_max_age", imu_max_age_, 0.2);
  private_nh.param("imu_max_yaw_variance", imu_max_yaw_variance_, 0.25);
  double course_min_distance = 5.0;
  double course_min_linearity = 0.90;
  double course_sample_distance = 0.20;
  private_nh.param("course_min_distance", course_min_distance, 5.0);
  private_nh.param("course_min_linearity", course_min_linearity, 0.90);
  private_nh.param("course_sample_distance", course_sample_distance, 0.20);
  if (heading_source_ != "auto" && heading_source_ != "imu" &&
      heading_source_ != "course")
  {
    ROS_WARN_STREAM("gps_to_odometry: unsupported heading_source '" << heading_source_
                    << "', using 'auto'");
    heading_source_ = "auto";
  }
  imu_max_age_ = std::max(0.0, imu_max_age_);
  imu_max_yaw_variance_ = std::max(0.0, imu_max_yaw_variance_);
  course_heading_estimator_.configure(
      course_min_distance, course_min_linearity, course_sample_distance);

  double origin_latitude = std::numeric_limits<double>::quiet_NaN();
  double origin_longitude = std::numeric_limits<double>::quiet_NaN();
  double origin_altitude = 0.0;
  private_nh.getParam("origin_latitude", origin_latitude);
  private_nh.getParam("origin_longitude", origin_longitude);
  private_nh.param("origin_altitude", origin_altitude, 0.0);
  if (std::isfinite(origin_latitude) && std::isfinite(origin_longitude))
  {
    setOrigin(origin_latitude, origin_longitude, origin_altitude);
  }

  std::string input_topic;
  std::string output_topic;
  std::string imu_topic;
  private_nh.param("input_topic", input_topic, std::string("gps/fix"));
  private_nh.param("output_topic", output_topic, std::string("odometry/gps"));
  private_nh.param("imu_topic", imu_topic, std::string("imu/data"));
  fix_subscriber_ = nh.subscribe(input_topic, 10, &NavSatTransform::fixCallback, this);
  if (heading_source_ != "course")
  {
    imu_subscriber_ = nh.subscribe(imu_topic, 50, &NavSatTransform::imuCallback, this);
  }
  odometry_publisher_ = nh.advertise<nav_msgs::Odometry>(output_topic, 10);

  ROS_INFO_STREAM("gps_to_odometry: " << nh.resolveName(input_topic) << " -> "
                                       << nh.resolveName(output_topic));
  ROS_INFO_STREAM("gps_to_odometry: heading source '" << heading_source_
                  << "'" << (heading_source_ == "course"
                                ? " (drive straight forward to initialize)"
                                : ", IMU topic " + nh.resolveName(imu_topic)));
  if (!enu_converter_.originSet())
  {
    ROS_INFO("gps_to_odometry: waiting for the first valid fix to define the local ENU origin");
  }
}

void NavSatTransform::imuCallback(const sensor_msgs::ImuConstPtr& imu)
{
  const auto& orientation = imu->orientation;
  const double yaw_variance = imu->orientation_covariance[8];
  double yaw = 0.0;
  if (!quaternionToYaw(orientation.x, orientation.y,
                       orientation.z, orientation.w, yaw) ||
      imu->orientation_covariance[0] < 0.0 ||
      !std::isfinite(yaw_variance) || yaw_variance < 0.0 ||
      yaw_variance > imu_max_yaw_variance_)
  {
    ROS_WARN_THROTTLE(
        5.0,
        "gps_to_odometry: IMU orientation unavailable or yaw variance is too large; "
        "waiting for a reliable 9-axis orientation");
    return;
  }

  std::lock_guard<std::mutex> lock(imu_mutex_);
  latest_imu_yaw_ = normalizeAngle(yaw + imu_yaw_offset_);
  latest_imu_yaw_variance_ = yaw_variance;
  latest_imu_stamp_ = imu->header.stamp.isZero() ? ros::Time::now() : imu->header.stamp;
}

bool NavSatTransform::initializeHeadingFromImu(const ros::Time& fix_stamp)
{
  std::lock_guard<std::mutex> lock(imu_mutex_);
  if (latest_imu_stamp_.isZero())
  {
    return false;
  }
  const double age = std::fabs((fix_stamp - latest_imu_stamp_).toSec());
  if (age > imu_max_age_)
  {
    ROS_WARN_THROTTLE(5.0,
                      "gps_to_odometry: latest reliable IMU orientation is %.3f s "
                      "from GPS; waiting for synchronized heading",
                      age);
    return false;
  }

  heading_yaw_ = latest_imu_yaw_;
  heading_variance_ = latest_imu_yaw_variance_;
  heading_initialized_ = true;
  heading_from_imu_ = true;
  course_heading_estimator_.reset();
  ROS_INFO("gps_to_odometry: heading initialized from IMU orientation (yaw %.2f deg)",
           heading_yaw_ * 180.0 / kPi);
  return true;
}

bool NavSatTransform::initializeHeadingFromCourse(const std::array<double, 3>& enu)
{
  const CourseHeadingUpdate update =
      course_heading_estimator_.update(enu[0], enu[1]);
  if (update.state == CourseHeadingUpdate::WAITING)
  {
    ROS_INFO_THROTTLE(
        2.0,
        "gps_to_odometry: heading not initialized; drive straight forward %.1f m more",
        update.remaining_distance);
    return false;
  }
  if (update.state == CourseHeadingUpdate::REJECTED)
  {
    ROS_WARN("gps_to_odometry: traveled %.1f m but the path was not straight "
             "(linearity %.2f); restart and drive straight forward",
             update.baseline, update.linearity);
    return false;
  }

  heading_yaw_ = update.yaw;
  heading_variance_ = update.variance;
  heading_initialized_ = true;
  heading_from_imu_ = false;
  ROS_INFO("gps_to_odometry: heading initialized from %.2f m straight GPS course "
           "(yaw %.2f deg, linearity %.3f)",
           update.baseline, heading_yaw_ * 180.0 / kPi, update.linearity);
  return true;
}

bool NavSatTransform::updateHeading(
    const ros::Time& fix_stamp, const std::array<double, 3>& enu)
{
  if (heading_initialized_)
  {
    if (heading_from_imu_)
    {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      if (!latest_imu_stamp_.isZero() &&
          std::fabs((fix_stamp - latest_imu_stamp_).toSec()) <= imu_max_age_)
      {
        heading_yaw_ = latest_imu_yaw_;
        heading_variance_ = latest_imu_yaw_variance_;
      }
    }
    return true;
  }

  if (heading_source_ != "course" && initializeHeadingFromImu(fix_stamp))
  {
    return true;
  }
  if (heading_source_ == "imu")
  {
    ROS_INFO_THROTTLE(
        2.0,
        "gps_to_odometry: waiting for reliable IMU heading; GPS odometry yaw is unknown");
    return false;
  }
  return initializeHeadingFromCourse(enu);
}

bool NavSatTransform::validFix(const sensor_msgs::NavSatFix& fix) const
{
  const bool finite = std::isfinite(fix.latitude) && std::isfinite(fix.longitude) &&
                      std::isfinite(fix.altitude);
  const bool in_range = fix.latitude >= -90.0 && fix.latitude <= 90.0 &&
                        fix.longitude >= -180.0 && fix.longitude <= 180.0;
  const bool status_ok = !reject_no_fix_ ||
                         fix.status.status != sensor_msgs::NavSatStatus::STATUS_NO_FIX;
  return finite && in_range && status_ok;
}

void NavSatTransform::setOrigin(double latitude, double longitude, double altitude)
{
  enu_converter_.setOrigin(latitude, longitude, altitude);
  ROS_INFO("gps_to_odometry: ENU origin set to %.10f, %.10f, %.3f",
           latitude, longitude, altitude);
}

void NavSatTransform::fixCallback(const sensor_msgs::NavSatFixConstPtr& fix)
{
  if (!validFix(*fix))
  {
    ROS_WARN_THROTTLE(5.0, "gps_to_odometry: ignoring invalid GPS fix");
    return;
  }
  if (!enu_converter_.originSet())
  {
    setOrigin(fix->latitude, fix->longitude, fix->altitude);
  }

  const std::array<double, 3> enu =
      enu_converter_.convert(fix->latitude, fix->longitude, fix->altitude);
  nav_msgs::Odometry odometry;
  odometry.header.stamp = fix->header.stamp.isZero() ? ros::Time::now() : fix->header.stamp;
  odometry.header.frame_id = odom_frame_;
  odometry.child_frame_id = child_frame_;
  odometry.pose.pose.position.x = enu[0];
  odometry.pose.pose.position.y = enu[1];
  odometry.pose.pose.position.z = zero_altitude_ ? 0.0 : enu[2];
  const bool heading_ready = updateHeading(odometry.header.stamp, enu);
  if (heading_ready)
  {
    odometry.pose.pose.orientation.z = std::sin(0.5 * heading_yaw_);
    odometry.pose.pose.orientation.w = std::cos(0.5 * heading_yaw_);
  }
  else
  {
    odometry.pose.pose.orientation.w = 1.0;
  }

  for (std::size_t row = 0; row < 3; ++row)
  {
    for (std::size_t column = 0; column < 3; ++column)
    {
      odometry.pose.covariance[row * 6 + column] = fix->position_covariance[row * 3 + column];
    }
  }
  odometry.pose.covariance[21] = -1.0;
  odometry.pose.covariance[28] = -1.0;
  odometry.pose.covariance[35] = heading_ready ? heading_variance_ : -1.0;
  odometry_publisher_.publish(odometry);

  if (publish_tf_)
  {
    geometry_msgs::TransformStamped transform;
    transform.header = odometry.header;
    transform.child_frame_id = child_frame_;
    transform.transform.translation.x = enu[0];
    transform.transform.translation.y = enu[1];
    transform.transform.translation.z = zero_altitude_ ? 0.0 : enu[2];
    transform.transform.rotation = odometry.pose.pose.orientation;
    transform_broadcaster_.sendTransform(transform);
  }
}

}  // namespace gps_to_odometry
