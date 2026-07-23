#include <algorithm>
#include <cmath>
#include <random>
#include <string>

#include <gazebo_msgs/ModelStates.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

class SimGpsNode
{
public:
  SimGpsNode() : state_received_(false), generator_(42)
  {
    ros::NodeHandle private_nh("~");
    private_nh.param("model_name", model_name_, std::string("sim_car"));
    private_nh.param("gps_frame", gps_frame_, std::string("gps_link"));
    private_nh.param("origin_latitude", origin_latitude_, 31.2304);
    private_nh.param("origin_longitude", origin_longitude_, 121.4737);
    private_nh.param("origin_altitude", origin_altitude_, 10.0);
    private_nh.param("horizontal_noise_stddev", horizontal_noise_, 0.0);
    private_nh.param("vertical_noise_stddev", vertical_noise_, 0.0);
    horizontal_noise_ = std::max(0.0, horizontal_noise_);
    vertical_noise_ = std::max(0.0, vertical_noise_);
    double publish_rate;
    private_nh.param("publish_rate", publish_rate, 10.0);
    publish_period_ = ros::Duration(1.0 / std::max(0.1, publish_rate));
    private_nh.param("gps_offset_x", gps_offset_x_, -0.15);
    private_nh.param("gps_offset_y", gps_offset_y_, 0.0);
    private_nh.param("gps_offset_z", gps_offset_z_, 0.25);

    model_states_sub_ = nh_.subscribe("/gazebo/model_states", 1, &SimGpsNode::statesCallback, this);
    fix_pub_ = nh_.advertise<sensor_msgs::NavSatFix>("/gps/fix", 10);
    truth_pub_ = nh_.advertise<nav_msgs::Odometry>("/ground_truth/odometry", 10);
    truth_path_pub_ = nh_.advertise<nav_msgs::Path>("/ground_truth/path", 1, true);
    publish_timer_ = nh_.createTimer(publish_period_, &SimGpsNode::publishCallback, this);
  }

private:
  void statesCallback(const gazebo_msgs::ModelStatesConstPtr& states)
  {
    const auto iterator = std::find(states->name.begin(), states->name.end(), model_name_);
    if (iterator == states->name.end())
    {
      ROS_WARN_THROTTLE(5.0, "sim_gps_node: model '%s' has not spawned", model_name_.c_str());
      return;
    }
    const std::size_t index = static_cast<std::size_t>(std::distance(states->name.begin(), iterator));
    latest_pose_ = states->pose[index];
    latest_twist_ = states->twist[index];
    state_received_ = true;
  }

  void publishCallback(const ros::TimerEvent&)
  {
    if (!state_received_)
    {
      return;
    }
    const ros::Time stamp = ros::Time::now();

    tf2::Quaternion rotation(latest_pose_.orientation.x, latest_pose_.orientation.y,
                             latest_pose_.orientation.z, latest_pose_.orientation.w);
    const tf2::Vector3 rotated_offset = tf2::quatRotate(
        rotation, tf2::Vector3(gps_offset_x_, gps_offset_y_, gps_offset_z_));
    const double east = latest_pose_.position.x + rotated_offset.x() + sampleNoise(horizontal_noise_);
    const double north = latest_pose_.position.y + rotated_offset.y() + sampleNoise(horizontal_noise_);
    const double up = latest_pose_.position.z + rotated_offset.z() + sampleNoise(vertical_noise_);

    constexpr double kEarthRadius = 6378137.0;
    constexpr double kRadiansToDegrees = 180.0 / 3.14159265358979323846;
    constexpr double kDegreesToRadians = 1.0 / kRadiansToDegrees;
    sensor_msgs::NavSatFix fix;
    fix.header.stamp = stamp;
    fix.header.frame_id = gps_frame_;
    fix.status.status = sensor_msgs::NavSatStatus::STATUS_FIX;
    fix.status.service = sensor_msgs::NavSatStatus::SERVICE_GPS;
    fix.latitude = origin_latitude_ + north / kEarthRadius * kRadiansToDegrees;
    fix.longitude = origin_longitude_ + east /
        (kEarthRadius * std::cos(origin_latitude_ * kDegreesToRadians)) * kRadiansToDegrees;
    fix.altitude = origin_altitude_ + up;
    fix.position_covariance[0] = horizontal_noise_ * horizontal_noise_;
    fix.position_covariance[4] = horizontal_noise_ * horizontal_noise_;
    fix.position_covariance[8] = vertical_noise_ * vertical_noise_;
    fix.position_covariance_type = sensor_msgs::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    fix_pub_.publish(fix);

    nav_msgs::Odometry truth;
    truth.header.stamp = stamp;
    truth.header.frame_id = "world";
    truth.child_frame_id = "base_footprint";
    truth.pose.pose = latest_pose_;
    truth.twist.twist = latest_twist_;
    truth_pub_.publish(truth);

    geometry_msgs::PoseStamped truth_pose;
    truth_pose.header = truth.header;
    truth_pose.pose = latest_pose_;
    truth_path_.header = truth.header;
    truth_path_.poses.push_back(truth_pose);
    truth_path_pub_.publish(truth_path_);
  }

  double sampleNoise(double standard_deviation)
  {
    return standard_deviation > 0.0 ?
        std::normal_distribution<double>(0.0, standard_deviation)(generator_) : 0.0;
  }

  ros::NodeHandle nh_;
  ros::Subscriber model_states_sub_;
  ros::Publisher fix_pub_;
  ros::Publisher truth_pub_;
  ros::Publisher truth_path_pub_;
  ros::Timer publish_timer_;
  ros::Duration publish_period_;
  geometry_msgs::Pose latest_pose_;
  geometry_msgs::Twist latest_twist_;
  nav_msgs::Path truth_path_;
  bool state_received_;
  std::string model_name_;
  std::string gps_frame_;
  double origin_latitude_;
  double origin_longitude_;
  double origin_altitude_;
  double horizontal_noise_;
  double vertical_noise_;
  double gps_offset_x_;
  double gps_offset_y_;
  double gps_offset_z_;
  std::mt19937 generator_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "sim_gps_node");
  SimGpsNode node;
  ros::spin();
  return 0;
}
