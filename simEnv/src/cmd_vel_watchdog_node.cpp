#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include <geometry_msgs/Twist.h>
#include <ros/ros.h>

class CmdVelWatchdog
{
public:
  CmdVelWatchdog() : last_update_time_(0.0), received_command_(false)
  {
    ros::NodeHandle private_nh("~");
    std::string input_topic;
    std::string output_topic;
    double timeout;
    double publish_rate;
    private_nh.param("input_topic", input_topic, std::string("/cmd_vel"));
    private_nh.param("output_topic", output_topic, std::string("/sim/cmd_vel"));
    private_nh.param("timeout", timeout, 1.0);
    private_nh.param("publish_rate", publish_rate, 50.0);
    private_nh.param("max_linear_acceleration", max_linear_acceleration_, 1.0);
    private_nh.param("max_angular_acceleration", max_angular_acceleration_, 2.0);
    timeout_ = ros::Duration(timeout);
    subscriber_ = nh_.subscribe(input_topic, 5, &CmdVelWatchdog::commandCallback, this);
    publisher_ = nh_.advertise<geometry_msgs::Twist>(output_topic, 5);
    timer_ = nh_.createTimer(ros::Duration(1.0 / std::max(1.0, publish_rate)),
                            &CmdVelWatchdog::timerCallback, this);
  }

private:
  static double approach(double current, double target, double max_change)
  {
    const double difference = target - current;
    if (std::abs(difference) <= max_change)
    {
      return target;
    }
    return current + std::copysign(max_change, difference);
  }

  static void approachVector(geometry_msgs::Vector3& current,
                             const geometry_msgs::Vector3& target,
                             double max_change)
  {
    current.x = approach(current.x, target.x, max_change);
    current.y = approach(current.y, target.y, max_change);
    current.z = approach(current.z, target.z, max_change);
  }

  void commandCallback(const geometry_msgs::TwistConstPtr& command)
  {
    target_command_ = *command;
    last_command_time_ = ros::Time::now();
    received_command_ = true;
  }

  void timerCallback(const ros::TimerEvent&)
  {
    const ros::Time now = ros::Time::now();
    if (!received_command_ || now - last_command_time_ > timeout_)
    {
      target_command_ = geometry_msgs::Twist();
      received_command_ = false;
    }

    double dt = 0.0;
    if (!last_update_time_.isZero() && now >= last_update_time_)
    {
      dt = (now - last_update_time_).toSec();
    }
    last_update_time_ = now;

    const double linear_change = max_linear_acceleration_ > 0.0 ?
        max_linear_acceleration_ * dt : std::numeric_limits<double>::max();
    const double angular_change = max_angular_acceleration_ > 0.0 ?
        max_angular_acceleration_ * dt : std::numeric_limits<double>::max();
    approachVector(output_command_.linear, target_command_.linear, linear_change);
    approachVector(output_command_.angular, target_command_.angular, angular_change);
    publisher_.publish(output_command_);
  }

  ros::NodeHandle nh_;
  ros::Subscriber subscriber_;
  ros::Publisher publisher_;
  ros::Timer timer_;
  geometry_msgs::Twist target_command_;
  geometry_msgs::Twist output_command_;
  ros::Time last_command_time_;
  ros::Time last_update_time_;
  ros::Duration timeout_;
  double max_linear_acceleration_;
  double max_angular_acceleration_;
  bool received_command_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "cmd_vel_watchdog");
  CmdVelWatchdog watchdog;
  ros::spin();
  return 0;
}
