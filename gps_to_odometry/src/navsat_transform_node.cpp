#include "gps_to_odometry/navsat_transform.h"

#include <cstdlib>
#include <ros/ros.h>

int main(int argc, char** argv)
{
  ros::init(argc, argv, "gps_to_odometry");
  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");
  gps_to_odometry::NavSatTransform transform(nh, private_nh);
  ros::spin();
  return EXIT_SUCCESS;
}
