#include "gps_to_odometry/navsat_transform.h"

#include <memory>
#include <nodelet/nodelet.h>
#include <pluginlib/class_list_macros.h>

namespace gps_to_odometry
{

class NavSatTransformNodelet : public nodelet::Nodelet
{
public:
  void onInit() override
  {
    transform_.reset(new NavSatTransform(getNodeHandle(), getPrivateNodeHandle()));
  }

private:
  std::unique_ptr<NavSatTransform> transform_;
};

}  // namespace gps_to_odometry

PLUGINLIB_EXPORT_CLASS(gps_to_odometry::NavSatTransformNodelet, nodelet::Nodelet)
