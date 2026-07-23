#include "gps_to_odometry/navigation_math.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gps_to_odometry
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegreesToRadians = kPi / 180.0;
constexpr double kWgs84SemiMajorAxis = 6378137.0;
constexpr double kWgs84EccentricitySquared = 6.6943799901413165e-3;
}  // namespace

double normalizeAngle(double angle)
{
  while (angle > kPi)
  {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi)
  {
    angle += 2.0 * kPi;
  }
  return angle;
}

bool quaternionToYaw(
    double x, double y, double z, double w, double& yaw)
{
  const double norm_squared = x * x + y * y + z * z + w * w;
  if (!std::isfinite(norm_squared) || norm_squared < 1e-12)
  {
    return false;
  }

  const double inverse_norm = 1.0 / std::sqrt(norm_squared);
  x *= inverse_norm;
  y *= inverse_norm;
  z *= inverse_norm;
  w *= inverse_norm;
  yaw = std::atan2(2.0 * (w * z + x * y),
                   1.0 - 2.0 * (y * y + z * z));
  return std::isfinite(yaw);
}

LocalEnuConverter::LocalEnuConverter()
  : origin_set_(false),
    origin_latitude_rad_(0.0),
    origin_longitude_rad_(0.0),
    origin_ecef_{{0.0, 0.0, 0.0}}
{
}

void LocalEnuConverter::setOrigin(
    double latitude, double longitude, double altitude)
{
  origin_latitude_rad_ = latitude * kDegreesToRadians;
  origin_longitude_rad_ = longitude * kDegreesToRadians;
  origin_ecef_ = geodeticToEcef(latitude, longitude, altitude);
  origin_set_ = true;
}

bool LocalEnuConverter::originSet() const
{
  return origin_set_;
}

std::array<double, 3> LocalEnuConverter::convert(
    double latitude, double longitude, double altitude) const
{
  if (!origin_set_)
  {
    throw std::logic_error("ENU origin has not been initialized");
  }

  const std::array<double, 3> ecef =
      geodeticToEcef(latitude, longitude, altitude);
  const double dx = ecef[0] - origin_ecef_[0];
  const double dy = ecef[1] - origin_ecef_[1];
  const double dz = ecef[2] - origin_ecef_[2];
  const double sin_lat = std::sin(origin_latitude_rad_);
  const double cos_lat = std::cos(origin_latitude_rad_);
  const double sin_lon = std::sin(origin_longitude_rad_);
  const double cos_lon = std::cos(origin_longitude_rad_);
  return {{-sin_lon * dx + cos_lon * dy,
           -sin_lat * cos_lon * dx - sin_lat * sin_lon * dy + cos_lat * dz,
           cos_lat * cos_lon * dx + cos_lat * sin_lon * dy + sin_lat * dz}};
}

std::array<double, 3> LocalEnuConverter::geodeticToEcef(
    double latitude, double longitude, double altitude)
{
  const double lat = latitude * kDegreesToRadians;
  const double lon = longitude * kDegreesToRadians;
  const double sin_lat = std::sin(lat);
  const double cos_lat = std::cos(lat);
  const double radius = kWgs84SemiMajorAxis /
      std::sqrt(1.0 - kWgs84EccentricitySquared * sin_lat * sin_lat);
  return {{(radius + altitude) * cos_lat * std::cos(lon),
           (radius + altitude) * cos_lat * std::sin(lon),
           (radius * (1.0 - kWgs84EccentricitySquared) + altitude) * sin_lat}};
}

CourseHeadingEstimator::CourseHeadingEstimator()
  : minimum_distance_(5.0),
    minimum_linearity_(0.90),
    sample_distance_(0.20),
    confirmed_(false),
    yaw_(0.0),
    variance_(-1.0)
{
}

void CourseHeadingEstimator::configure(
    double minimum_distance,
    double minimum_linearity,
    double sample_distance)
{
  minimum_distance_ = std::max(0.5, minimum_distance);
  minimum_linearity_ = std::max(0.5, std::min(1.0, minimum_linearity));
  sample_distance_ = std::max(0.05, sample_distance);
  reset();
}

void CourseHeadingEstimator::reset()
{
  confirmed_ = false;
  yaw_ = 0.0;
  variance_ = -1.0;
  samples_.clear();
}

CourseHeadingUpdate CourseHeadingEstimator::update(double east, double north)
{
  CourseHeadingUpdate result;
  if (confirmed_)
  {
    result.state = CourseHeadingUpdate::CONFIRMED;
    result.yaw = yaw_;
    result.variance = variance_;
    result.linearity = 1.0;
    return result;
  }

  const std::array<double, 2> point{{east, north}};
  if (samples_.empty())
  {
    samples_.push_back(point);
    result.remaining_distance = minimum_distance_;
    return result;
  }

  const double sample_dx = point[0] - samples_.back()[0];
  const double sample_dy = point[1] - samples_.back()[1];
  if (std::hypot(sample_dx, sample_dy) >= sample_distance_)
  {
    samples_.push_back(point);
  }

  const double baseline_x = point[0] - samples_.front()[0];
  const double baseline_y = point[1] - samples_.front()[1];
  result.baseline = std::hypot(baseline_x, baseline_y);
  result.remaining_distance =
      std::max(0.0, minimum_distance_ - result.baseline);
  if (result.baseline < minimum_distance_)
  {
    return result;
  }

  double mean_x = 0.0;
  double mean_y = 0.0;
  for (const auto& sample : samples_)
  {
    mean_x += sample[0];
    mean_y += sample[1];
  }
  mean_x /= static_cast<double>(samples_.size());
  mean_y /= static_cast<double>(samples_.size());

  double covariance_xx = 0.0;
  double covariance_xy = 0.0;
  double covariance_yy = 0.0;
  for (const auto& sample : samples_)
  {
    const double dx = sample[0] - mean_x;
    const double dy = sample[1] - mean_y;
    covariance_xx += dx * dx;
    covariance_xy += dx * dy;
    covariance_yy += dy * dy;
  }

  const double trace = covariance_xx + covariance_yy;
  const double discriminant =
      std::hypot(covariance_xx - covariance_yy, 2.0 * covariance_xy);
  const double largest_eigenvalue = 0.5 * (trace + discriminant);
  result.linearity =
      trace > 1e-9 ? largest_eigenvalue / trace : 0.0;
  if (result.linearity < minimum_linearity_)
  {
    result.state = CourseHeadingUpdate::REJECTED;
    samples_.clear();
    samples_.push_back(point);
    return result;
  }

  const double principal_angle = 0.5 * std::atan2(
      2.0 * covariance_xy, covariance_xx - covariance_yy);
  double direction_x = std::cos(principal_angle);
  double direction_y = std::sin(principal_angle);
  if (direction_x * baseline_x + direction_y * baseline_y < 0.0)
  {
    direction_x = -direction_x;
    direction_y = -direction_y;
  }

  yaw_ = std::atan2(direction_y, direction_x);
  variance_ = std::max(
      1e-4,
      (trace - largest_eigenvalue) / std::max(1e-6, largest_eigenvalue));
  confirmed_ = true;
  result.state = CourseHeadingUpdate::CONFIRMED;
  result.yaw = yaw_;
  result.variance = variance_;
  return result;
}

}  // namespace gps_to_odometry
