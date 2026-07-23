#ifndef GPS_TO_ODOMETRY_NAVIGATION_MATH_H
#define GPS_TO_ODOMETRY_NAVIGATION_MATH_H

#include <array>
#include <deque>

namespace gps_to_odometry
{

double normalizeAngle(double angle);

bool quaternionToYaw(double x, double y, double z, double w, double& yaw);

class LocalEnuConverter
{
public:
  LocalEnuConverter();

  void setOrigin(double latitude, double longitude, double altitude);
  bool originSet() const;
  std::array<double, 3> convert(
      double latitude, double longitude, double altitude) const;

private:
  static std::array<double, 3> geodeticToEcef(
      double latitude, double longitude, double altitude);

  bool origin_set_;
  double origin_latitude_rad_;
  double origin_longitude_rad_;
  std::array<double, 3> origin_ecef_;
};

struct CourseHeadingUpdate
{
  enum State
  {
    WAITING,
    CONFIRMED,
    REJECTED
  };

  State state = WAITING;
  double yaw = 0.0;
  double variance = -1.0;
  double baseline = 0.0;
  double linearity = 0.0;
  double remaining_distance = 0.0;
};

class CourseHeadingEstimator
{
public:
  CourseHeadingEstimator();

  void configure(double minimum_distance,
                 double minimum_linearity,
                 double sample_distance);
  void reset();
  CourseHeadingUpdate update(double east, double north);

private:
  double minimum_distance_;
  double minimum_linearity_;
  double sample_distance_;
  bool confirmed_;
  double yaw_;
  double variance_;
  std::deque<std::array<double, 2>> samples_;
};

}  // namespace gps_to_odometry

#endif  // GPS_TO_ODOMETRY_NAVIGATION_MATH_H
