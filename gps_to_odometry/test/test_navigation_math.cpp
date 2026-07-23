#include <cmath>

#include <gtest/gtest.h>

#include "gps_to_odometry/navigation_math.h"

namespace gps_to_odometry
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kLatitude = 31.2304;
constexpr double kLongitude = 121.4737;

TEST(LocalEnuConverter, ConvertsOriginAndCardinalOffsets)
{
  LocalEnuConverter converter;
  EXPECT_FALSE(converter.originSet());
  converter.setOrigin(kLatitude, kLongitude, 10.0);
  ASSERT_TRUE(converter.originSet());

  const auto origin = converter.convert(kLatitude, kLongitude, 10.0);
  EXPECT_NEAR(origin[0], 0.0, 1e-6);
  EXPECT_NEAR(origin[1], 0.0, 1e-6);
  EXPECT_NEAR(origin[2], 0.0, 1e-6);

  const double longitude_degrees_per_metre =
      1.0 / (111319.49079327357 * std::cos(kLatitude * kPi / 180.0));
  const auto east =
      converter.convert(kLatitude, kLongitude + 10.0 * longitude_degrees_per_metre, 10.0);
  EXPECT_NEAR(east[0], 10.0, 0.03);
  EXPECT_NEAR(east[1], 0.0, 0.03);
  EXPECT_NEAR(east[2], 0.0, 0.03);

  const double latitude_degrees_per_metre = 1.0 / 110852.0;
  const auto north =
      converter.convert(kLatitude + 10.0 * latitude_degrees_per_metre, kLongitude, 10.0);
  EXPECT_NEAR(north[0], 0.0, 0.03);
  EXPECT_NEAR(north[1], 10.0, 0.08);
  EXPECT_NEAR(north[2], 0.0, 0.03);

  const auto up = converter.convert(kLatitude, kLongitude, 15.0);
  EXPECT_NEAR(up[0], 0.0, 1e-6);
  EXPECT_NEAR(up[1], 0.0, 1e-6);
  EXPECT_NEAR(up[2], 5.0, 1e-6);
}

TEST(QuaternionMath, ConvertsAndNormalizesYaw)
{
  const double expected_yaw = 60.0 * kPi / 180.0;
  double yaw = 0.0;
  ASSERT_TRUE(quaternionToYaw(
      0.0, 0.0, std::sin(expected_yaw / 2.0),
      std::cos(expected_yaw / 2.0), yaw));
  EXPECT_NEAR(yaw, expected_yaw, 1e-12);
  EXPECT_FALSE(quaternionToYaw(0.0, 0.0, 0.0, 0.0, yaw));
  EXPECT_NEAR(normalizeAngle(3.0 * kPi), kPi, 1e-12);
  EXPECT_NEAR(normalizeAngle(-3.0 * kPi), -kPi, 1e-12);
}

TEST(CourseHeadingEstimator, WaitsForConfiguredBaseline)
{
  CourseHeadingEstimator estimator;
  estimator.configure(5.0, 0.90, 0.10);

  CourseHeadingUpdate update = estimator.update(0.0, 0.0);
  EXPECT_EQ(update.state, CourseHeadingUpdate::WAITING);
  EXPECT_NEAR(update.remaining_distance, 5.0, 1e-12);

  update = estimator.update(4.9, 0.0);
  EXPECT_EQ(update.state, CourseHeadingUpdate::WAITING);
  EXPECT_NEAR(update.remaining_distance, 0.1, 1e-9);

  update = estimator.update(5.1, 0.0);
  ASSERT_EQ(update.state, CourseHeadingUpdate::CONFIRMED);
  EXPECT_NEAR(update.yaw, 0.0, 1e-12);
  EXPECT_GE(update.variance, 0.0);
}

TEST(CourseHeadingEstimator, FitsNoisyNorthCourse)
{
  CourseHeadingEstimator estimator;
  estimator.configure(5.0, 0.90, 0.10);

  CourseHeadingUpdate update;
  for (int index = 0; index <= 25; ++index)
  {
    const double east_noise = 0.15 * std::sin(0.8 * index);
    update = estimator.update(east_noise, 0.25 * index);
  }

  ASSERT_EQ(update.state, CourseHeadingUpdate::CONFIRMED);
  EXPECT_NEAR(update.yaw, kPi / 2.0, 0.05);
  EXPECT_GE(update.linearity, 0.90);
}

TEST(CourseHeadingEstimator, RejectsCurvedInitialization)
{
  CourseHeadingEstimator estimator;
  estimator.configure(5.0, 0.90, 0.10);

  estimator.update(0.0, 0.0);
  estimator.update(0.0, 2.0);
  estimator.update(0.0, 4.0);
  estimator.update(2.0, 4.0);
  const CourseHeadingUpdate update = estimator.update(4.0, 4.0);

  EXPECT_EQ(update.state, CourseHeadingUpdate::REJECTED);
  EXPECT_LT(update.linearity, 0.90);
}

}  // namespace
}  // namespace gps_to_odometry

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
