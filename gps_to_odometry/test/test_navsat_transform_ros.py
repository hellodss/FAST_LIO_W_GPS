#!/usr/bin/env python3

import math
import threading
import unittest

import rospy
import rostest
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus


LATITUDE = 31.2304
LONGITUDE = 121.4737
ALTITUDE = 10.0
PI = math.pi


def longitude_offset_for_east_metres(metres):
    return metres / (111319.49079327357 * math.cos(math.radians(LATITUDE)))


def latitude_offset_for_north_metres(metres):
    return metres / 110852.0


def yaw_from_quaternion(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


class NavSatTransformRosTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rospy.init_node("navsat_transform_ros_test", anonymous=True)
        cls._lock = threading.Lock()
        cls._imu_odometry = []
        cls._course_odometry = []
        cls._imu_fix_publisher = rospy.Publisher(
            "/test/gps_imu/fix", NavSatFix, queue_size=10
        )
        cls._imu_publisher = rospy.Publisher(
            "/test/gps_imu/imu", Imu, queue_size=10
        )
        cls._course_fix_publisher = rospy.Publisher(
            "/test/gps_course/fix", NavSatFix, queue_size=10
        )
        cls._imu_odometry_subscriber = rospy.Subscriber(
            "/test/gps_imu/odometry", Odometry, cls._on_imu_odometry
        )
        cls._course_odometry_subscriber = rospy.Subscriber(
            "/test/gps_course/odometry", Odometry, cls._on_course_odometry
        )
        cls._wait_for_connections()

    @classmethod
    def _on_imu_odometry(cls, message):
        with cls._lock:
            cls._imu_odometry.append(message)

    @classmethod
    def _on_course_odometry(cls, message):
        with cls._lock:
            cls._course_odometry.append(message)

    @classmethod
    def _wait_for_connections(cls):
        deadline = rospy.Time.now() + rospy.Duration(10.0)
        rate = rospy.Rate(50)
        while not rospy.is_shutdown():
            publishers_ready = (
                cls._imu_fix_publisher.get_num_connections() > 0
                and cls._imu_publisher.get_num_connections() > 0
                and cls._course_fix_publisher.get_num_connections() > 0
            )
            subscribers_ready = (
                cls._imu_odometry_subscriber.get_num_connections() > 0
                and cls._course_odometry_subscriber.get_num_connections() > 0
            )
            if publishers_ready and subscribers_ready:
                return
            if rospy.Time.now() >= deadline:
                raise RuntimeError("Timed out waiting for gps_to_odometry connections")
            rate.sleep()

    @classmethod
    def _fix(cls, east=0.0, north=0.0, up=0.0):
        message = NavSatFix()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = "test_gps_link"
        message.status.status = NavSatStatus.STATUS_FIX
        message.status.service = NavSatStatus.SERVICE_GPS
        message.latitude = LATITUDE + latitude_offset_for_north_metres(north)
        message.longitude = LONGITUDE + longitude_offset_for_east_metres(east)
        message.altitude = ALTITUDE + up
        message.position_covariance = [
            0.04, 0.01, 0.0,
            0.01, 0.09, 0.0,
            0.0, 0.0, 0.16,
        ]
        message.position_covariance_type = NavSatFix.COVARIANCE_TYPE_KNOWN
        return message

    @classmethod
    def _imu(cls, yaw, yaw_variance):
        message = Imu()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = "test_imu_link"
        message.orientation.z = math.sin(0.5 * yaw)
        message.orientation.w = math.cos(0.5 * yaw)
        message.orientation_covariance[0] = 0.01
        message.orientation_covariance[4] = 0.01
        message.orientation_covariance[8] = yaw_variance
        return message

    @classmethod
    def _publish_and_wait(cls, publisher, message, messages):
        with cls._lock:
            previous_count = len(messages)
        publisher.publish(message)
        deadline = rospy.Time.now() + rospy.Duration(3.0)
        rate = rospy.Rate(100)
        while not rospy.is_shutdown():
            with cls._lock:
                if len(messages) > previous_count:
                    return messages[-1]
            if rospy.Time.now() >= deadline:
                raise RuntimeError("Timed out waiting for odometry output")
            rate.sleep()
        raise RuntimeError("ROS shutdown while waiting for odometry output")

    def test_imu_and_course_heading_contract(self):
        unknown = self._publish_and_wait(
            self._imu_fix_publisher, self._fix(), self._imu_odometry
        )
        self.assertEqual(unknown.header.frame_id, "test_enu")
        self.assertEqual(unknown.child_frame_id, "test_gps_link")
        self.assertLess(unknown.pose.covariance[35], 0.0)
        self.assertAlmostEqual(unknown.pose.pose.orientation.w, 1.0, places=12)

        self._imu_publisher.publish(self._imu(PI / 3.0, 1.0))
        rospy.sleep(0.05)
        rejected = self._publish_and_wait(
            self._imu_fix_publisher, self._fix(east=1.0), self._imu_odometry
        )
        self.assertLess(rejected.pose.covariance[35], 0.0)

        self._imu_publisher.publish(self._imu(PI / 3.0, 0.01))
        rospy.sleep(0.05)
        confirmed = self._publish_and_wait(
            self._imu_fix_publisher, self._fix(east=2.0, up=0.5),
            self._imu_odometry
        )
        self.assertAlmostEqual(confirmed.pose.pose.position.x, 2.0, delta=0.03)
        self.assertAlmostEqual(confirmed.pose.pose.position.y, 0.0, delta=0.03)
        self.assertAlmostEqual(confirmed.pose.pose.position.z, 0.5, delta=0.01)
        self.assertAlmostEqual(
            yaw_from_quaternion(confirmed.pose.pose.orientation), PI / 3.0,
            delta=1e-6
        )
        self.assertAlmostEqual(confirmed.pose.covariance[35], 0.01, places=12)
        self.assertAlmostEqual(confirmed.pose.covariance[0], 0.04, places=12)
        self.assertAlmostEqual(confirmed.pose.covariance[1], 0.01, places=12)
        self.assertAlmostEqual(confirmed.pose.covariance[7], 0.09, places=12)
        self.assertAlmostEqual(confirmed.pose.covariance[14], 0.16, places=12)

        course_start = self._publish_and_wait(
            self._course_fix_publisher, self._fix(), self._course_odometry
        )
        self.assertLess(course_start.pose.covariance[35], 0.0)
        course_short = self._publish_and_wait(
            self._course_fix_publisher, self._fix(north=0.4),
            self._course_odometry
        )
        self.assertLess(course_short.pose.covariance[35], 0.0)
        course_confirmed = self._publish_and_wait(
            self._course_fix_publisher, self._fix(north=1.1),
            self._course_odometry
        )
        self.assertGreaterEqual(course_confirmed.pose.covariance[35], 0.0)
        self.assertAlmostEqual(
            yaw_from_quaternion(course_confirmed.pose.pose.orientation),
            PI / 2.0, delta=0.02
        )


if __name__ == "__main__":
    rostest.rosrun(
        "gps_to_odometry", "navsat_transform_ros", NavSatTransformRosTest
    )
