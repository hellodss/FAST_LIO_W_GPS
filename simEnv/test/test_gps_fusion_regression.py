#!/usr/bin/env python3

import bisect
import math
import os
import threading
import time
import unittest

import rosbag
import rospy
import rostest
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


def pose_sample(message):
    return (
        message.header.stamp.to_sec(),
        message.pose.pose.position.x,
        message.pose.pose.position.y,
        yaw_from_quaternion(message.pose.pose.orientation),
    )


def interpolate_pose(samples, stamp):
    stamps = [sample[0] for sample in samples]
    upper = bisect.bisect_left(stamps, stamp)
    if upper == 0 or upper >= len(samples):
        return None
    before = samples[upper - 1]
    after = samples[upper]
    interval = after[0] - before[0]
    if interval <= 1e-9 or stamp - before[0] > 0.25 or after[0] - stamp > 0.25:
        return None
    ratio = (stamp - before[0]) / interval
    return (
        stamp,
        before[1] + ratio * (after[1] - before[1]),
        before[2] + ratio * (after[2] - before[2]),
        normalize_angle(before[3] + ratio * normalize_angle(after[3] - before[3])),
    )


def relative_pose(first, second):
    dx = second[1] - first[1]
    dy = second[2] - first[2]
    cosine = math.cos(first[3])
    sine = math.sin(first[3])
    return (
        cosine * dx + sine * dy,
        -sine * dx + cosine * dy,
        normalize_angle(second[3] - first[3]),
    )


class GpsFusionRegressionTest(unittest.TestCase):
    def setUp(self):
        self._data_lock = threading.Lock()
        self._bag_lock = threading.Lock()
        self._bag = None
        self._estimate_samples = []
        self._truth_samples = []
        self._latest_gps_yaw_variance = -1.0
        self._gps_fix_received = False

        self._command_publisher = rospy.Publisher(
            "/cmd_vel", Twist, queue_size=10
        )
        self._subscribers = [
            rospy.Subscriber(
                "/Odometry", Odometry, self._on_estimate, queue_size=100
            ),
            rospy.Subscriber(
                "/ground_truth/odometry", Odometry, self._on_truth, queue_size=100
            ),
            rospy.Subscriber(
                "/odometry/gps", Odometry, self._on_gps_odometry, queue_size=100
            ),
            rospy.Subscriber(
                "/gps/fix", NavSatFix, self._on_gps_fix, queue_size=100
            ),
        ]

        self._startup_timeout = rospy.get_param("~startup_timeout", 75.0)
        self._rpe_delta = rospy.get_param("~relative_pose_delta", 1.0)
        self._minimum_distance = rospy.get_param("~minimum_distance", 8.0)
        self._maximum_ate_rmse = rospy.get_param("~maximum_ate_rmse", 1.0)
        self._maximum_ate = rospy.get_param("~maximum_ate", 2.5)
        self._maximum_rpe_translation_rmse = rospy.get_param(
            "~maximum_rpe_translation_rmse", 0.6
        )
        self._maximum_rpe_yaw_rmse = math.radians(
            rospy.get_param("~maximum_rpe_yaw_rmse_degrees", 12.0)
        )
        self._bag_directory = rospy.get_param(
            "~bag_directory", "/tmp/fastlio_gps_regression"
        )

    def tearDown(self):
        self._publish_command(0.0, 0.0, record=False)
        with self._bag_lock:
            if self._bag is not None:
                self._bag.close()
                self._bag = None
        for subscriber in self._subscribers:
            subscriber.unregister()

    def _write_bag(self, topic, message, stamp=None):
        with self._bag_lock:
            if self._bag is None:
                return
            if stamp is None or stamp.is_zero():
                stamp = rospy.Time.now()
            self._bag.write(topic, message, stamp)

    def _on_estimate(self, message):
        with self._data_lock:
            self._estimate_samples.append(pose_sample(message))
        self._write_bag("/Odometry", message, message.header.stamp)

    def _on_truth(self, message):
        with self._data_lock:
            self._truth_samples.append(pose_sample(message))
        self._write_bag("/ground_truth/odometry", message, message.header.stamp)

    def _on_gps_odometry(self, message):
        with self._data_lock:
            self._latest_gps_yaw_variance = message.pose.covariance[35]
        self._write_bag("/odometry/gps", message, message.header.stamp)

    def _on_gps_fix(self, message):
        with self._data_lock:
            self._gps_fix_received = True
        self._write_bag("/gps/fix", message, message.header.stamp)

    def _ready(self):
        with self._data_lock:
            return (
                len(self._estimate_samples) >= 5
                and len(self._truth_samples) >= 5
                and self._gps_fix_received
                and self._latest_gps_yaw_variance >= 0.0
            )

    def _wait_for_stack(self):
        deadline = time.monotonic() + self._startup_timeout
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if self._command_publisher.get_num_connections() > 0 and self._ready():
                return
            time.sleep(0.05)
        self.fail(
            "FAST-LIO/Gazebo did not become ready within %.1f wall-clock seconds"
            % self._startup_timeout
        )

    def _publish_command(self, linear, angular, record=True):
        command = Twist()
        command.linear.x = linear
        command.angular.z = angular
        self._command_publisher.publish(command)
        if record:
            self._write_bag("/cmd_vel", command, rospy.Time.now())

    def _run_segment(self, duration, linear, angular):
        start = rospy.Time.now()
        rate = rospy.Rate(20)
        while not rospy.is_shutdown() and (rospy.Time.now() - start).to_sec() < duration:
            self._publish_command(linear, angular)
            rate.sleep()

    def _start_bag(self):
        os.makedirs(self._bag_directory, exist_ok=True)
        filename = "gps_fusion_%s.bag" % time.strftime("%Y%m%d_%H%M%S")
        bag_path = os.path.join(self._bag_directory, filename)
        with self._bag_lock:
            self._bag = rosbag.Bag(bag_path, "w")
        rospy.loginfo("GPS fusion regression bag: %s", bag_path)
        return bag_path

    def _evaluate(self, bag_path, motion_start, motion_end):
        estimates = []
        truths = []
        with rosbag.Bag(bag_path, "r") as recorded_bag:
            for topic, message, _ in recorded_bag.read_messages(
                    topics=["/Odometry", "/ground_truth/odometry"]):
                if topic == "/Odometry":
                    estimates.append(pose_sample(message))
                else:
                    truths.append(pose_sample(message))
        estimates.sort()
        truths.sort()

        estimates = [
            sample for sample in estimates
            if motion_start <= sample[0] <= motion_end
        ]
        truths = [
            sample for sample in truths
            if motion_start - 0.5 <= sample[0] <= motion_end + 0.5
        ]
        matched = []
        for estimate in estimates:
            truth = interpolate_pose(truths, estimate[0])
            if truth is not None:
                matched.append((estimate, truth))

        self.assertGreaterEqual(
            len(matched), 200, "Too few synchronized FAST-LIO/ground-truth samples"
        )
        duration = matched[-1][0][0] - matched[0][0][0]
        self.assertGreater(duration, 15.0, "Regression trajectory is too short")

        ate_errors = [
            math.hypot(estimate[1] - truth[1], estimate[2] - truth[2])
            for estimate, truth in matched
        ]
        ate_rmse = math.sqrt(
            sum(error * error for error in ate_errors) / len(ate_errors)
        )
        ate_maximum = max(ate_errors)

        truth_distance = sum(
            math.hypot(
                matched[index][1][1] - matched[index - 1][1][1],
                matched[index][1][2] - matched[index - 1][1][2],
            )
            for index in range(1, len(matched))
        )

        matched_stamps = [pair[0][0] for pair in matched]
        rpe_translation_errors = []
        rpe_yaw_errors = []
        for index, pair in enumerate(matched):
            target_stamp = pair[0][0] + self._rpe_delta
            target_index = bisect.bisect_left(matched_stamps, target_stamp)
            if target_index >= len(matched):
                break
            if abs(matched_stamps[target_index] - target_stamp) > 0.10:
                continue
            estimate_relative = relative_pose(pair[0], matched[target_index][0])
            truth_relative = relative_pose(pair[1], matched[target_index][1])
            rpe_translation_errors.append(
                math.hypot(
                    estimate_relative[0] - truth_relative[0],
                    estimate_relative[1] - truth_relative[1],
                )
            )
            rpe_yaw_errors.append(
                abs(normalize_angle(estimate_relative[2] - truth_relative[2]))
            )

        self.assertGreaterEqual(
            len(rpe_translation_errors), 100,
            "Too few samples to calculate relative pose error"
        )
        rpe_translation_rmse = math.sqrt(
            sum(error * error for error in rpe_translation_errors)
            / len(rpe_translation_errors)
        )
        rpe_yaw_rmse = math.sqrt(
            sum(error * error for error in rpe_yaw_errors)
            / len(rpe_yaw_errors)
        )

        rospy.loginfo(
            "GPS fusion regression metrics: samples=%d duration=%.2fs "
            "distance=%.2fm ATE_RMSE=%.3fm ATE_MAX=%.3fm "
            "RPE_%.1fs_RMSE=%.3fm RPE_YAW_RMSE=%.2fdeg",
            len(matched), duration, truth_distance, ate_rmse, ate_maximum,
            self._rpe_delta, rpe_translation_rmse,
            math.degrees(rpe_yaw_rmse),
        )

        self.assertGreaterEqual(
            truth_distance, self._minimum_distance,
            "The simulated vehicle did not complete the commanded trajectory"
        )
        self.assertLessEqual(ate_rmse, self._maximum_ate_rmse)
        self.assertLessEqual(ate_maximum, self._maximum_ate)
        self.assertLessEqual(
            rpe_translation_rmse, self._maximum_rpe_translation_rmse
        )
        self.assertLessEqual(rpe_yaw_rmse, self._maximum_rpe_yaw_rmse)

    def test_gazebo_fastlio_gps_regression(self):
        self._wait_for_stack()
        bag_path = self._start_bag()

        self._run_segment(2.0, 0.0, 0.0)
        motion_start = rospy.Time.now().to_sec()
        self._run_segment(5.0, 0.7, 0.0)
        self._run_segment(2.5, 0.0, 0.45)
        self._run_segment(5.0, 0.8, 0.0)
        self._run_segment(2.5, 0.0, -0.45)
        self._run_segment(5.0, 1.0, 0.15)
        self._run_segment(3.0, 0.0, 0.0)
        motion_end = rospy.Time.now().to_sec()

        with self._bag_lock:
            self._bag.close()
            self._bag = None
        self.assertTrue(os.path.isfile(bag_path))
        self.assertGreater(os.path.getsize(bag_path), 10000)
        self._evaluate(bag_path, motion_start, motion_end)


if __name__ == "__main__":
    rospy.init_node("gps_fusion_regression_test", anonymous=True)
    rostest.rosrun(
        "sim_env", "gps_fusion_regression", GpsFusionRegressionTest
    )
