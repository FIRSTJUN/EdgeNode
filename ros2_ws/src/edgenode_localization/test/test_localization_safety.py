"""Sensor freshness and duplicate-IMU regressions; run in an isolated ROS domain."""
import math
import unittest
from unittest.mock import Mock, patch

import numpy as np
import rclpy
from morai_ros2_msgs.msg import GPSMessage
from sensor_msgs.msg import Imu

from edgenode_localization.localization_node import LocalizationNode


class LocalizationSafetyTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(args=[])

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.now = 1_000_000_000
        patcher = patch('edgenode_localization.localization_node.time.monotonic_ns',
                        side_effect=lambda: self.now)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.node = LocalizationNode()
        self.addCleanup(self.node.destroy_node)
        for field in ('gps_odometry', 'gps_speed', 'odometry', 'status'):
            setattr(self.node, field + '_publisher', Mock())
        self.node.gps_transformer = Mock()
        self.node.gps_transformer.transform.return_value = (11.0, 21.0)
        self.gps = GPSMessage(longitude=127.0, latitude=37.0,
                              east_offset=1.0, north_offset=1.0)
        self.gps.header.stamp.sec = 1
        self.imu = Imu()
        self.imu.header.stamp.sec = 1
        self.imu.orientation.w = 1.0
        self.node.gps_callback(self.gps)
        self.node.imu_callback(self.imu)
        self.assertTrue(self.node.ekf.initialized)
        self.node.odometry_publisher.reset_mock()

    def test_duplicate_and_backward_imu_never_refuse_yaw_or_refresh_freshness(self):
        covariance = self.node.ekf.get_covariance()
        state = self.node.ekf.get_state()
        stamp = self.node._imu_receive_ns
        for seconds in (1, 0):
            # Positive header timestamp in the past, not the zero-stamp fallback.
            self.imu.header.stamp.sec = seconds
            self.imu.header.stamp.nanosec = 500_000_000 if seconds == 0 else 0
            self.now += 100_000_000
            self.imu.orientation.z = math.sin(0.5)
            self.imu.orientation.w = math.cos(0.5)
            self.node.imu_callback(self.imu)
        np.testing.assert_array_equal(self.node.ekf.get_state(), state)
        np.testing.assert_array_equal(self.node.ekf.get_covariance(), covariance)
        self.assertEqual(self.node._imu_receive_ns, stamp)
        self.node.odometry_publisher.publish.assert_not_called()

    def test_gps_dropout_suppresses_pose_despite_advancing_imu(self):
        self.now += 600_000_000
        self.imu.header.stamp.nanosec = 20_000_000
        self.node.imu_callback(self.imu)
        self.node.odometry_publisher.publish.assert_not_called()
        self.node.publish_status()
        self.assertEqual(self.node.status_publisher.publish.call_args.args[0].data,
                         'SENSORS_STALE')

    def test_imu_dropout_suppresses_pose_and_status_is_stale(self):
        self.now += 600_000_000
        self.gps.header.stamp.sec = 2
        self.node.gps_callback(self.gps)
        self.node._publish_ekf_odometry(self.gps.header.stamp)
        self.node.odometry_publisher.publish.assert_not_called()
        self.node.publish_status()
        self.assertEqual(self.node.status, 'SENSORS_STALE')

    def test_invalid_gps_prevents_imu_from_publishing_pose(self):
        self.gps.latitude = math.nan
        self.node.gps_callback(self.gps)
        self.imu.header.stamp.nanosec = 20_000_000
        self.node.imu_callback(self.imu)
        self.node.odometry_publisher.publish.assert_not_called()

    def test_invalid_imu_does_not_renew_its_watchdog(self):
        stamp = self.node._imu_receive_ns
        self.now += 100_000_000
        self.imu.orientation.w = 0.0
        self.node.imu_callback(self.imu)
        self.assertEqual(self.node._imu_receive_ns, stamp)
        self.assertFalse(self.node._sensor_inputs_fresh())
        self.node.odometry_publisher.publish.assert_not_called()

    def test_fresh_sensor_recovery_restores_odometry(self):
        self.now += 700_000_000
        self.gps.header.stamp.sec = 2
        self.node.gps_callback(self.gps)
        self.imu.header.stamp.sec = 2
        self.node.imu_callback(self.imu)
        self.node.odometry_publisher.publish.assert_called_once()
        self.node.publish_status()
        self.assertEqual(self.node.status, 'EKF_READY')

    def test_equivalent_quaternion_signs_preserve_yaw(self):
        for sign in (1, -1):
            self.imu.header.stamp.nanosec += 20_000_000
            self.imu.orientation.z = sign * math.sin(0.3)
            self.imu.orientation.w = sign * math.cos(0.3)
            self.node.imu_callback(self.imu)
            self.assertAlmostEqual(self.node.latest_imu_yaw, 0.6)
