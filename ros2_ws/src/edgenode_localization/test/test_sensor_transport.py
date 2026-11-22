"""Real DDS callback/initialization smoke tests, isolated from live MORAI topics."""

import math
import time
import unittest
import uuid

import rclpy
from morai_ros2_msgs.msg import GPSMessage
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from edgenode_localization.localization_node import LocalizationNode


class TestSensorTransport(unittest.TestCase):
    def setUp(self):
        # Every sensor and output topic is remapped; never publish on live /gps or /Imu.
        prefix = '/localization_test_' + uuid.uuid4().hex
        topics = ['/gps', '/Imu', '/localization/gps_odometry',
                  '/localization/gps_speed', '/localization/odometry',
                  '/localization/status']
        args = ['--ros-args', '-r', '__node:=localization_transport_test']
        for topic in topics:
            args.extend(['-r', f'{topic}:={prefix}{topic}'])
        rclpy.init(args=args)
        self.addCleanup(rclpy.shutdown)
        self.node = LocalizationNode()
        self.addCleanup(self.node.destroy_node)
        self.probe = rclpy.create_node(
            'sensor_fixture', cli_args=['--ros-args', '-r', '__node:=sensor_fixture'])
        self.addCleanup(self.probe.destroy_node)
        self.executor = SingleThreadedExecutor()
        self.addCleanup(self.executor.shutdown)
        self.executor.add_node(self.node)
        self.executor.add_node(self.probe)
        self.gps_pub = self.probe.create_publisher(GPSMessage, '/gps', qos_profile_sensor_data)
        self.imu_pub = self.probe.create_publisher(Imu, '/Imu', qos_profile_sensor_data)
        self.received = {topic: [] for topic in topics[2:]}
        self.subscriptions = []
        for topic, kind in [('/localization/gps_odometry', Odometry),
                            ('/localization/odometry', Odometry),
                            ('/localization/status', String)]:
            self.subscriptions.append(self.probe.create_subscription(
                kind, topic, self.received[topic].append, 10))
        self.until(lambda: self.gps_pub.get_subscription_count() == 1
                   and self.imu_pub.get_subscription_count() == 1)

    def until(self, predicate, timeout=5.0):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.02)
        self.assertTrue(predicate(), 'DDS delivery/condition timed out')

    def exercise_order(self, imu_first):
        # Check the timer even when no sensor data has arrived.
        self.until(lambda: bool(self.received['/localization/status']))
        self.assertEqual(self.received['/localization/status'][-1].data, 'WAIT_FOR_SENSORS')
        gps = GPSMessage(longitude=126.774, latitude=37.239,
                         east_offset=302459.942, north_offset=4122635.537)
        gps.header.stamp.sec = 10
        imu = Imu()
        imu.orientation.w = 1.0
        # Zero timestamp intentionally exercises node-clock fallback on IMU.
        if imu_first:
            self.imu_pub.publish(imu)
            self.until(lambda: self.node.latest_imu_yaw is not None)
        else:
            self.gps_pub.publish(gps)
            self.until(lambda: self.node.latest_gps_local is not None)
        self.assertFalse(self.node.ekf.initialized)
        if imu_first:
            self.gps_pub.publish(gps)
        else:
            self.imu_pub.publish(imu)
        self.until(lambda: self.node.ekf.initialized)
        # GPS-last initializes but EKF output is emitted on the next valid IMU.
        self.imu_pub.publish(imu)
        self.until(lambda: bool(self.received['/localization/odometry'])
                   and bool(self.received['/localization/gps_odometry']))
        self.node.publish_status()
        self.until(lambda: any(m.data == 'EKF_READY'
                              for m in self.received['/localization/status']))
        self.assertIsNotNone(self.node.latest_gps)
        self.assertIsNotNone(self.node.latest_imu)
        odom = self.received['/localization/odometry'][-1]
        self.assertEqual(odom.header.frame_id, 'map')
        self.assertEqual(odom.child_frame_id, 'base_link')
        self.assertGreater(odom.header.stamp.sec, 0)
        self.assertEqual(odom.twist.twist.linear.x, 0.0)
        for value in (odom.pose.pose.position.x, odom.pose.pose.position.y,
                      odom.pose.pose.orientation.w):
            self.assertTrue(math.isfinite(value))
        debug = self.received['/localization/gps_odometry'][-1]
        self.assertAlmostEqual(odom.pose.pose.position.x, debug.pose.pose.position.x)
        self.assertAlmostEqual(odom.pose.pose.position.y, debug.pose.pose.position.y)
        # Duplicate timestamps must not re-fuse yaw or refresh odometry.
        imu.header.stamp.sec = 20
        self.imu_pub.publish(imu)
        self.until(lambda: self.received['/localization/odometry'][-1].header.stamp.sec == 20)
        before = len(self.received['/localization/odometry'])
        self.imu_pub.publish(imu)
        deadline = time.monotonic() + 0.05
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.01)
        self.assertEqual(len(self.received['/localization/odometry']), before)
        imu.header.stamp.nanosec = 20_000_000
        self.imu_pub.publish(imu)
        self.until(lambda: len(self.received['/localization/odometry']) > before)

    def test_imu_then_gps(self):
        self.exercise_order(imu_first=True)

    def test_gps_then_imu(self):
        self.exercise_order(imu_first=False)
