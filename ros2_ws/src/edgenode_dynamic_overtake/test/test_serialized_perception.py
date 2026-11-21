"""Queued original inputs must be consumed before a bounded pose-pair wait."""
import json

import pytest
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import String
from rclpy.serialization import serialize_message

from edgenode_dynamic_overtake.imu_transport import encode
from edgenode_dynamic_overtake.serialized_roof_perception import SerializedRoofPerceptionNode


class Inbox:
    def __init__(self, kind, messages):
        self.msg_type = kind
        self.raw = False
        self.handle = self
        self.messages = list(messages)

    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False

    def take_message(self, *args):
        return (self.messages.pop(0), None) if self.messages else None


def stamp(message, ns):
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(ns, 10**9)
    return message


def pose(ns, frame='map'):
    value = stamp(Odometry(), ns)
    value.header.frame_id = frame
    value.pose.pose.position.x = 10.
    value.pose.pose.orientation.w = 1.
    return value


@pytest.fixture
def detector():
    rclpy.init(args=['--ros-args', '-r', '__node:=rear_lidar_obstacle_node',
                    '--params-file', '/workspace/config/s4_d/perception_rear.yaml'])
    node = SerializedRoofPerceptionNode()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_queued_original_pose_and_imu_complete_existing_pending_cloud(detector):
    node = detector
    assert node.localization_sub.callback_group is node.default_callback_group
    assert node._d_imu_subscription.callback_group is node.default_callback_group
    now = node.get_clock().now().nanoseconds
    source = now - 50_000_000
    imu = stamp(Imu(), source - 1_000_000)
    imu.orientation.w = 1.
    node.localization_sub = Inbox(Odometry, [pose(now - 90_000_000), pose(now - 10_000_000)])
    node._d_imu_subscription = Inbox(String, [String(data=json.dumps(encode(serialize_message(imu))))])
    cloud = stamp(PointCloud2(), source)
    cloud.header.frame_id = 'd_roof_lidar'
    cloud.height = 1
    cloud.point_step = 12
    cloud.fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                    for i, name in enumerate(('x', 'y', 'z'))]
    node._pending_cloud = (cloud, now)
    node.process_pending_cloud()
    assert node._pending_cloud is None
    assert node._frame_stamp_ns == source
    assert node.sensor_status.state == 'READY_EMPTY'
    assert node._attitudes[-1][0] == source - 1_000_000
    assert node.original_inputs_drained == 3


def test_invalid_pose_still_produces_original_localization_fault(detector):
    node = detector
    now = node.get_clock().now().nanoseconds
    node.localization_sub = Inbox(Odometry, [pose(now - 10_000_000, 'invalid')])
    node._d_imu_subscription = Inbox(String, [])
    cloud = stamp(PointCloud2(), now - 100_000_000)
    node._pending_cloud = (cloud, now - 260_000_000)
    node.process_pending_cloud()
    assert node.latest_pose is None
    assert node.sensor_status.state == 'LOCALIZATION_UNAVAILABLE'


def test_source_interpolation_limit_and_backward_pose_checks_remain(detector):
    node = detector
    now = node.get_clock().now().nanoseconds
    node.localization_sub = Inbox(Odometry, [pose(now - 400_000_000), pose(now - 10_000_000)])
    node._d_imu_subscription = Inbox(String, [])
    node.drain_original_inputs()
    assert node._poses.max_gap_ns == 250_000_000
    assert node._poses.sample(now - 200_000_000) is None
    node.localization_callback(pose(now - 20_000_000))
    assert node.pose_stamp_ordered is False


def empty_cloud(ns):
    cloud = stamp(PointCloud2(), ns)
    cloud.header.frame_id = 'd_roof_lidar'
    cloud.height = 1
    cloud.point_step = 12
    cloud.fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                    for i, name in enumerate(('x', 'y', 'z'))]
    return cloud


def test_original_inputs_complete_successor_without_waiting_for_unpairable_head(detector):
    node = detector
    now = node.get_clock().now().nanoseconds
    old_source, new_source = now - 163_000_000, now - 103_000_000
    node.localization_sub = Inbox(Odometry, [pose(now - delta) for delta in
                                           [400_000_000, 106_000_000, 66_000_000]])
    imu = stamp(Imu(), now - 106_000_000)
    imu.orientation.w = 1.
    node._d_imu_subscription = Inbox(String, [String(data=json.dumps(encode(serialize_message(imu))))])
    node._pending_cloud = (empty_cloud(old_source), now - 130_000_000)
    node._next_cloud = (empty_cloud(new_source), now - 90_000_000)
    node.process_pending_cloud()
    assert node._poses.sample(old_source) is None  # 294ms gap is STILL rejected.
    assert node._poses.max_gap_ns == 250_000_000
    assert node._frame_stamp_ns == new_source  # Original source, never receipt time.
    assert node.sensor_status.state == 'READY_EMPTY'
    assert node.original_complete_successor_promotions == 1
    assert node._pending_cloud is None and node._next_cloud is None


def test_incomplete_successor_never_refreshes_original_sensor_clock(detector):
    node = detector
    now = node.get_clock().now().nanoseconds
    node.localization_sub = Inbox(Odometry, [pose(now - delta) for delta in
                                           [400_000_000, 106_000_000, 66_000_000]])
    node._d_imu_subscription = Inbox(String, [])
    pending = (empty_cloud(now - 163_000_000), now - 130_000_000)
    node._pending_cloud = pending
    node._next_cloud = (empty_cloud(now - 103_000_000), now - 90_000_000)
    node.process_pending_cloud()
    assert node.original_complete_successor_promotions == 0
    assert node._pending_cloud is pending
    assert node.sensor_status.state != 'READY_EMPTY'


def test_complete_predecessor_is_not_discarded(detector):
    node = detector
    now = node.get_clock().now().nanoseconds
    node.localization_sub = Inbox(Odometry, [pose(now - 90_000_000), pose(now - 10_000_000)])
    imu = stamp(Imu(), now - 40_000_000)
    imu.orientation.w = 1.
    node._d_imu_subscription = Inbox(String, [String(data=json.dumps(encode(serialize_message(imu))))])
    node._pending_cloud = (empty_cloud(now - 50_000_000), now - 40_000_000)
    node._next_cloud = (empty_cloud(now - 30_000_000), now - 20_000_000)
    node.process_pending_cloud()
    assert node._frame_stamp_ns == now - 50_000_000
    assert node.original_complete_successor_promotions == 0
    assert node._pending_cloud[0].header.stamp.nanosec == (now - 30_000_000) % 10**9


@pytest.mark.parametrize('module,roof', [
    ('serialized_perception', False), ('serialized_roof_perception', True),
    ('throughput_roof_node', True)])
def test_process_entry_import_keeps_main_and_roof_backends_separate(module, roof):
    import subprocess
    import sys
    script = f'''import importlib
from edgenode_perception import lidar_obstacle_node as detector
original = detector.detect_clusters
importlib.import_module('edgenode_dynamic_overtake.{module}')
assert (detector.detect_clusters is original) == {not roof!r}
'''
    subprocess.run([sys.executable, '-c', script], check=True, capture_output=True, text=True)
