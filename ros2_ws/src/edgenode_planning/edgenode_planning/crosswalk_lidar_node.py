#!/usr/bin/env python3
"""Independent speed-only crosswalk safety node over shared LiDAR results."""

import json
import math
import time

import rclpy
from edgenode_behavior_msgs.msg import BehaviorPlan
from morai_ros2_msgs.msg import EgoVehicleStatus
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .crosswalk_lidar_gate import CrosswalkLidarConfig, CrosswalkLidarGate
from .hdmap_surface_marks import load_crosswalk_areas


class CrosswalkLidarNode(Node):
    def __init__(self, **node_kwargs):
        super().__init__('crosswalk_lidar_safety', **node_kwargs)
        defaults = CrosswalkLidarConfig()
        for name, value in (
                ('mgeo_dir', '/workspace/local_data/kcity_mgeo'),
                ('hdmap_dir', '/workspace/local_data/kcity_hdmap'),
                ('lidar_frame_topic', '/perception/lidar_frame'),
                ('selected_plan_topic', '/behavior/selected_plan')):
            self.declare_parameter(name, value)
        for name in defaults.__dataclass_fields__:
            self.declare_parameter(name, getattr(defaults, name))
        config = CrosswalkLidarConfig(**{
            name: self.get_parameter(name).value
            for name in defaults.__dataclass_fields__})
        self.areas, self.map_hashes = load_crosswalk_areas(
            self.get_parameter('mgeo_dir').value,
            self.get_parameter('hdmap_dir').value)
        self.gate = CrosswalkLidarGate(self.areas, config)
        self.path = None
        self.path_received_ns = None
        self.last_plan_valid = False
        self.pose = None
        self.speed_kmh = None
        self.pose_received_ns = None
        self.speed_received_ns = None
        self.last_processing_ms = None
        self.lidar_callback_count = 0
        self.last_lidar_callback_ns = None
        self.speed_pub = self.create_publisher(
            String, '/crosswalk_lidar/speed_cap', 10)
        self.state_pub = self.create_publisher(
            String, '/crosswalk_lidar/state', 10)
        self.diagnostics_pub = self.create_publisher(
            String, '/crosswalk_lidar/diagnostics', 10)
        sensor_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            String, self.get_parameter('lidar_frame_topic').value,
            self.on_lidar, sensor_qos)
        self.create_subscription(
            BehaviorPlan, self.get_parameter('selected_plan_topic').value,
            self.on_plan, 1)
        self.create_subscription(
            Odometry, '/localization/odometry', self.on_pose, sensor_qos)
        self.create_subscription(
            EgoVehicleStatus, '/ego_vehicle_status', self.on_speed, sensor_qos)
        self.create_timer(.1, self.publish)

    def on_plan(self, message):
        now = self.get_clock().now().nanoseconds
        if (not message.valid
                or message.path.header.frame_id.lstrip('/') != 'map'):
            self.last_plan_valid = False
            return
        points = tuple((float(p.pose.position.x), float(p.pose.position.y))
                       for p in message.path.poses)
        if len(points) >= 2 and all(
                math.isfinite(v) for point in points for v in point):
            # A zero target is still a valid geometric path.  Never erase it
            # merely because this module's own cap stopped the vehicle.
            self.path = points
            self.path_received_ns = now
            self.last_plan_valid = True
        else:
            self.last_plan_valid = False

    def on_pose(self, message):
        position = message.pose.pose.position
        values = (float(position.x), float(position.y))
        if (message.header.frame_id.lstrip('/') == 'map'
                and all(map(math.isfinite, values))):
            self.pose = values
            self.pose_received_ns = self.get_clock().now().nanoseconds

    def on_speed(self, message):
        velocity = message.velocity
        values = (float(velocity.x), float(velocity.y), float(velocity.z))
        if all(map(math.isfinite, values)):
            self.speed_kmh = 3.6 * math.sqrt(sum(value * value
                                                 for value in values))
            self.speed_received_ns = self.get_clock().now().nanoseconds

    def on_lidar(self, message):
        started = time.perf_counter()
        now = self.get_clock().now().nanoseconds
        self.lidar_callback_count += 1
        self.last_lidar_callback_ns = now
        try:
            frame = json.loads(message.data)
        except (TypeError, json.JSONDecodeError):
            frame = {}
        self.gate.update(
            frame, self.path or (), self.pose or (),
            self.speed_kmh if self.speed_kmh is not None else math.nan,
            now, pose_received_ns=self.pose_received_ns or -1,
            speed_received_ns=self.speed_received_ns or -1,
            path_received_ns=self.path_received_ns)
        self.last_processing_ms = (time.perf_counter() - started) * 1000.
        self.publish()

    def publish(self):
        now = self.get_clock().now().nanoseconds
        decision = dict(self.gate.stale(now))
        payload = {
            'schema': 1, 'source': 'crosswalk_lidar',
            'published_stamp_ns': now,
            'active': bool(decision['active']),
            'cap_kmh': decision['cap_kmh'],
            'state': decision['state'],
            'reason': decision['reason'],
        }
        self.speed_pub.publish(String(data=json.dumps(
            payload, separators=(',', ':'), allow_nan=False)))
        state = dict(decision, schema=1, published_stamp_ns=now)
        self.state_pub.publish(String(data=json.dumps(
            state, separators=(',', ':'), allow_nan=False)))
        diagnostics = {
            'schema': 1, 'published_stamp_ns': now,
            'processing_ms': self.last_processing_ms,
            'official_crosswalk_area_count': len(self.areas),
            'map_hashes': self.map_hashes,
            'camera_used': False, 'pointcloud_decoded': False,
            'actor_truth_used': False,
            'source_topic': self.get_parameter('lidar_frame_topic').value,
            'lidar_callback_count': self.lidar_callback_count,
            'last_lidar_callback_ns': self.last_lidar_callback_ns,
            'accepted_lidar_source_ns': self.gate.last_source_ns,
            'last_valid_path_received_ns': self.path_received_ns,
            'last_selected_plan_valid': self.last_plan_valid,
            'retained_stop_path': self.gate.latched_path is not None,
        }
        self.diagnostics_pub.publish(String(data=json.dumps(
            diagnostics, separators=(',', ':'), allow_nan=False)))


def main(args=None):
    rclpy.init(args=args)
    node = CrosswalkLidarNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
