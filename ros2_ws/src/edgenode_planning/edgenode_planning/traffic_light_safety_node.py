#!/usr/bin/env python3
"""Independent traffic-light speed ceiling for the preserved ABC stack."""

import json
import math

import rclpy
from geometry_msgs.msg import Quaternion
from morai_ros2_msgs.msg import EgoVehicleStatus
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float32, Float64, String

from .dijkstra_planner import DijkstraPlanner
from .signal_control import SignalControl


def stamp_ns(header):
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def yaw_from_quaternion(q: Quaternion):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def with_link_ranges(planner, route):
    points = []
    ranges = []
    for link_id in route['link_ids']:
        source = planner.links_by_id[link_id]['points']
        first = len(points) - int(bool(points and points[-1] == source[0]))
        for point in source:
            if not points or points[-1] != point:
                points.append(point.copy())
        ranges.append((first, len(points) - 1))
    return dict(route, points=points, link_point_ranges=ranges)


class TrafficLightSafetyNode(Node):
    """Publish only a fail-closed speed cap; never a path or control command."""

    def __init__(self, **node_kwargs):
        super().__init__('traffic_light_safety', **node_kwargs)
        defaults = (
            ('association_file', ''),
            ('mgeo_dir', '/workspace/local_data/kcity_mgeo'),
            ('hdmap_dir', '/workspace/local_data/kcity_hdmap'),
            ('route_start_link_id', 'A219BS010380'),
            ('detections_topic', '/recognition/traffic_light/detections'),
            ('maximum_clear_cap_kmh', 60.0),
            ('input_timeout_sec', 0.5),
        )
        for name, value in defaults:
            self.declare_parameter(name, value)
        # Humble infers [] as BYTE_ARRAY.  The launch supplies a string array,
        # so an untyped empty default terminates the node before publishers are
        # created with InvalidParameterTypeException.
        self.declare_parameter(
            'route_node_ids', Parameter.Type.STRING_ARRAY)

        association = str(self.get_parameter('association_file').value)
        mgeo = str(self.get_parameter('mgeo_dir').value)
        hdmap = str(self.get_parameter('hdmap_dir').value)
        route_nodes = list(self.get_parameter('route_node_ids').value)
        if not association or not route_nodes:
            raise ValueError('traffic-light catalog and route_node_ids are required')
        self.timeout_ns = int(
            float(self.get_parameter('input_timeout_sec').value) * 1e9)
        clear_cap = float(self.get_parameter('maximum_clear_cap_kmh').value)
        if not 0 < self.timeout_ns <= 1_000_000_000 or not 20.0 <= clear_cap <= 60.0:
            raise ValueError('invalid traffic-light freshness or clear cap')

        planner = DijkstraPlanner(mgeo)
        route = planner.plan_route(
            str(self.get_parameter('route_start_link_id').value), route_nodes)
        if route is None:
            raise ValueError('traffic-light route cannot be constructed')
        self.route = with_link_ranges(planner, route)
        self.route_nodes = route_nodes
        self.route_links = set(self.route['link_ids'])
        self.control = SignalControl(
            association, mgeo_dir=mgeo, boundary_dir=hdmap,
            require_lamp_fusion=True,
            reviewed_clear_speed_kmh=clear_cap)
        self.control.normal_road = True

        self.progress = None
        self.progress_received_ns = None
        self.current_link = None
        self.current_link_received_ns = None
        self.map_status = None
        self.map_status_received_ns = None
        self.map_distance = None
        self.heading_diff = None
        self.pose = None
        self.pose_stamp_ns = None
        self.pose_received_ns = None
        self.speed_kmh = None
        self.speed_received_ns = None
        self.local_points = None
        self.local_received_ns = None

        self.cap_pub = self.create_publisher(
            String, '/traffic_light/speed_cap', 10)
        self.state_pub = self.create_publisher(
            String, '/traffic_light/state', 10)
        self.gate_pub = self.create_publisher(
            String, '/planning/traffic_light_gate', 10)
        self.create_subscription(
            String, str(self.get_parameter('detections_topic').value),
            self.on_detection, 1)
        self.create_subscription(
            Float64, '/planning/local_path_progress_m', self.on_progress, 10)
        self.create_subscription(
            String, '/planning/current_link', self.on_current_link, 10)
        self.create_subscription(
            String, '/planning/map_match_status', self.on_map_status, 10)
        self.create_subscription(
            Float32, '/planning/map_match_distance', self.on_map_distance, 10)
        self.create_subscription(
            Float32, '/planning/map_match_heading_diff', self.on_heading_diff, 10)
        self.create_subscription(
            Odometry, '/localization/odometry', self.on_odometry, 10)
        self.create_subscription(
            EgoVehicleStatus, '/ego_vehicle_status', self.on_ego, 10)
        self.create_subscription(Path, '/planning/local_path', self.on_local_path, 10)
        self.create_timer(0.1, self.evaluate)

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def on_detection(self, message):
        self.control.observe_detection(message.data, self.now_ns())

    def on_progress(self, message):
        self.progress = float(message.data)
        self.progress_received_ns = self.now_ns()

    def on_current_link(self, message):
        self.current_link = str(message.data)
        self.current_link_received_ns = self.now_ns()

    def on_map_status(self, message):
        self.map_status = str(message.data)
        self.map_status_received_ns = self.now_ns()

    def on_map_distance(self, message):
        self.map_distance = float(message.data)

    def on_heading_diff(self, message):
        self.heading_diff = float(message.data)

    def on_odometry(self, message):
        p = message.pose.pose.position
        self.pose = (float(p.x), float(p.y),
                     yaw_from_quaternion(message.pose.pose.orientation))
        source = stamp_ns(message.header)
        self.pose_stamp_ns = source if source > 0 else self.now_ns()
        self.pose_received_ns = self.now_ns()

    def on_ego(self, message):
        velocity = message.velocity
        values = (float(velocity.x), float(velocity.y), float(velocity.z))
        if all(math.isfinite(value) for value in values):
            self.speed_kmh = 3.6 * math.sqrt(sum(value * value for value in values))
            self.speed_received_ns = self.now_ns()

    def on_local_path(self, message):
        self.local_points = [
            (float(p.pose.position.x), float(p.pose.position.y))
            for p in message.poses]
        self.local_received_ns = self.now_ns()

    def fresh(self, received, now):
        return received is not None and 0 <= now - received <= self.timeout_ns

    def publish(self, now, cap, state, reason, decision=None):
        payload = {
            'schema': 1,
            'source': 'traffic_light',
            'published_stamp_ns': int(now),
            'active': True,
            'cap_kmh': float(cap),
            'state': state,
            'reason': reason,
        }
        self.cap_pub.publish(String(data=json.dumps(
            payload, separators=(',', ':'), allow_nan=False)))
        details = dict(payload, decision=decision or {})
        encoded = json.dumps(details, separators=(',', ':'), allow_nan=False)
        self.state_pub.publish(String(data=encoded))
        self.gate_pub.publish(String(data=encoded))

    def evaluate(self):
        now = self.now_ns()
        required = (
            self.fresh(self.progress_received_ns, now)
            and self.fresh(self.current_link_received_ns, now)
            and self.fresh(self.map_status_received_ns, now)
            and self.fresh(self.pose_received_ns, now)
            and self.fresh(self.speed_received_ns, now)
            and self.fresh(self.local_received_ns, now)
            and self.map_status == 'MATCHED'
            and self.current_link in self.route_links
            and math.isfinite(self.progress if self.progress is not None else math.nan)
            and math.isfinite(self.speed_kmh if self.speed_kmh is not None else math.nan)
            and math.isfinite(self.map_distance if self.map_distance is not None else math.nan)
            and math.isfinite(self.heading_diff if self.heading_diff is not None else math.nan)
            and self.pose is not None and len(self.local_points or ()) >= 2
        )
        if not required:
            self.publish(now, 0.0, 'HOLD', 'TRAFFIC_INPUT_NOT_READY')
            return
        try:
            decision = self.control.decision(
                route=self.route,
                progress=self.progress,
                speed_kmh=self.speed_kmh,
                speed_stamp=self.pose_stamp_ns,
                now=now,
                heading_diff=self.heading_diff,
                waypoints=self.route_nodes,
                ego_yaw=self.pose[2],
                current_link=self.current_link,
                map_distance=self.map_distance,
                path_verified=True,
                camera_pose=self.pose,
                local_points=self.local_points,
            )
            cap = self.control.limit(200.0, decision)
            self.publish(
                now, cap,
                'HOLD' if decision.get('hold') else 'CLEAR',
                str(decision.get('reason') or 'TRAFFIC_DECISION'), decision)
        except (KeyError, TypeError, ValueError, IndexError) as error:
            self.publish(now, 0.0, 'HOLD',
                         'TRAFFIC_DECISION_ERROR:' + type(error).__name__)


def main(args=None):
    rclpy.init(args=args)
    node = TrafficLightSafetyNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
