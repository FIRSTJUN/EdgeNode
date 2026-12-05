"""Independent Phase B ROS adapter; it never publishes a vehicle command."""
from dataclasses import dataclass
from bisect import bisect_left, bisect_right
import math
import time

import rclpy
from edgenode_behavior_msgs.msg import BehaviorPlan
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.hdmap_boundaries import HDMapBoundaries
from edgenode_planning.lane_geometry import LaneNetwork
from edgenode_planning.route_resume import link_index_at_progress
from edgenode_planning.sensor_readiness import SensorReadiness
from edgenode_planning.surveyed_road_artifact import load_artifact
from geometry_msgs.msg import PoseStamped
from morai_ros2_msgs.msg import EgoVehicleStatus
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.parameter import Parameter
from shapely.geometry import Polygon
from std_msgs.msg import Float32, Float64, String

from .planner import StaticAvoidancePathGenerator
from .reference_path import ReferenceLanePair, reference_slice


@dataclass(frozen=True)
class ActivePlan:
    plan: object
    pair: object
    generation: int


class StaticAvoidanceNode(Node):
    """Publish a retained positive-speed candidate, or publish no command."""

    def __init__(self):
        super().__init__('static_avoidance_node')
        defaults = {
            'mgeo_dir': '/workspace/local_data/kcity_mgeo',
            'boundary_dir': '/workspace/local_data/kcity_hdmap',
            'surveyed_road_file': '',
            'surveyed_road_sha256': '',
            'route_start_link_id': '',
            'candidate_topic': '/behavior/static/candidate',
            'planning_period_sec': 0.1,
            'input_timeout_sec': 0.6,
            'source_sync_tolerance_sec': 0.2,
            'reference_horizon_m': 180.0,
            'control_path_horizon_m': 80.0,
            'completion_margin_m': 1.0,
            'morai_unmarked_junction_experiment': True,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.declare_parameter('route_node_ids', Parameter.Type.STRING_ARRAY)

        timeout = float(self.get_parameter('input_timeout_sec').value)
        sync = float(self.get_parameter('source_sync_tolerance_sec').value)
        period = float(self.get_parameter('planning_period_sec').value)
        if not all(math.isfinite(value) and value > 0.0 for value in (timeout, sync, period)):
            raise ValueError('positive finite B timing parameters required')
        if period > 0.2 or sync > 0.2 or timeout > 0.6:
            raise ValueError('B timing parameters exceed the preserved contracts')
        self._timeout_ns = int(timeout * 1e9)
        self._sync_ns = int(sync * 1e9)
        self._reference_horizon_m = float(
            self.get_parameter('reference_horizon_m').value)
        self._control_horizon_m = float(
            self.get_parameter('control_path_horizon_m').value)
        self._completion_margin_m = float(
            self.get_parameter('completion_margin_m').value)
        if not all(math.isfinite(value) and value > 0.0 for value in (
            self._reference_horizon_m,
            self._control_horizon_m,
            self._completion_margin_m,
        )):
            raise ValueError('positive finite B distance parameters required')

        self.generator = StaticAvoidancePathGenerator()
        self.map = DijkstraPlanner(self.get_parameter('mgeo_dir').value)
        route_nodes = list(self.get_parameter('route_node_ids').value)
        route = self.map.plan_route(
            self.get_parameter('route_start_link_id').value, route_nodes)
        if route is None:
            raise ValueError('Phase B saved route is unavailable')
        self.network = LaneNetwork(
            self.map,
            require_explicit_permission=False,
            morai_unmarked_junction_experiment=bool(
                self.get_parameter('morai_unmarked_junction_experiment').value),
        )
        self.network.boundaries = HDMapBoundaries(
            self.get_parameter('boundary_dir').value,
            self.get_parameter('mgeo_dir').value,
        )
        self.network.road_corridor = self.network.boundaries.road_surface_corridor(
            self.network)
        self.road = load_artifact(
            self.get_parameter('surveyed_road_file').value,
            self.get_parameter('surveyed_road_sha256').value,
            self.network,
        )
        self.network.road_corridor = self.road
        self.route = route
        self.reference_points = None

        self.sensor = SensorReadiness(timeout, timeout, 0.05)
        self.pose = None
        self.pose_stamp_ns = None
        self.pose_received_ns = None
        self.speed_kmh = None
        self.speed_stamp_ns = None
        self.speed_received_ns = None
        self.progress_m = None
        self.progress_received_ns = None
        self.nominal_speed_kmh = None
        self.nominal_received_ns = None
        self.current_link = ''
        self.link_received_ns = None
        self.map_matched = False
        self.map_status_received_ns = None
        self.active = None
        self.generation = 0
        self._output_active = False

        self.publisher = self.create_publisher(
            BehaviorPlan, self.get_parameter('candidate_topic').value, 10)
        self.create_subscription(
            String, '/perception/lidar_frame', self._sensor_frame, 1)
        self.global_path_sub = self.create_subscription(
            Path, '/planning/global_path', self._global_path, 1)
        self.create_subscription(
            Odometry, '/localization/odometry', self._localization, 10)
        self.create_subscription(
            EgoVehicleStatus, '/ego_vehicle_status', self._ego_status, 10)
        self.create_subscription(
            Float64, '/planning/local_path_progress_m', self._progress, 10)
        self.create_subscription(
            Float32, '/planning/recommended_speed', self._nominal_speed, 10)
        self.create_subscription(
            String, '/planning/current_link', self._current_link, 10)
        self.create_subscription(
            String, '/planning/map_match_status', self._map_status, 10)
        self.create_timer(period, self._plan)
        self.get_logger().info(
            'Independent Phase B candidate generator ready; control output is not connected')

    def _now_ns(self):
        return self.get_clock().now().nanoseconds

    @staticmethod
    def _stamp_ns(header):
        return header.stamp.sec * 10**9 + header.stamp.nanosec

    def _sensor_frame(self, message):
        self.sensor.frame(message.data, self._now_ns())

    def _global_path(self, message):
        if self.reference_points is not None or message.header.frame_id.lstrip('/') != 'map':
            return
        points = tuple((
            float(pose.pose.position.x),
            float(pose.pose.position.y),
            float(pose.pose.position.z),
        ) for pose in message.poses)
        if len(points) < 2 or not all(
            math.isfinite(value) for point in points for value in point
        ):
            return
        self.reference_points = points
        subscription = self.global_path_sub
        self.global_path_sub = None
        self.destroy_subscription(subscription)

    def _localization(self, message):
        position = message.pose.pose.position
        q = message.pose.pose.orientation
        stamp = self._stamp_ns(message.header)
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if (
            message.header.frame_id.lstrip('/') != 'map'
            or stamp <= 0
            or not all(math.isfinite(value) for value in (
                position.x, position.y, q.x, q.y, q.z, q.w,
            ))
            or not math.isclose(norm, 1.0, abs_tol=1e-3)
            or self.pose_stamp_ns is not None and stamp <= self.pose_stamp_ns
        ):
            return
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        self.pose = (float(position.x), float(position.y), yaw)
        self.pose_stamp_ns = stamp
        self.pose_received_ns = time.monotonic_ns()

    def _ego_status(self, message):
        velocity = message.velocity
        stamp = self._stamp_ns(message.header)
        values = (velocity.x, velocity.y, velocity.z)
        if stamp <= 0 or not all(math.isfinite(value) for value in values):
            return
        self.speed_kmh = 3.6 * math.sqrt(sum(float(value) ** 2 for value in values))
        self.speed_stamp_ns = stamp
        self.speed_received_ns = time.monotonic_ns()

    def _progress(self, message):
        if math.isfinite(message.data) and message.data >= 0.0:
            self.progress_m = float(message.data)
            self.progress_received_ns = time.monotonic_ns()

    def _nominal_speed(self, message):
        if math.isfinite(message.data) and message.data > 0.0:
            self.nominal_speed_kmh = float(message.data)
            self.nominal_received_ns = time.monotonic_ns()

    def _current_link(self, message):
        if message.data in self.map.links_by_id:
            self.current_link = message.data
            self.link_received_ns = time.monotonic_ns()

    def _map_status(self, message):
        self.map_matched = message.data == 'MATCHED'
        self.map_status_received_ns = time.monotonic_ns()

    def _motion_inputs_ready(self, now_ns):
        steady = time.monotonic_ns()
        if (
            self.pose is None
            or self.speed_kmh is None
            or self.nominal_speed_kmh is None
            or any(receipt is None or not 0 <= steady - receipt <= self._timeout_ns
                   for receipt in (self.pose_received_ns, self.speed_received_ns))
            or self.sensor.reason(now_ns)
        ):
            return False
        status = self.sensor.matched[0]
        return (
            -50_000_000 <= now_ns - self.pose_stamp_ns <= self._timeout_ns
            and -50_000_000 <= now_ns - self.speed_stamp_ns <= self._timeout_ns
            and abs(self.pose_stamp_ns - status['source_stamp_ns']) <= self._sync_ns
            and abs(self.speed_stamp_ns - self.pose_stamp_ns) <= self._sync_ns
        )

    def _acquisition_inputs_ready(self, now_ns):
        steady = time.monotonic_ns()
        receipts = (
            self.progress_received_ns, self.nominal_received_ns,
            self.link_received_ns, self.map_status_received_ns,
        )
        return (
            self._motion_inputs_ready(now_ns)
            and self.reference_points is not None
            and self.progress_m is not None
            and bool(self.current_link)
            and self.map_matched
            and all(receipt is not None and 0 <= steady - receipt <= self._timeout_ns
                    for receipt in receipts)
        )

    def _obstacles(self):
        result = []
        for group in self.sensor.groups():
            shape = Polygon(group).convex_hull
            if shape.geom_type != 'Polygon' or shape.is_empty or not shape.is_valid:
                return None
            result.append(shape)
        return tuple(result)

    def _lane_pairs(self):
        route_index = link_index_at_progress(
            self.route, self.map, self.current_link, self.progress_m)
        if route_index is None:
            return {}
        reference = reference_slice(
            self.reference_points, self.progress_m,
            self.progress_m + self._reference_horizon_m)
        if len(reference) < 2:
            return {}
        candidates = []
        for side in ('left', 'right'):
            native = self.network.pair(
                self.current_link, side, self.route['link_ids'],
                route_link_index=route_index)
            if native is None or not self.road.authorizes(native.ids, side):
                continue
            try:
                pair = ReferenceLanePair(reference, native)
            except ValueError:
                continue
            if pair.length > self.generator.config.minimum_transition_m * 2.0:
                candidates.append((side, pair))
        candidates.sort(key=lambda item: item[1].length, reverse=True)
        return dict(candidates)

    def _plan(self):
        now_ns = self._now_ns()
        ready = (
            self._motion_inputs_ready(now_ns)
            if self.active is not None
            else self._acquisition_inputs_ready(now_ns)
        )
        if not ready:
            self._publish_inactive('INPUT_NOT_CURRENT')
            return
        obstacles = self._obstacles()
        if obstacles is None:
            self._publish_inactive('INVALID_FOOTPRINT_FRAME')
            return

        if self.active is not None:
            station = self.active.pair.original_index.project(self.pose[:2])
            finish = (
                self.active.plan.profile.return_end_m
                + self._completion_margin_m
            )
            if station >= finish:
                self.active = None
                self._publish_inactive('STATIC_AVOIDANCE_COMPLETE')
                return
            if not self.generator.remaining_path_clear(
                self.active.plan, station, obstacles):
                self.active = None
                self._publish_inactive('RETAINED_PATH_OCCUPIED')
                return
            target = self.generator.target_speed(
                self.active.plan, station, self.nominal_speed_kmh)
            if target is None or target <= 0.0:
                self._publish_inactive('POSITIVE_SPEED_UNAVAILABLE')
                return
            self._publish_active(self.active, station, target)
            return

        if not obstacles:
            return
        lane_pairs = self._lane_pairs()
        if not lane_pairs:
            return
        ego_station = next(iter(lane_pairs.values())).original_index.project(self.pose[:2])
        plan = self.generator.plan(
            lane_pairs, ego_station, self.speed_kmh, obstacles,
            self.road, self.nominal_speed_kmh,
            boundary_reason=self.network.boundaries.swept_reason)
        if plan is None:
            return
        self.generation += 1
        self.active = ActivePlan(plan, lane_pairs[plan.side], self.generation)
        station = self.active.pair.original_index.project(self.pose[:2])
        target = self.generator.target_speed(plan, station, self.nominal_speed_kmh)
        if target is None or target <= 0.0:
            self.active = None
            return
        self._publish_active(self.active, station, target)

    @staticmethod
    def _phase(plan, station):
        profile = plan.profile
        if station < profile.entry_start_m:
            return 'STATIC_APPROACH'
        if station < profile.entry_end_m:
            return 'STATIC_SHIFT_OUT'
        if station <= profile.return_start_m:
            return 'STATIC_PASS'
        return 'STATIC_RETURN'

    def _publish_active(self, active, station, target_speed_kmh):
        message = BehaviorPlan()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.module_id = 'phase_b_static'
        message.generation = active.generation
        message.active = True
        message.valid = True
        message.path = Path()
        message.path.header = message.header
        start = max(
            0, bisect_left(active.plan.stations_m, station - 2.0) - 1)
        end = bisect_right(
            active.plan.stations_m, station + self._control_horizon_m)
        points = active.plan.points[start:max(start + 2, end)]
        for point in points:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = float(point[0])
            pose.pose.position.y = float(point[1])
            pose.pose.position.z = float(point[2]) if len(point) > 2 else 0.0
            pose.pose.orientation.w = 1.0
            message.path.poses.append(pose)
        message.target_speed_kmh = float(target_speed_kmh)
        message.target_error = 0.0
        message.control_state = 'STATIC_AVOIDANCE'
        message.reason = self._phase(active.plan, station)
        self.publisher.publish(message)
        self._output_active = True

    def _publish_inactive(self, reason):
        if not self._output_active:
            return
        message = BehaviorPlan()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.module_id = 'phase_b_static'
        message.generation = self.generation
        message.active = False
        message.valid = False
        message.control_state = 'NORMAL'
        message.reason = reason
        self.publisher.publish(message)
        self._output_active = False


def main(args=None):
    rclpy.init(args=args)
    node = StaticAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
