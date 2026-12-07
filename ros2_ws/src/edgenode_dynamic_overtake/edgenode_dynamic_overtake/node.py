"""Independent Phase D ROS adapter; BehaviorPlan is its only control output."""

from bisect import bisect_left, bisect_right
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, replace
import json
import math
import time

import numpy as np
import rclpy
from edgenode_behavior_msgs.msg import BehaviorPlan
from edgenode_perception.lidar_obstacle_node import pointcloud_xyz
from edgenode_perception.lidar_obstacles import gravity_ground_heights
from edgenode_perception.pose_history import PoseHistory
from edgenode_planning.avoidance_geometry import swept_body
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.hdmap_boundaries import HDMapBoundaries
from edgenode_planning.lane_geometry import (
    LaneNetwork, PolylineIndex, curvature_at, sample)
from edgenode_planning.sensor_readiness import READY, SensorReadiness, footprint_digest
from edgenode_planning.surveyed_road_artifact import load_artifact
from edgenode_static_avoidance.reference_path import (
    ReferenceLanePair, reference_slice, resolve_route_index)
from geometry_msgs.msg import PoseStamped
from morai_ros2_msgs.msg import EgoVehicleStatus
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy)
from sensor_msgs.msg import Imu, PointCloud2
from shapely.geometry import Polygon
from std_msgs.msg import Float32, Float64, String

from .coverage import RaySupport
from .candidate_worker import (
    build_maneuver as build_candidate_maneuver,
    initialize as initialize_candidate_worker,
    obstacle_wkb,
    static_geometry_snapshot,
)
from .fixed_path_work import control_local_path
from .planner import DynamicManeuver, DynamicOvertakePlanner, materialize_reference_pair


NORMAL = 'phase_a_normal'
STATIC = 'phase_b_static'
DYNAMIC = 'phase_d_dynamic'


def route_nodes_from_diagnostics(payload, known_nodes):
    """Read A's existing route metadata without changing Phase A."""
    try:
        value = json.loads(payload)
        nodes = value['remaining_waypoints']
    except (KeyError, TypeError, ValueError, json.JSONDecodeError):
        return None
    if (
        not isinstance(nodes, list) or not nodes
        or any(not isinstance(node, str) or node not in known_nodes
               for node in nodes)
    ):
        return None
    return tuple(nodes)


def candidate_evaluation_due(previous_source_ns, source_ns, period_s):
    return (
        previous_source_ns is None
        or source_ns - previous_source_ns >= int(period_s * 1e9))


def nearest_source_record(records, source_ns, tolerance_ns):
    """Pair a delayed derived frame with its nearest retained raw source."""
    if (
        type(source_ns) is not int or source_ns <= 0
        or type(tolerance_ns) is not int or tolerance_ns < 0
        or not records
    ):
        return None
    stamp = min(records, key=lambda value: abs(value - source_ns))
    if abs(stamp - source_ns) > tolerance_ns:
        return None
    return stamp, records[stamp]


@dataclass
class DynamicEpisode:
    lead_id: int
    tracker_session_id: str
    generation: int
    maneuver: DynamicManeuver | None = None
    previous_pose: tuple | None = None
    last_attempt_source_ns: int | None = None
    candidate_search_cursor: int = 0


def newest_motion_pair(
    pose_history, speed_history, ros_now_ns, steady_now_ns,
    timeout_ns, sync_ns, aligned_pose_stamp_ns,
):
    for stamp_ns, speed_kmh, received_ns in reversed(speed_history):
        if (
            not -50_000_000 <= ros_now_ns - stamp_ns <= timeout_ns
            or not 0 <= steady_now_ns - received_ns <= timeout_ns
            or abs(stamp_ns - aligned_pose_stamp_ns) > sync_ns
        ):
            continue
        alignment = pose_history.sample(stamp_ns)
        if alignment is not None:
            return alignment['pose'], speed_kmh, stamp_ns
    return None


class DynamicOvertakeNode(Node):
    """Follow and overtake MOVING C tracks without inheriting A or B."""

    def __init__(self):
        super().__init__('dynamic_overtake_node')
        defaults = {
            'mgeo_dir': '/workspace/local_data/kcity_mgeo',
            'boundary_dir': '/workspace/local_data/kcity_hdmap',
            'surveyed_road_file': '',
            'surveyed_road_sha256': '',
            'route_start_link_id': '',
            'candidate_topic': '/behavior/dynamic/plan',
            'planning_period_sec': 0.1,
            'input_timeout_sec': 0.6,
            'source_sync_tolerance_sec': 0.2,
            'reference_horizon_m': 180.0,
            'control_enabled': False,
            'morai_unmarked_junction_experiment': True,
            'tracking_topic': '/dynamic_tracking/tracks',
            'rear_tracking_topic': '/dynamic_overtake/rear_tracks',
            'rear_frame_topic': '/perception/rear_lidar_frame',
            'rear_lidar_topic': '/lidar_rear/points',
            'rear_expected_frame': 'd_roof_lidar',
            'rear_sensor_offset_x_m': 0.431,
            'rear_sensor_offset_y_m': 0.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.declare_parameter('route_node_ids', Parameter.Type.STRING_ARRAY)
        timeout = float(self.get_parameter('input_timeout_sec').value)
        sync = float(self.get_parameter('source_sync_tolerance_sec').value)
        period = float(self.get_parameter('planning_period_sec').value)
        if (
            not all(math.isfinite(value) and value > 0.0
                    for value in (timeout, sync, period))
            or timeout > 0.6 or sync > 0.2 or period > 0.2
        ):
            raise ValueError('D timing exceeds the preserved source contracts')
        self.timeout_ns = int(timeout * 1e9)
        self.sync_ns = int(sync * 1e9)
        self.reference_horizon_m = float(
            self.get_parameter('reference_horizon_m').value)
        self.control_enabled = bool(
            self.get_parameter('control_enabled').value)
        self.rear_expected_frame = str(
            self.get_parameter('rear_expected_frame').value)
        self.rear_offset_x = float(
            self.get_parameter('rear_sensor_offset_x_m').value)
        self.rear_offset_y = float(
            self.get_parameter('rear_sensor_offset_y_m').value)

        self.planner = DynamicOvertakePlanner()
        self.map = DijkstraPlanner(self.get_parameter('mgeo_dir').value)
        route_start = self.get_parameter('route_start_link_id').value
        route_nodes = tuple(self.get_parameter('route_node_ids').value)
        route = self.map.plan_route(route_start, list(route_nodes))
        if route is None:
            raise ValueError('Phase D saved route is unavailable')
        self.route = route
        self.route_node_ids = route_nodes
        self.route_key = (route_start, route_nodes)
        self.network = LaneNetwork(
            self.map,
            require_explicit_permission=False,
            morai_unmarked_junction_experiment=bool(
                self.get_parameter(
                    'morai_unmarked_junction_experiment').value))
        self.network.boundaries = HDMapBoundaries(
            self.get_parameter('boundary_dir').value,
            self.get_parameter('mgeo_dir').value)
        self.network.road_corridor = (
            self.network.boundaries.road_surface_corridor(self.network))
        self.road = load_artifact(
            self.get_parameter('surveyed_road_file').value,
            self.get_parameter('surveyed_road_sha256').value,
            self.network)
        self.network.road_corridor = self.road

        self.sensor = SensorReadiness(timeout, timeout, 0.05)
        self.pose_history = PoseHistory(max_gap_sec=sync)
        self.speed_history = deque(maxlen=64)
        self.pose = None
        self.pose_stamp_ns = None
        self.pose_received_ns = None
        self.speed_kmh = None
        self.speed_stamp_ns = None
        self.motion_pose = None
        self.motion_speed_kmh = None
        self.motion_stamp_ns = None
        self.global_path = None
        self.global_path_revision = 0
        self.lane_pair_cache = None
        self.progress_m = None
        self.progress_received_ns = None
        self.nominal_speed_kmh = None
        self.nominal_received_ns = None
        self.current_link = ''
        self.link_received_ns = None
        self.map_matched = False
        self.map_status_received_ns = None
        self.common_motion_allowed = False
        self.authority_received_ns = None
        self.selected_module = NORMAL

        self.main_frames = {}
        self.tracking = None
        self.tracking_received_ns = None
        self.rear_frames = {}
        self.rear_tracking = None
        self.rear_tracking_received_ns = None
        self.rear_pending = deque(maxlen=4)
        self.attitudes = deque(maxlen=200)
        self.rear_ray = None
        self.rear_ray_source_ns = None
        self.rear_ray_pose = None
        self.rear_ray_received_ns = None
        self.rear_ray_history = {}

        self.episode = None
        self.generation = 0
        self.output_active = False
        self.last_diag = {'reason': 'D_STARTUP'}
        self.plan_times_ms = deque(maxlen=256)
        self.last_candidate_work_ms = {}
        self.candidate_outcomes = deque(maxlen=20)
        self.candidate_geometry = static_geometry_snapshot(
            self.road, self.network.boundaries)
        self.candidate_executor = ThreadPoolExecutor(
            max_workers=1, thread_name_prefix='phase_d_candidate')
        # Startup is drive-disabled.  Pay the one-time WKB reconstruction here
        # so a live source frame never includes worker initialization latency.
        self.candidate_executor.submit(
            initialize_candidate_worker, self.candidate_geometry,
            self.planner.config, self.planner.body).result()
        self.candidate_future = None
        self.candidate_context = None

        best_effort = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        transient = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.plan_pub = self.create_publisher(
            BehaviorPlan, self.get_parameter('candidate_topic').value, 10)
        self.shadow_pub = self.create_publisher(
            String, '/dynamic_overtake/shadow', 1)
        self.create_subscription(
            String, '/perception/lidar_frame', self._main_frame, best_effort)
        self.create_subscription(
            String, self.get_parameter('tracking_topic').value,
            self._tracking, 1)
        self.create_subscription(
            String, self.get_parameter('rear_frame_topic').value,
            self._rear_frame, best_effort)
        self.create_subscription(
            String, self.get_parameter('rear_tracking_topic').value,
            self._rear_tracking, 1)
        self.create_subscription(
            PointCloud2, self.get_parameter('rear_lidar_topic').value,
            self._rear_cloud, best_effort)
        self.create_subscription(Imu, '/Imu', self._imu, best_effort)
        self.create_subscription(
            Odometry, '/localization/odometry', self._localization, 10)
        self.create_subscription(
            EgoVehicleStatus, '/ego_vehicle_status', self._ego_status, 10)
        self.create_subscription(
            Path, '/planning/global_path', self._global_path, 1)
        self.create_subscription(
            Float64, '/planning/local_path_progress_m', self._progress, 10)
        self.create_subscription(
            Float32, '/planning/recommended_speed', self._nominal_speed, 10)
        self.create_subscription(
            String, '/planning/current_link', self._current_link, 10)
        self.create_subscription(
            String, '/planning/map_match_status', self._map_status, 10)
        self.create_subscription(
            String, '/planning/diagnostics', self._diagnostics, 10)
        self.create_subscription(
            BehaviorPlan, '/behavior/normal/plan', self._normal_plan, 10)
        self.create_subscription(
            String, '/behavior/selected_module', self._selection, transient)
        self.create_timer(period, self._plan_cycle)
        self.create_timer(1.0, self._publish_shadow)
        self.get_logger().info(
            'Independent Phase D ready; control_enabled='
            + str(self.control_enabled).lower())

    def _now_ns(self):
        return self.get_clock().now().nanoseconds

    @staticmethod
    def _stamp_ns(header):
        return header.stamp.sec * 10**9 + header.stamp.nanosec

    def _selection(self, message):
        try:
            selected = json.loads(message.data).get('selected_module')
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        if selected in (NORMAL, STATIC, DYNAMIC):
            self.selected_module = selected

    def _normal_plan(self, message):
        if (
            message.module_id != NORMAL
            or not message.valid
            or message.header.frame_id.lstrip('/') != 'map'
        ):
            return
        self.common_motion_allowed = not bool(message.common_stop)
        self.authority_received_ns = time.monotonic_ns()
        if message.common_stop:
            self.episode = None
            self.output_active = False

    def _global_path(self, message):
        if message.header.frame_id.lstrip('/') != 'map':
            return
        points = tuple((
            float(row.pose.position.x), float(row.pose.position.y),
            float(row.pose.position.z)) for row in message.poses)
        if len(points) >= 2 and all(
                math.isfinite(value) for point in points for value in point):
            if points != self.global_path:
                self.global_path_revision += 1
                self.lane_pair_cache = None
            self.global_path = points

    def _localization(self, message):
        position = message.pose.pose.position
        q = message.pose.pose.orientation
        stamp = self._stamp_ns(message.header)
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if (
            message.header.frame_id.lstrip('/') != 'map'
            or stamp <= 0
            or self.pose_stamp_ns is not None and stamp <= self.pose_stamp_ns
            or not all(math.isfinite(value) for value in (
                position.x, position.y, q.x, q.y, q.z, q.w))
            or not math.isclose(norm, 1.0, abs_tol=1e-3)
        ):
            return
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (float(position.x), float(position.y), yaw)
        self.pose_stamp_ns = stamp
        self.pose_received_ns = time.monotonic_ns()
        self.pose_history.add(stamp, self.pose)
        self._process_rear_clouds()

    def _ego_status(self, message):
        stamp = self._stamp_ns(message.header)
        velocity = message.velocity
        values = (velocity.x, velocity.y, velocity.z)
        if (
            stamp <= 0
            or self.speed_stamp_ns is not None and stamp <= self.speed_stamp_ns
            or not all(math.isfinite(value) for value in values)
        ):
            return
        self.speed_kmh = 3.6 * math.sqrt(sum(float(value) ** 2 for value in values))
        self.speed_stamp_ns = stamp
        received = time.monotonic_ns()
        self.speed_history.append((stamp, self.speed_kmh, received))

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
            self._refresh_route()

    def _map_status(self, message):
        self.map_matched = message.data == 'MATCHED'
        self.map_status_received_ns = time.monotonic_ns()

    def _diagnostics(self, message):
        nodes = route_nodes_from_diagnostics(
            message.data, self.map.nodes_by_id)
        if nodes is None:
            return
        self.route_node_ids = nodes
        self._refresh_route()

    def _refresh_route(self):
        # A already publishes its remaining waypoint contract. Recompute only
        # the independent D map view; never alter A and never replace the map
        # basis of a maneuver that already owns control.
        if self.episode is not None or not self.current_link:
            return
        key = (self.current_link, self.route_node_ids)
        if key == self.route_key:
            return
        route = self.map.plan_route(
            self.current_link, list(self.route_node_ids))
        if route is not None:
            self.route = route
            self.route_key = key
            self.lane_pair_cache = None

    def _main_frame(self, message):
        now_ns = self._now_ns()
        self.sensor.frame(message.data, now_ns)
        try:
            frame = json.loads(message.data)
            status = frame['status']
            identity = (status['source_stamp_ns'], status['obstacle_digest'])
            self.main_frames[identity] = frame
            self._trim(self.main_frames)
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            return

    def _tracking(self, message):
        value = self._tracking_payload(message.data)
        if value is not None:
            self.tracking = value
            self.tracking_received_ns = time.monotonic_ns()

    def _rear_frame(self, message):
        try:
            frame = json.loads(message.data)
            status = frame['status']
            source = status['source_stamp_ns']
            points = frame['points']
            digest = status['obstacle_digest']
            if (
                frame['schema_version'] != 1
                or frame['frame_id'] != 'map'
                or status['state'] not in READY
                or type(source) is not int or source <= 0
                or footprint_digest('map', source, points) != digest
            ):
                return
            self.rear_frames[(source, digest)] = frame
            self._trim(self.rear_frames)
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            return

    def _rear_tracking(self, message):
        value = self._tracking_payload(message.data)
        if value is not None:
            self.rear_tracking = value
            self.rear_tracking_received_ns = time.monotonic_ns()

    def _tracking_payload(self, payload):
        try:
            if len(payload) > 1048576:
                return None
            value = json.loads(payload)
            source = value['source_stamp_ns']
            if (
                value['schema_version'] != 1
                or value['mode'] != 'C_LIDAR_TRACKING_ONLY'
                or value['ready'] is not True
                or value['reason']
                or type(source) is not int or source <= 0
                or not isinstance(value['source_obstacle_digest'], str)
                or not isinstance(value.get('tracker_session_id'), str)
                or not isinstance(value['tracks'], list)
            ):
                return None
            return value
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            return None

    @staticmethod
    def _trim(records):
        while len(records) > 16:
            del records[min(records, key=lambda identity: identity[0])]

    def _imu(self, message):
        q = message.orientation
        stamp = self._stamp_ns(message.header)
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if (
            stamp <= 0 or not math.isfinite(norm) or norm < 1e-12
            or message.orientation_covariance[0] == -1
            or self.attitudes and stamp <= self.attitudes[-1][0]
        ):
            return
        x, y, z, w = (value / norm for value in (q.x, q.y, q.z, q.w))
        roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
        self.attitudes.append((stamp, roll, pitch))
        self._process_rear_clouds()

    def _rear_cloud(self, message):
        stamp = self._stamp_ns(message.header)
        if (
            message.header.frame_id != self.rear_expected_frame
            or stamp <= 0
            or self.rear_ray_source_ns is not None and stamp <= self.rear_ray_source_ns
        ):
            return
        self.rear_pending.append((stamp, message, time.monotonic_ns()))
        self._process_rear_clouds()

    def _process_rear_clouds(self):
        if not self.rear_pending:
            return
        now_ns = self._now_ns()
        retained = deque(maxlen=self.rear_pending.maxlen)
        candidates = []
        attitudes = list(self.attitudes)
        for stamp, message, received in self.rear_pending:
            if not -50_000_000 <= now_ns - stamp <= self.timeout_ns:
                continue
            alignment = self.pose_history.sample(stamp)
            attitude = (
                min(attitudes, key=lambda row: abs(row[0] - stamp))
                if attitudes else None)
            if (
                alignment is None or attitude is None
                or abs(attitude[0] - stamp) > 50_000_000
            ):
                retained.append((stamp, message, received))
                continue
            candidates.append((stamp, message, received, alignment, attitude))
        self.rear_pending = retained
        if not candidates:
            return
        stamp, message, received, alignment, attitude = max(
            candidates, key=lambda row: row[0])
        try:
            xyz = gravity_ground_heights(
                pointcloud_xyz(message), attitude[1], attitude[2])
            xyz = xyz[
                np.isfinite(xyz).all(axis=1)
                & (xyz[:, 0] <= 0.0)
                & (xyz[:, 2] <= -0.4)]
            ray = RaySupport(xyz, stamp)
        except (TypeError, ValueError, RuntimeError, OverflowError):
            return
        self.rear_ray = ray
        self.rear_ray_source_ns = stamp
        self.rear_ray_pose = alignment['pose']
        self.rear_ray_received_ns = received
        self.rear_ray_history[stamp] = {
            'ray': ray, 'pose': alignment['pose'], 'received_ns': received}
        while len(self.rear_ray_history) > 16:
            del self.rear_ray_history[min(self.rear_ray_history)]
        self.rear_pending = deque(
            (row for row in self.rear_pending if row[0] > stamp),
            maxlen=self.rear_pending.maxlen)

    def _motion_ready(self, now_ns):
        steady = time.monotonic_ns()
        if (
            self.pose is None or self.speed_kmh is None
            or self.nominal_speed_kmh is None
            or not self.common_motion_allowed
            or self.authority_received_ns is None
            or not 0 <= steady - self.authority_received_ns <= self.timeout_ns
            or self.pose_received_ns is None
            or not 0 <= steady - self.pose_received_ns <= self.timeout_ns
            or self.sensor.reason(now_ns)
            or self.sensor.matched is None
        ):
            return False
        status = self.sensor.matched[0]
        aligned_pose_stamp_ns = status.get('alignment', {}).get(
            'pose_source_stamp_ns')
        if (
            type(aligned_pose_stamp_ns) is not int
            or aligned_pose_stamp_ns <= 0
            or abs(aligned_pose_stamp_ns - status['source_stamp_ns']) > self.sync_ns
        ):
            return False
        motion = newest_motion_pair(
            self.pose_history, self.speed_history, now_ns, steady,
            self.timeout_ns, self.sync_ns, aligned_pose_stamp_ns)
        if motion is None:
            return False
        self.motion_pose, self.motion_speed_kmh, self.motion_stamp_ns = motion
        return True

    def _acquisition_ready(self, now_ns):
        steady = time.monotonic_ns()
        committed = self._committed_maneuver()
        receipts = [
            self.link_received_ns, self.map_status_received_ns,
            self.tracking_received_ns]
        if committed is None:
            receipts.extend((
                self.progress_received_ns, self.nominal_received_ns))
        return (
            self._motion_ready(now_ns)
            and (committed is not None or (
                self.global_path is not None and self.progress_m is not None))
            and bool(self.current_link) and self.map_matched
            and all(receipt is not None and 0 <= steady - receipt <= self.timeout_ns
                    for receipt in receipts)
            and self._main_transaction(now_ns) is not None)

    def _committed_maneuver(self):
        episode = self.episode
        return None if episode is None else episode.maneuver

    def _acquisition_context(self, now_ns):
        """Expose only stale-input identity and age on the existing shadow."""
        steady = time.monotonic_ns()

        def receipt_age(receipt):
            if receipt is None:
                return None
            return round((steady - receipt) / 1e9, 3)

        def source_age(stamp):
            if type(stamp) is not int:
                return None
            return round((now_ns - stamp) / 1e9, 3)

        matched = self.sensor.matched[0] if self.sensor.matched else None
        tracking_source = (
            self.tracking.get('source_stamp_ns')
            if isinstance(self.tracking, dict) else None)
        return {
            'common_motion_allowed': self.common_motion_allowed,
            'committed_maneuver': self._committed_maneuver() is not None,
            'global_path': self.global_path is not None,
            'progress': self.progress_m is not None,
            'current_link': bool(self.current_link),
            'map_matched': self.map_matched,
            'sensor_reason': self.sensor.reason(now_ns),
            'main_transaction': self._main_transaction(now_ns) is not None,
            'receipt_age_s': {
                'authority': receipt_age(self.authority_received_ns),
                'pose': receipt_age(self.pose_received_ns),
                'progress': receipt_age(self.progress_received_ns),
                'nominal': receipt_age(self.nominal_received_ns),
                'link': receipt_age(self.link_received_ns),
                'map': receipt_age(self.map_status_received_ns),
                'tracking': receipt_age(self.tracking_received_ns),
            },
            'source_age_s': {
                'matched': source_age(
                    matched.get('source_stamp_ns')
                    if isinstance(matched, dict) else None),
                'tracking': source_age(tracking_source),
                'motion': source_age(self.motion_stamp_ns),
            },
        }

    def _main_transaction(self, now_ns):
        if self.sensor.matched is None or self.tracking is None:
            return None
        status = self.sensor.matched[0]
        identity = (status['source_stamp_ns'], status['obstacle_digest'])
        frame = self.main_frames.get(identity)
        value = self.tracking
        if (
            frame is None
            or value.get('source_stamp_ns') != identity[0]
            or value.get('source_obstacle_digest') != identity[1]
            or not -50_000_000 <= now_ns - identity[0] <= self.timeout_ns
        ):
            return None
        return frame, value

    def _rear_transaction(self, now_ns):
        if self.rear_tracking is None:
            return None
        value = self.rear_tracking
        identity = (
            value.get('source_stamp_ns'), value.get('source_obstacle_digest'))
        frame = self.rear_frames.get(identity)
        if (
            frame is None or type(identity[0]) is not int
            or not -50_000_000 <= now_ns - identity[0] <= self.timeout_ns
        ):
            return None
        return frame, value

    def _reference_path(self):
        return tuple(reference_slice(
            self.global_path, self.progress_m,
            self.progress_m + self.reference_horizon_m))

    def _lane_pairs(self, reference):
        route_index = resolve_route_index(
            self.route, self.map, self.current_link, self.progress_m)
        if route_index is None:
            return {}
        if len(reference) < 2:
            return {}
        key = (
            self.route_key, self.global_path_revision, self.current_link)
        cached = self.lane_pair_cache
        if cached is not None and cached['key'] == key:
            pairs = cached['pairs']
            first = next(iter(pairs.values()), None)
            if first is not None:
                station = first.original_index.project(self.motion_pose[:2])
                row = sample(
                    first.original, station, first.original_index.lengths)
                if (
                    row is not None
                    and 0.0 <= station
                    and first.original_index.lengths[-1] - station >= 120.0
                    and math.dist(row[0][:2], self.motion_pose[:2]) <= 3.0
                ):
                    return pairs
        pairs = {}
        for side in ('left', 'right'):
            native = self.network.pair(
                self.current_link, side, self.route['link_ids'],
                route_link_index=route_index)
            if native is None or not self.road.authorizes(native.ids, side):
                continue
            try:
                live_pair = ReferenceLanePair(reference, native)
                if live_pair.length <= 60.0:
                    continue
                pairs[side] = materialize_reference_pair(live_pair)
            except ValueError:
                continue
        if pairs:
            self.lane_pair_cache = {'key': key, 'pairs': pairs}
        return pairs

    @staticmethod
    def _frame_obstacles(frame, tracking):
        points = frame['points']
        pieces = []
        for start in range(0, len(points), 8):
            shape = Polygon(points[start:start + 8]).convex_hull
            if shape.geom_type != 'Polygon' or shape.is_empty or not shape.is_valid:
                raise ValueError('invalid raw collision polygon')
            pieces.append(shape)
        objects = {}
        used = set()
        for row in frame['objects']:
            membership = tuple(sorted(row['footprint_indices']))
            if (
                not membership or any(
                    type(index) is not int or index < 0
                    or index >= len(pieces) or index in used
                    for index in membership)
            ):
                raise ValueError('invalid raw object membership')
            used.update(membership)
            objects[membership] = tuple(pieces[index] for index in membership)
        if used != set(range(len(pieces))):
            raise ValueError('incomplete raw collision membership')
        moving_memberships = set()
        source = tracking['source_stamp_ns']
        for track in tracking['tracks']:
            if (
                track.get('motion') == 'MOVING'
                and track.get('missed') is False
                and track.get('observed_ns') == source
                and track.get('state_source_ns') == source
            ):
                for key in track.get('source_object_keys', ()):
                    moving_memberships.add(tuple(key))
        raw = tuple(pieces)
        fixed = tuple(
            shape for membership, shapes in objects.items()
            if membership not in moving_memberships for shape in shapes)
        return raw, fixed

    def _rear_evidence(self, now_ns):
        transaction = self._rear_transaction(now_ns)
        tracking_source = (
            transaction[1]['source_stamp_ns'] if transaction is not None else None)
        pairing = nearest_source_record(
            self.rear_ray_history, tracking_source, self.sync_ns)
        source_ns, record = pairing if pairing is not None else (None, None)
        return {
            'ray': None if record is None else record['ray'],
            'source_ns': source_ns,
            'ego_source_pose': None if record is None else record['pose'],
            'offset_x_m': self.rear_offset_x,
            'offset_y_m': self.rear_offset_y,
            'tracking_ready': transaction is not None and record is not None,
            'tracking_source_ns': tracking_source,
            'road': self.road,
        }

    def _rear_tracks(self, now_ns):
        transaction = self._rear_transaction(now_ns)
        if transaction is None:
            return []
        return [dict(track, _view='rear') for track in transaction[1]['tracks']]

    def _plan_cycle(self):
        started = time.perf_counter_ns()
        try:
            self._plan()
        finally:
            self.plan_times_ms.append(
                (time.perf_counter_ns() - started) / 1e6)

    def _plan(self):
        work_started = time.perf_counter_ns()
        now_ns = self._now_ns()
        self._refresh_route()
        if not self._acquisition_ready(now_ns):
            self.last_diag = {
                'reason': 'D_INPUT_NOT_CURRENT',
                'input': self._acquisition_context(now_ns),
            }
            if self.output_active:
                self._publish_invalid('D_INPUT_NOT_CURRENT')
            return
        transaction = self._main_transaction(now_ns)
        frame, tracking = transaction
        try:
            raw_obstacles, fixed_obstacles = self._frame_obstacles(frame, tracking)
        except (KeyError, TypeError, ValueError):
            self.last_diag = {'reason': 'D_INVALID_RAW_COLLISION_FRAME'}
            if self.output_active:
                self._publish_invalid('D_INVALID_RAW_COLLISION_FRAME')
            return
        frame_done = time.perf_counter_ns()
        committed = self._committed_maneuver()
        reference = (
            committed.pair.original
            if committed is not None else self._reference_path())
        if len(reference) < 2:
            self.last_diag = {'reason': 'D_REFERENCE_UNAVAILABLE'}
            if self.output_active:
                self._publish_invalid('D_REFERENCE_UNAVAILABLE')
            return
        reference_done = time.perf_counter_ns()
        main_tracks = [
            self._with_map_lane_evidence(dict(track, _view='main'))
            for track in tracking['tracks']]
        rear_tracks = [
            self._with_map_lane_evidence(track)
            for track in self._rear_tracks(now_ns)]
        all_tracks = main_tracks + rear_tracks
        lead, lead_debug = self.planner.select_lead(
            reference, self.motion_pose, self.motion_speed_kmh,
            main_tracks, now_ns=now_ns,
            source_ns=tracking['source_stamp_ns'])
        lead_done = time.perf_counter_ns()
        if self.selected_module == STATIC and self.episode is None:
            self.last_diag = {
                'reason': 'D_STATIC_MODULE_OWNS_CONTROL', 'lead': lead_debug}
            return

        if self.episode is not None:
            # A's route-local progress is path-specific and may legitimately
            # become unavailable while Ego occupies the adjacent lane.  The
            # committed D geometry is immutable and validates from current
            # source-time pose, traffic, raw solids and map boundaries, so it
            # neither needs nor may be replaced by a newly matched A pair.
            pairs = {} if committed is not None else self._lane_pairs(reference)
            self._continue_episode(
                now_ns, reference, pairs, tracking, all_tracks,
                raw_obstacles, fixed_obstacles, lead, lead_debug)
            return

        if lead is None:
            self.last_diag = {'reason': 'D_NO_MOVING_LEAD', 'lead': lead_debug}
            return
        pairs = self._lane_pairs(reference)
        pairs_done = time.perf_counter_ns()
        self.last_candidate_work_ms = {
            'frame': round((frame_done - work_started) / 1e6, 3),
            'reference': round(
                (reference_done - frame_done) / 1e6, 3),
            'lead': round((lead_done - reference_done) / 1e6, 3),
            'pairs': round((pairs_done - lead_done) / 1e6, 3),
            'candidate': 0.0,
            'total': round((pairs_done - work_started) / 1e6, 3),
        }
        if (not self.control_enabled
                or self.selected_module not in (NORMAL, DYNAMIC)):
            self.last_diag = {
                'reason': 'D_SHADOW_FOLLOW',
                'control_enabled': self.control_enabled,
                'lead': self._lead_summary(lead),
                'rear_sensor_source_ns': self.rear_ray_source_ns,
                'work_ms': self.last_candidate_work_ms,
            }
            return
        self.generation += 1
        self.episode = DynamicEpisode(
            lead_id=int(lead.track['id']),
            tracker_session_id=tracking['tracker_session_id'],
            generation=self.generation,
            maneuver=None,
            previous_pose=self.motion_pose,
            last_attempt_source_ns=None,
            candidate_search_cursor=0)
        self._start_candidate_work(
            now_ns, pairs, self._current_curvature(
                reference, self.motion_pose), lead, tracking, all_tracks,
            raw_obstacles, fixed_obstacles, rear_tracks)
        self.last_diag = {
            'reason': 'D_CANDIDATE_PENDING_SAFE_FOLLOW',
            'lead': self._lead_summary(lead),
            'rear_sensor_source_ns': self.rear_ray_source_ns,
            'work_ms': self.last_candidate_work_ms,
        }
        self._publish_follow(reference, lead, pairs)

    def _with_map_lane_evidence(self, track):
        result = dict(track)
        lane = track.get('lane')
        source_ns = track.get('state_source_ns')
        observed_ns = track.get('observed_ns')
        footprints = track.get('footprints')
        if (
            not isinstance(lane, dict)
            or not isinstance(lane.get('link_id'), str)
            or type(source_ns) is not int or observed_ns != source_ns
            or track.get('missed') is not False
            or not footprints
        ):
            return result
        link_id = lane['link_id']
        link = self.map.links_by_id.get(link_id)
        points = None if link is None else link.get('points')
        center = track.get('center_xy')
        width = track.get('vehicle_width_model_m')
        if (
            not points or len(points) < 2
            or not isinstance(center, (list, tuple)) or len(center) != 2
            or not isinstance(width, (int, float)) or isinstance(width, bool)
            or not math.isfinite(width) or width <= 0.0
        ):
            return result
        try:
            index = PolylineIndex(points)

            def lateral_distance(point):
                station = max(0.0, min(
                    index.lengths[-1], index.project(point)))
                reference = sample(points, station)[0]
                return math.dist(point[:2], reference[:2])

            center_distance = lateral_distance(center)
            surface_distance = max(
                lateral_distance(point)
                for piece in footprints for point in piece)
        except (TypeError, ValueError, OverflowError):
            return result
        if (
            center_distance > 2.2
            or surface_distance > 2.2 + width / 2.0 + 0.35
        ):
            return result
        result['d_map_lane_evidence'] = {
            'evidence': 'CURRENT_SOURCE_FOOTPRINT_MGEO_LINK',
            'source_stamp_ns': source_ns,
            'link_id': link_id,
            'center_distance_m': center_distance,
            'surface_distance_m': surface_distance,
            'lane_points': points,
            'c_lane_membership_flag_used': False,
        }
        return result

    def _start_candidate_work(
        self, now_ns, pairs, curvature, lead, tracking, all_tracks,
        raw_obstacles, fixed_obstacles, rear_tracks,
    ):
        episode = self.episode
        if (
            episode is None or episode.maneuver is not None
            or self.candidate_future is not None
        ):
            return False
        source_ns = tracking['source_stamp_ns']
        episode.last_attempt_source_ns = source_ns
        if not pairs:
            self._record_candidate_outcome(source_ns, {
                'reason': 'D_LANE_OR_SPEED_PROFILE_UNAVAILABLE'})
            return False
        rear_evidence = dict(self._rear_evidence(now_ns))
        rear_evidence.pop('road', None)
        args = (
            dict(pairs), tuple(self.motion_pose), float(curvature),
            float(self.motion_speed_kmh), lead, tuple(all_tracks),
            obstacle_wkb(raw_obstacles), obstacle_wkb(fixed_obstacles),
            rear_evidence, tuple(rear_tracks),
        )
        kwargs = {
            'now_ns': now_ns,
            'source_ns': source_ns,
            'tracker_session_id': tracking['tracker_session_id'],
            'search_cursor': episode.candidate_search_cursor,
        }
        self.candidate_context = {
            'generation': episode.generation,
            'lead_id': episode.lead_id,
            'tracker_session_id': tracking['tracker_session_id'],
            'source_ns': source_ns,
        }
        self.candidate_future = self.candidate_executor.submit(
            build_candidate_maneuver, self.candidate_geometry,
            self.planner.config, self.planner.body, args, kwargs)
        return True

    def _take_candidate_work(
        self, now_ns, tracking, all_tracks, raw_obstacles,
        fixed_obstacles, lead,
    ):
        future = self.candidate_future
        if future is None or not future.done():
            return None, {'reason': 'D_CANDIDATE_PENDING'}
        context = self.candidate_context
        self.candidate_future = None
        self.candidate_context = None
        try:
            (candidate, debug), elapsed_ms = future.result()
        except (KeyError, TypeError, ValueError, OverflowError) as error:
            return None, {
                'reason': 'D_CANDIDATE_WORK_FAILED',
                'error': type(error).__name__,
            }
        self.last_candidate_work_ms = dict(self.last_candidate_work_ms)
        worker_ms = round(elapsed_ms, 3)
        self.last_candidate_work_ms['candidate_worker'] = worker_ms
        debug = dict(debug)
        debug['candidate_worker_ms'] = worker_ms
        episode = self.episode
        if (
            not isinstance(context, dict) or episode is None
            or context.get('generation') != episode.generation
            or context.get('lead_id') != episode.lead_id
            or context.get('tracker_session_id') != episode.tracker_session_id
        ):
            return None, {'reason': 'D_CANDIDATE_EPISODE_CHANGED'}
        episode.candidate_search_cursor = int(debug.get(
            'next_search_cursor', episode.candidate_search_cursor))
        source_ns = context.get('source_ns')
        source_current = (
            type(source_ns) is int
            and -50_000_000 <= now_ns - source_ns <= self.timeout_ns
            and tracking.get('tracker_session_id') == episode.tracker_session_id
            and tracking.get('source_stamp_ns', 0) >= source_ns
            and lead is not None
            and lead.track.get('id') == episode.lead_id
        )
        if not source_current:
            stale = dict(debug)
            stale['reason'] = 'D_CANDIDATE_RESULT_STALE'
            stale['source_contract'] = {
                'result_source_age_s': (
                    None if type(source_ns) is not int
                    else round((now_ns - source_ns) / 1e9, 6)),
                'source_is_int': type(source_ns) is int,
                'within_timeout': (
                    type(source_ns) is int
                    and -50_000_000 <= now_ns - source_ns
                    <= self.timeout_ns),
                'tracker_session_matches': (
                    tracking.get('tracker_session_id')
                    == episode.tracker_session_id),
                'latest_source_not_older': (
                    type(source_ns) is int
                    and tracking.get('source_stamp_ns', 0) >= source_ns),
                'lead_present': lead is not None,
                'lead_id_matches': (
                    lead is not None
                    and lead.track.get('id') == episode.lead_id),
            }
            self._record_candidate_outcome(source_ns, stale)
            return None, stale
        if candidate is None:
            # The cached pair is a forward window, not a fixed map route.  A
            # low-speed admission can legitimately need more longitudinal
            # room than remains in an older window.  Re-materialize the same
            # A/MGeo correspondence at the current progress before the next
            # evaluation; do not change the Quintic geometry or its required
            # return/tail distance.
            if any(
                check.get('reason') == 'D_RETURN_SPACE_UNPROVEN'
                for check in debug.get('checks', ())
                if isinstance(check, dict)
            ):
                self.lane_pair_cache = None
            self._record_candidate_outcome(source_ns, debug)
            return None, debug
        live = self.planner.validate_live(
            candidate, self.motion_pose, self.motion_speed_kmh,
            all_tracks, raw_obstacles, fixed_obstacles, self.road,
            self.network.boundaries.swept_reason,
            now_ns=now_ns, source_ns=tracking['source_stamp_ns'])
        if not live['ready']:
            rejected = dict(debug)
            rejected['reason'] = 'D_CANDIDATE_LIVE_' + live['reason']
            self._record_candidate_outcome(source_ns, rejected)
            return None, rejected
        self._record_candidate_outcome(source_ns, debug)
        return candidate, debug

    def _continue_episode(
        self, now_ns, reference, pairs, tracking, all_tracks,
        raw_obstacles, fixed_obstacles, selected_lead, lead_debug,
    ):
        episode = self.episode
        if tracking['tracker_session_id'] != episode.tracker_session_id:
            self.last_diag = {'reason': 'D_TRACKER_SESSION_CHANGED'}
            self._publish_invalid('D_TRACKER_SESSION_CHANGED')
            return
        target = next((
            row for row in tracking['tracks']
            if row.get('id') == episode.lead_id
            and row.get('motion') == 'MOVING'
            and row.get('usable') is True
            and row.get('missed') is False), None)
        if target is None:
            self.last_diag = {'reason': 'D_LEAD_TRACK_UNAVAILABLE'}
            self._publish_invalid('D_LEAD_TRACK_UNAVAILABLE')
            return
        if not self._body_clear(
                episode.previous_pose or self.motion_pose, self.motion_pose,
                raw_obstacles):
            self.last_diag = {'reason': 'D_MEASURED_BODY_OR_BOUNDARY_RISK'}
            self._publish_invalid('D_MEASURED_BODY_OR_BOUNDARY_RISK')
            return
        episode.previous_pose = self.motion_pose

        if episode.maneuver is None:
            lead = (
                selected_lead if selected_lead is not None
                and selected_lead.track.get('id') == episode.lead_id
                else None)
            if lead is None:
                self.last_diag = {
                    'reason': 'D_LEAD_NO_LONGER_PATH_BLOCKING',
                    'lead': lead_debug}
                self._publish_handoff('D_FOLLOW_COMPLETE')
                self.episode = None
                return
            candidate, candidate_debug = self._take_candidate_work(
                now_ns, tracking, all_tracks, raw_obstacles,
                fixed_obstacles, lead)
            if candidate is not None:
                episode.maneuver = candidate
            if (
                episode.maneuver is None
                and self.candidate_future is None
                and candidate_evaluation_due(
                    episode.last_attempt_source_ns,
                    tracking['source_stamp_ns'],
                    self.planner.config.candidate_evaluation_period_s)
            ):
                curvature = self._current_curvature(reference, self.motion_pose)
                started = self._start_candidate_work(
                    now_ns, pairs, curvature, lead, tracking, all_tracks,
                    raw_obstacles, fixed_obstacles,
                    self._rear_tracks(now_ns))
                if started:
                    candidate_debug = {'reason': 'D_CANDIDATE_STARTED'}
            self.last_diag = {
                'reason': (
                    'D_MANEUVER_ADOPTED' if episode.maneuver is not None
                    else 'D_SAFE_FOLLOW'),
                'lead': self._lead_summary(lead),
                'candidate': self._compact_candidate(candidate_debug),
            }
            if episode.maneuver is not None:
                self._publish_maneuver(episode.maneuver, self.motion_pose)
            else:
                self._publish_follow(reference, lead, pairs)
            return

        maneuver_plan = episode.maneuver
        phase = self.planner.phase(maneuver_plan, self.motion_pose)
        station = maneuver_plan.pair.original_index.project(self.motion_pose[:2])
        return_proof = None
        if (
            phase == 'DYNAMIC_PASS'
            and station >= maneuver_plan.geometry['return_start_s'] - 3.0
        ):
            return_proof = self.planner.return_ready(
                maneuver_plan, self.motion_pose, target, now_ns)
            if not return_proof['proven']:
                extended = self.planner.extend_maneuver(
                    maneuver_plan, raw_obstacles, fixed_obstacles,
                    self.road, self.network.boundaries.swept_reason)
                if extended is None:
                    self.last_diag = {
                        'reason': 'D_RETURN_GAP_AND_EXTENSION_UNPROVEN',
                        'return': return_proof}
                    self._publish_invalid('D_RETURN_GAP_UNPROVEN')
                    return
                episode.maneuver = maneuver_plan = extended
                phase = self.planner.phase(maneuver_plan, self.motion_pose)
        live = self.planner.validate_live(
            maneuver_plan, self.motion_pose, self.motion_speed_kmh,
            all_tracks, raw_obstacles, fixed_obstacles, self.road,
            self.network.boundaries.swept_reason,
            now_ns=now_ns, source_ns=tracking['source_stamp_ns'])
        if not live['ready']:
            self.last_diag = {'reason': live['reason'], 'live': live}
            self._publish_invalid(live['reason'])
            return
        complete, handoff = self.planner.handoff_ready(
            maneuver_plan, self.motion_pose)
        if complete:
            self.last_diag = {'reason': 'D_OVERTAKE_COMPLETE', 'handoff': handoff}
            self._publish_handoff('D_OVERTAKE_COMPLETE')
            self.episode = None
            return
        self.last_diag = {
            'reason': phase,
            'lead_id': episode.lead_id,
            'station_m': station,
            'return': return_proof,
            'live_minimum_gap_m': live.get('timed', {}).get('minimum_gap_m'),
        }
        self._publish_maneuver(maneuver_plan, self.motion_pose)

    def _candidate(
        self, now_ns, pairs, curvature, lead, tracking, all_tracks,
        raw_obstacles, fixed_obstacles, rear_tracks, *, search_cursor=0,
    ):
        if not pairs:
            return None, {'reason': 'D_LANE_OR_SPEED_PROFILE_UNAVAILABLE'}
        return self.planner.build_maneuver(
            pairs, self.motion_pose, curvature, self.motion_speed_kmh,
            lead, all_tracks, raw_obstacles, fixed_obstacles,
            self.road, self.network.boundaries.swept_reason,
            self._rear_evidence(now_ns), rear_tracks,
            now_ns=now_ns, source_ns=tracking['source_stamp_ns'],
            tracker_session_id=tracking['tracker_session_id'],
            search_cursor=search_cursor)

    @staticmethod
    def _current_curvature(reference, pose):
        from edgenode_planning.lane_geometry import PolylineIndex
        index = PolylineIndex(reference)
        station = max(0.0, min(index.lengths[-1], index.project(pose[:2])))
        return curvature_at(reference, station)

    def _body_clear(self, first, second, obstacles):
        obstacle_solid = swept_body(
            self.planner.body, first, second,
            margin=self.planner.config.obstacle_margin_m)
        map_solid = swept_body(
            self.planner.body, first, second,
            margin=self.planner.config.tracking_margin_m)
        shape = Polygon(obstacle_solid)
        return (
            self.road.covers(map_solid)
            and not self.network.boundaries.swept_reason(map_solid)
            and not any(shape.intersects(obstacle) for obstacle in obstacles))

    def _publish_follow(self, reference, lead, pairs=None):
        try:
            points = control_local_path(
                tuple(reference), self.motion_pose,
                self.planner.config.control_horizon_m)
        except ValueError:
            self._publish_invalid('D_FOLLOW_PATH_UNAVAILABLE')
            return
        desired = self.planner.config.desired_speed_kmh
        target = self.planner.preparation_follow_speed_kmh(
            lead, desired, pairs or {}, self.motion_pose)
        self._publish_active(
            points, target, 'DYNAMIC_FOLLOW', self.episode.generation)

    def _publish_maneuver(self, maneuver_plan, pose):
        try:
            points = control_local_path(
                maneuver_plan.geometry['points'], pose,
                self.planner.config.control_horizon_m)
        except ValueError:
            self._publish_invalid('D_CONTROL_PATH_UNAVAILABLE')
            return
        phase = self.planner.phase(maneuver_plan, pose)
        target = (
            self.planner.config.entry_speed_kmh
            if phase in ('DYNAMIC_APPROACH', 'DYNAMIC_ENTRY')
            else self.planner.config.desired_speed_kmh)
        self._publish_active(
            points, target, phase, self.episode.generation)

    def _publish_active(self, points, target_speed_kmh, reason, generation):
        message = self._message(generation)
        message.active = True
        message.valid = True
        message.common_stop = False
        message.handoff_ready = False
        for point in points:
            row = PoseStamped()
            row.header = message.header
            row.pose.position.x = float(point[0])
            row.pose.position.y = float(point[1])
            row.pose.position.z = float(point[2]) if len(point) > 2 else 0.0
            row.pose.orientation.w = 1.0
            message.path.poses.append(row)
        message.target_speed_kmh = float(max(0.0, target_speed_kmh))
        message.target_error = 0.0
        message.control_state = 'DYNAMIC_OVERTAKE'
        message.reason = reason
        self.plan_pub.publish(message)
        self.output_active = True

    def _publish_handoff(self, reason):
        generation = self.episode.generation if self.episode is not None else self.generation
        message = self._message(generation)
        message.active = False
        message.valid = True
        message.common_stop = False
        message.handoff_ready = True
        message.target_speed_kmh = 0.0
        message.target_error = 0.0
        message.control_state = 'NORMAL'
        message.reason = reason
        self.plan_pub.publish(message)
        self.output_active = False

    def _publish_invalid(self, reason):
        if not self.output_active:
            return
        generation = self.episode.generation if self.episode is not None else self.generation
        message = self._message(generation)
        message.active = False
        message.valid = False
        message.common_stop = False
        message.handoff_ready = False
        message.target_speed_kmh = 0.0
        message.target_error = 0.0
        message.control_state = 'DYNAMIC_OVERTAKE'
        message.reason = reason
        self.plan_pub.publish(message)
        self.output_active = False

    def _message(self, generation):
        message = BehaviorPlan()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.module_id = DYNAMIC
        message.generation = generation
        message.path = Path()
        message.path.header = message.header
        return message

    def _publish_shadow(self):
        timings = sorted(self.plan_times_ms)
        timing = {
            'samples': len(timings),
            'last_ms': round(self.plan_times_ms[-1], 3) if timings else None,
            'p99_ms': (
                round(timings[max(0, math.ceil(0.99 * len(timings)) - 1)], 3)
                if timings else None),
            'max_ms': round(timings[-1], 3) if timings else None,
        }
        payload = dict(
            mode='D_INDEPENDENT_SHADOW_OR_CONTROL',
            control_enabled=self.control_enabled,
            selected_module=self.selected_module,
            episode_active=self.episode is not None,
            new_hold_wait_lease_recovery=False,
            actor_api_used=False,
            raw_collision_solids_removed=False,
            rear_empty_object_list_is_free_space=False,
            planning_timing=timing,
            last_candidate_work_ms=self.last_candidate_work_ms,
            recent_candidate_outcomes=list(self.candidate_outcomes),
            diagnostic=self.last_diag)
        try:
            self.shadow_pub.publish(String(data=json.dumps(
                payload, allow_nan=False, separators=(',', ':'))))
        except (TypeError, ValueError, OverflowError):
            self.shadow_pub.publish(String(data=json.dumps({
                'mode': 'D_INDEPENDENT_SHADOW_OR_CONTROL',
                'control_enabled': self.control_enabled,
                'reason': 'D_DIAGNOSTIC_SERIALIZATION_FAILED'})))

    @staticmethod
    def _lead_summary(lead):
        return {
            'id': lead.track['id'], 'gap_m': lead.gap_m,
            'forward_speed_mps': lead.forward_speed_mps,
            'relative_speed_mps': lead.relative_speed_mps,
            'ttc_s': None if not math.isfinite(lead.ttc_s) else lead.ttc_s,
            'lateral_m': lead.lateral_m,
        }

    def _record_candidate_outcome(self, source_ns, value):
        if not isinstance(value, dict) or value.get('reason') == 'D_NOT_REEVALUATED':
            return
        compact = self._compact_candidate(value)
        compact['source_stamp_ns'] = source_ns
        self.candidate_outcomes.append(compact)

    def destroy_node(self):
        if self.candidate_future is not None:
            self.candidate_future.cancel()
        self.candidate_executor.shutdown(wait=True, cancel_futures=True)
        return super().destroy_node()

    @staticmethod
    def _compact_candidate(value):
        if not isinstance(value, dict):
            return value
        checks = []
        for row in value.get('checks', ()):
            compact = {
                key: item for key, item in row.items()
                if key in ('side', 'clearance_offset_m', 'reason')}
            parallel = row.get('parallel')
            if isinstance(parallel, dict):
                compact['parallel'] = {
                    key: parallel.get(key) for key in (
                        'minimum_gap_m', 'required_gap_m',
                        'selection_required_gap_m', 'source_age_s')}
            rear = row.get('rear')
            if isinstance(rear, dict):
                compact['rear'] = {
                    key: rear.get(key) for key in (
                        'proven', 'reason', 'rear_distance_m',
                        'targets', 'supported', 'source_age_s',
                        'tracking_age_s', 'source_delta_s',
                        'failed_distance_m', 'failed_station_m',
                        'failed_center_xy', 'native_length_m',
                        'native_ego_station_m', 'entry_distance_m',
                        'entry_duration_s', 'initial_speed_kmh',
                        'planned_entry_speed_kmh',
                        'acceleration_time_penalty_s')}
            timed = row.get('timed')
            if isinstance(timed, dict):
                compact['timed'] = {
                    key: timed.get(key) for key in (
                        'ready', 'reason', 'track', 'time_s', 'gap_m',
                        'horizon_s', 'minimum_gap_m', 'source_age_s')}
            path_safety = row.get('path_safety')
            if isinstance(path_safety, dict):
                compact['path_safety'] = {
                    key: path_safety.get(key) for key in (
                        'ready', 'reason', 'boundary_reason',
                        'segment_index', 'segment_xy',
                        'maximum_curvature_1pm',
                        'lateral_acceleration_mps2')}
            checks.append(compact)
        return {
            'reason': value.get('reason'), 'checks': checks,
            'search_cursor': value.get('search_cursor'),
            'next_search_cursor': value.get('next_search_cursor'),
            'candidate_opportunity_count': value.get(
                'candidate_opportunity_count'),
            'ready_candidate_count': value.get('ready_candidate_count'),
        }


def main(args=None):
    rclpy.init(args=args)
    node = DynamicOvertakeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
