"""Independent Phase B ROS adapter; it never publishes a vehicle command."""
from dataclasses import dataclass
from bisect import bisect_left, bisect_right
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
import json
import math
import multiprocessing
import os
import time

import rclpy
from edgenode_behavior_msgs.msg import BehaviorPlan
from edgenode_planning.avoidance_geometry import swept_body
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.hdmap_boundaries import HDMapBoundaries
from edgenode_planning.lane_geometry import LaneNetwork
from edgenode_planning.sensor_readiness import SensorReadiness, footprint_digest
from edgenode_planning.surveyed_road_artifact import load_artifact
from geometry_msgs.msg import PoseStamped
from morai_ros2_msgs.msg import EgoVehicleStatus
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from shapely.geometry import GeometryCollection, Polygon
from std_msgs.msg import Float32, Float64, String

from edgenode_perception.lidar_obstacle_node import pointcloud_xyz
from edgenode_perception.pose_history import PoseHistory

from .high_body_obstacles import HighBodyObstacleDetector
from .dynamic_static_selection import ExactStaticTargetSelector, MovingEvidence
from .planner import StaticAvoidancePathGenerator, StaticAvoidancePlan
from .reference_path import (
    ReferenceLanePair, adjacent_lattice_paths, live_route_links, reference_slice,
    resolve_route_index)


_CANDIDATE_WORKER_GENERATOR = None
_CANDIDATE_WORKER_ROAD = None
_CANDIDATE_WORKER_BOUNDARIES = None


def _initialize_candidate_worker(
        generator, road, boundaries, nice_increment=0):
    global _CANDIDATE_WORKER_GENERATOR
    global _CANDIDATE_WORKER_ROAD
    global _CANDIDATE_WORKER_BOUNDARIES
    if nice_increment:
        os.nice(nice_increment)
    _CANDIDATE_WORKER_GENERATOR = generator
    _CANDIDATE_WORKER_ROAD = road
    _CANDIDATE_WORKER_BOUNDARIES = boundaries


def _candidate_worker_ready():
    return all(value is not None for value in (
        _CANDIDATE_WORKER_GENERATOR,
        _CANDIDATE_WORKER_ROAD,
        _CANDIDATE_WORKER_BOUNDARIES,
    ))


def _plan_candidate_worker(
    lane_pairs, ego_station, ego_speed_kmh, obstacles,
    nominal_speed_kmh, target_obstacles,
):
    if not _candidate_worker_ready():
        raise RuntimeError('candidate worker is not initialized')
    return _CANDIDATE_WORKER_GENERATOR.plan_candidates(
        lane_pairs, ego_station, ego_speed_kmh,
        obstacles, _CANDIDATE_WORKER_ROAD, nominal_speed_kmh,
        boundary_reason=_CANDIDATE_WORKER_BOUNDARIES.swept_reason,
        target_obstacles=target_obstacles,
    )


@dataclass(frozen=True)
class ActivePlan:
    plan: object
    pair: object
    generation: int
    target_identity: object | None
    alternatives: tuple = ()
    exact_return: bool = False


@dataclass(frozen=True)
class PreparedPlan:
    plan: object
    pair: object
    target_identity: object
    target_snapshot: object
    alternatives: tuple = ()


def newest_motion_pair(
    pose_history, speed_history, ros_now_ns, steady_now_ns,
    timeout_ns, sync_ns, aligned_pose_stamp_ns,
):
    """Return the newest complete source-time pair across unordered DDS topics."""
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


class StaticAvoidanceNode(Node):
    _PREPARED_ENTRY_TRACKING_LIMIT_M = 0.15
    _PREPARED_SPEED_TOLERANCE_KMH = 1.0

    """Publish a retained positive-speed candidate, or publish no command."""

    def __init__(self):
        super().__init__('static_avoidance_node')
        defaults = {
            'mgeo_dir': '/workspace/local_data/kcity_mgeo',
            'boundary_dir': '/workspace/local_data/kcity_hdmap',
            'surveyed_road_file': '',
            'surveyed_road_sha256': '',
            'route_start_link_id': '',
            'candidate_topic': '/behavior/static/plan',
            'planning_period_sec': 0.1,
            'input_timeout_sec': 0.6,
            'source_sync_tolerance_sec': 0.2,
            'reference_horizon_m': 180.0,
            'control_path_horizon_m': 80.0,
            'completion_margin_m': 1.0,
            'handoff_lateral_tolerance_m': 0.35,
            'handoff_heading_tolerance_rad': 0.12217304763960307,
            'handoff_clear_horizon_m': 20.0,
            'morai_unmarked_junction_experiment': True,
            'dynamic_classification_enabled': False,
            'dynamic_tracking_topic': '/dynamic_tracking/tracks',
            'dynamic_tracking_frame_topic': '/phase_bc/lidar_frame',
            'high_body_observation_topic': '/perception/high_body_frame',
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
        self._dynamic_classification_enabled = bool(
            self.get_parameter('dynamic_classification_enabled').value)
        dynamic_tracking_topic = str(
            self.get_parameter('dynamic_tracking_topic').value)
        if self._dynamic_classification_enabled and not dynamic_tracking_topic:
            raise ValueError('dynamic tracking topic required in ABC mode')
        self._dynamic_selector = (
            ExactStaticTargetSelector(self._timeout_ns, self._sync_ns)
            if self._dynamic_classification_enabled else None)
        tracking_frame_topic = str(
            self.get_parameter('dynamic_tracking_frame_topic').value)
        if self._dynamic_classification_enabled and not tracking_frame_topic:
            raise ValueError('dynamic tracking frame topic required in ABC mode')
        self._reference_horizon_m = float(
            self.get_parameter('reference_horizon_m').value)
        self._control_horizon_m = float(
            self.get_parameter('control_path_horizon_m').value)
        self._completion_margin_m = float(
            self.get_parameter('completion_margin_m').value)
        self._handoff_lateral_tolerance_m = float(
            self.get_parameter('handoff_lateral_tolerance_m').value)
        self._handoff_heading_tolerance_rad = float(
            self.get_parameter('handoff_heading_tolerance_rad').value)
        self._handoff_clear_horizon_m = float(
            self.get_parameter('handoff_clear_horizon_m').value)
        if not all(math.isfinite(value) and value > 0.0 for value in (
            self._reference_horizon_m,
            self._control_horizon_m,
            self._completion_margin_m,
            self._handoff_lateral_tolerance_m,
            self._handoff_heading_tolerance_rad,
            self._handoff_clear_horizon_m,
        )):
            raise ValueError('positive finite B distance parameters required')

        self.generator = StaticAvoidancePathGenerator()
        self.high_body_detector = HighBodyObstacleDetector()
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
        self._speed_history = deque(maxlen=64)
        self.motion_pose = None
        self.motion_speed_kmh = None
        self.motion_stamp_ns = None
        self.progress_m = None
        self.progress_received_ns = None
        self.nominal_speed_kmh = None
        self.nominal_received_ns = None
        self.current_link = ''
        self.link_received_ns = None
        self.map_matched = False
        self.map_status_received_ns = None
        self.active = None
        self.prepared = None
        self._active_previous_pose = None
        self.generation = 0
        self._output_active = False
        self._approach_active = False
        self._common_motion_allowed = False
        self._authority_received_ns = None
        self._normal_behavior_plan = None
        self._normal_conflict_until_ns = 0
        self._dynamic_selected = False
        self._moving_evidence = MovingEvidence()
        self._moving_confirmed = set()
        self._traffic = ()
        self._classification_hold_until_ns = 0
        self._observed_approach = None
        self._pose_history = PoseHistory(max_gap_sec=sync)
        self._pending_high_body_clouds = deque(maxlen=4)
        self._requested_high_body_stamps = deque(maxlen=4)
        self._last_high_body_request_stamp_ns = None
        self._high_body_obstacles = ()
        self._high_body_detections = ()
        self._high_body_stamp_ns = None
        self._high_body_received_ns = None
        self._candidate_executor = ProcessPoolExecutor(
            max_workers=1,
            mp_context=multiprocessing.get_context('spawn'),
            initializer=_initialize_candidate_worker,
            initargs=(
                self.generator, self.road, self.network.boundaries, 10),
        )
        if not self._candidate_executor.submit(
                _candidate_worker_ready).result(timeout=60.0):
            raise RuntimeError('candidate worker initialization failed')
        self._candidate_future = None
        self._candidate_future_context = None
        self._candidate_epoch = 0
        self._candidate_attempt_identity = None
        self._candidate_logger = self.get_logger()
        self._sensor_frame_subscription = None
        self._raw_lidar_subscription = None

        source_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._source_qos = source_qos
        self.publisher = self.create_publisher(
            BehaviorPlan, self.get_parameter('candidate_topic').value, 10)
        self._high_body_frame_pub = self.create_publisher(
            String, self.get_parameter('high_body_observation_topic').value, 1)
        self._tracking_frame_pub = (
            self.create_publisher(
                String, tracking_frame_topic, source_qos)
            if self._dynamic_classification_enabled else None)
        if self._dynamic_classification_enabled:
            self.create_subscription(
                String, dynamic_tracking_topic, self._dynamic_tracking, 1)
            self.create_subscription(
                String, '/behavior/selected_motion_module', self._motion_selection, 1)
        self.create_subscription(
            BehaviorPlan, '/behavior/normal/plan', self._normal_plan, 10)
        self.create_subscription(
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
            'Independent Phase B atomic candidate generator ready')

    def _now_ns(self):
        return self.get_clock().now().nanoseconds

    @staticmethod
    def _stamp_ns(header):
        return header.stamp.sec * 10**9 + header.stamp.nanosec

    def _motion_selection(self, message):
        try:
            value = json.loads(message.data)['selected_module']
        except (KeyError, TypeError, ValueError):
            return
        self._dynamic_selected = value == 'phase_d_dynamic'

    def _sensor_frame(self, message):
        now_ns = self._now_ns()
        steady_ns = time.monotonic_ns()
        self.sensor.frame(message.data, now_ns)
        if self._dynamic_selector is not None:
            valid_frame = self._dynamic_selector.receive_frame(
                message.data, now_ns, steady_ns)
            if not valid_frame:
                return
            tracking_engaged = bool(
                self.active is not None
                or self._dynamic_selected
                or self.prepared is not None
                or self._approach_active
                or steady_ns <= self._normal_conflict_until_ns)
            high_body_pair_expected = False
            if tracking_engaged and self.sensor.matched is not None:
                source_stamp = self.sensor.matched[0]['source_stamp_ns']
                if (
                    (self._high_body_stamp_ns is None
                     or source_stamp > self._high_body_stamp_ns)
                    and (self._last_high_body_request_stamp_ns is None
                         or source_stamp
                         - self._last_high_body_request_stamp_ns
                         >= 500_000_000)
                    and source_stamp not in self._requested_high_body_stamps
                ):
                    self._requested_high_body_stamps.append(source_stamp)
                    self._last_high_body_request_stamp_ns = source_stamp
                    high_body_pair_expected = True
            # A already validates every obstacle frame against its original
            # path.  Keep B high-body work and C tracking completely idle on a
            # clear path; the explicit A conflict bit opens this stream.  Once
            # B owns approach/preparation/avoidance, every frame is forwarded.
            if tracking_engaged:
                envelope = json.loads(message.data)
                envelope['high_body_pair_expected'] = high_body_pair_expected
                self._tracking_frame_pub.publish(String(data=json.dumps(
                    envelope, allow_nan=False, separators=(',', ':'))))
            self._process_pending_high_body()

    def _dynamic_tracking(self, message):
        now_ns = self._now_ns()
        accepted = self._dynamic_selector.receive_tracking(
            message.data, now_ns, time.monotonic_ns())
        if accepted:
            payload = json.loads(message.data)
            self._moving_confirmed = self._moving_evidence.update(payload)
            self._traffic = payload['tracks']
        if (
            accepted
            and self.active is None
            and self.sensor.matched is not None
        ):
            status = self.sensor.matched[0]
            if self._dynamic_selector.classification_state(
                    now_ns, time.monotonic_ns(), status['source_stamp_ns'],
                    status['obstacle_digest']) == 'STATIC':
                self._plan()

    def _normal_plan(self, message):
        if (
            message.module_id != 'phase_a_normal'
            or not message.valid
            or message.header.frame_id.lstrip('/') != 'map'
        ):
            return
        self._common_motion_allowed = not bool(message.common_stop)
        self._authority_received_ns = time.monotonic_ns()
        self._normal_behavior_plan = message
        if bool(message.path_obstacle_detected):
            self._normal_conflict_until_ns = (
                self._authority_received_ns + 60_000_000_000)
            self._classification_hold_until_ns = max(
                self._classification_hold_until_ns,
                self._authority_received_ns + 2 * self._timeout_ns)
            self._set_obstacle_perception_enabled(True)

    def _global_path(self, message):
        # A replaces its mission suffix after a confirmed ROS-native
        # relocation. Keep the inactive acquisition reference aligned with
        # that suffix; an already selected B plan retains its own lane pair.
        if self.active is not None or message.header.frame_id.lstrip('/') != 'map':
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
        self._pose_history.add(stamp, self.pose)
        if (
            self._dynamic_selector is None
            or self._requested_high_body_stamps
        ):
            self._process_pending_high_body()

    def _raw_lidar(self, message):
        stamp = self._stamp_ns(message.header)
        if stamp <= 0 or (
            self._high_body_stamp_ns is not None
            and stamp <= self._high_body_stamp_ns
        ):
            return
        if any(row[0] == stamp for row in self._pending_high_body_clouds):
            return
        self._pending_high_body_clouds.append(
            (stamp, message, time.monotonic_ns()))
        if (
            self._dynamic_selector is None
            or stamp in self._requested_high_body_stamps
        ):
            self._process_pending_high_body()

    def _set_obstacle_perception_enabled(self, enabled):
        enabled = bool(enabled)
        if enabled:
            if self._sensor_frame_subscription is None:
                self._sensor_frame_subscription = self.create_subscription(
                    String, '/perception/lidar_frame', self._sensor_frame,
                    self._source_qos
                    if self._dynamic_classification_enabled else 1)
            if self._raw_lidar_subscription is None:
                self._raw_lidar_subscription = self.create_subscription(
                    PointCloud2, '/lidar/points', self._raw_lidar,
                    qos_profile_sensor_data)
        else:
            if self._sensor_frame_subscription is not None:
                self.destroy_subscription(self._sensor_frame_subscription)
                self._sensor_frame_subscription = None
            if self._raw_lidar_subscription is not None:
                self.destroy_subscription(self._raw_lidar_subscription)
                self._raw_lidar_subscription = None
            self._pending_high_body_clouds.clear()
            self._requested_high_body_stamps.clear()
            self._last_high_body_request_stamp_ns = None
            self._high_body_obstacles = ()
            self._high_body_detections = ()
            self._high_body_stamp_ns = None
            self._high_body_received_ns = None

    def _process_pending_high_body(self):
        if not self._pending_high_body_clouds:
            return
        now_ns = self._now_ns()
        steady_ns = time.monotonic_ns()
        requested = set(self._requested_high_body_stamps)
        usable = []
        retained = deque(maxlen=self._pending_high_body_clouds.maxlen)
        for stamp, message, received_ns in self._pending_high_body_clouds:
            if (
                self._high_body_stamp_ns is not None
                and stamp <= self._high_body_stamp_ns
            ):
                continue
            if (
                not -50_000_000 <= now_ns - stamp <= self._timeout_ns
                or not 0 <= steady_ns - received_ns <= self._timeout_ns
            ):
                continue
            retained.append((stamp, message, received_ns))
            if self._dynamic_selector is not None and stamp not in requested:
                continue
            alignment = self._pose_history.sample(stamp)
            if alignment is not None:
                usable.append((stamp, message, received_ns, alignment))
        self._pending_high_body_clouds = retained
        if not usable:
            self._requested_high_body_stamps = deque(
                (stamp for stamp in self._requested_high_body_stamps
                 if (self._high_body_stamp_ns is None
                     or stamp > self._high_body_stamp_ns)
                 and -50_000_000 <= now_ns - stamp <= self._timeout_ns),
                maxlen=self._requested_high_body_stamps.maxlen,
            )
            return
        stamp, message, received_ns, alignment = max(
            usable, key=lambda row: row[0])
        try:
            detections = self.high_body_detector.detect_with_surfaces(
                pointcloud_xyz(message), alignment['pose'])
        except (TypeError, ValueError, RuntimeError, OverflowError):
            self._pending_high_body_clouds = deque(
                (row for row in self._pending_high_body_clouds
                 if row[0] > stamp),
                maxlen=self._pending_high_body_clouds.maxlen,
            )
            self._requested_high_body_stamps = deque(
                (value for value in self._requested_high_body_stamps
                 if value > stamp),
                maxlen=self._requested_high_body_stamps.maxlen,
            )
            return
        self._high_body_obstacles = tuple(
            detection.collision_shape for detection in detections)
        self._high_body_detections = tuple(detections)
        self._high_body_stamp_ns = stamp
        self._high_body_received_ns = received_ns
        self._pending_high_body_clouds = deque(
            (row for row in self._pending_high_body_clouds
             if row[0] > stamp),
            maxlen=self._pending_high_body_clouds.maxlen,
        )
        self._requested_high_body_stamps = deque(
            (value for value in self._requested_high_body_stamps
             if value > stamp),
            maxlen=self._requested_high_body_stamps.maxlen,
        )
        points = []
        objects = []
        for detection in detections:
            indices = []
            for piece in detection.observed_pieces:
                if len(piece) != 8:
                    return
                indices.append(len(points) // 8)
                points.extend([[float(x), float(y)] for x, y in piece])
            center = detection.observed_shape.centroid
            objects.append({
                'center_xy': [float(center.x), float(center.y)],
                'footprint_indices': indices,
            })
        digest = footprint_digest('map', stamp, points)
        frame = {
            'schema_version': 1,
            'frame_id': 'map',
            'source_stamp_ns': stamp,
            'observation_digest': digest,
            'points': points,
            'objects': objects,
            'pose_alignment': {
                'span_ms': alignment['span_ms'],
                'nearest_delta_ms': alignment['nearest_delta_ms'],
            },
            'measured_surface_only': True,
            'collision_extension_is_not_measurement': True,
        }
        payload = json.dumps(frame, allow_nan=False, separators=(',', ':'))
        if self._dynamic_selector is not None:
            self._dynamic_selector.receive_high_body(
                payload, self._now_ns(), time.monotonic_ns(),
                tuple(
                    detection.occupancy_shape
                    for detection in detections))
        self._high_body_frame_pub.publish(String(data=payload))

    def _ego_status(self, message):
        velocity = message.velocity
        stamp = self._stamp_ns(message.header)
        values = (velocity.x, velocity.y, velocity.z)
        if (
            stamp <= 0
            or self.speed_stamp_ns is not None and stamp <= self.speed_stamp_ns
            or not all(math.isfinite(value) for value in values)
        ):
            return
        speed_kmh = 3.6 * math.sqrt(sum(float(value) ** 2 for value in values))
        received_ns = time.monotonic_ns()
        self.speed_kmh = speed_kmh
        self.speed_stamp_ns = stamp
        self.speed_received_ns = received_ns
        self._speed_history.append((stamp, speed_kmh, received_ns))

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
            or not self._common_motion_allowed
            or self._authority_received_ns is None
            or not 0 <= steady - self._authority_received_ns <= self._timeout_ns
            or self.pose_received_ns is None
            or not 0 <= steady - self.pose_received_ns <= self._timeout_ns
            or self.sensor.reason(now_ns)
        ):
            return False
        status = self.sensor.matched[0]
        alignment = status.get('alignment', {})
        aligned_pose_stamp_ns = alignment.get('pose_source_stamp_ns')
        if not (
            -50_000_000 <= now_ns - self.pose_stamp_ns <= self._timeout_ns
            and type(aligned_pose_stamp_ns) is int
            and aligned_pose_stamp_ns > 0
            and abs(
                aligned_pose_stamp_ns - status['source_stamp_ns']
            ) <= self._sync_ns
        ):
            return False
        motion = newest_motion_pair(
            self._pose_history, self._speed_history,
            now_ns, steady, self._timeout_ns, self._sync_ns,
            aligned_pose_stamp_ns)
        if motion is None:
            return False
        self.motion_pose, self.motion_speed_kmh, self.motion_stamp_ns = motion
        return True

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

    def _classified_targets(self, now_ns):
        status = self.sensor.matched[0]
        return self._dynamic_selector.static_targets(
            now_ns, time.monotonic_ns(), status['source_stamp_ns'],
            status['obstacle_digest'])

    def _obstacles(self, now_ns, classified_targets=None):
        raw = []
        for group in self.sensor.groups():
            shape = Polygon(group).convex_hull
            if shape.geom_type != 'Polygon' or shape.is_empty or not shape.is_valid:
                return None
            raw.append(shape)
        result = list(raw)
        steady = time.monotonic_ns()
        if (
            self._high_body_stamp_ns is not None
            and self._high_body_received_ns is not None
            and -50_000_000 <= now_ns - self._high_body_stamp_ns <= self._timeout_ns
            and 0 <= steady - self._high_body_received_ns <= self._timeout_ns
        ):
            result.extend(self._high_body_obstacles)
        collision_obstacles = tuple(result)
        if self._dynamic_selector is None:
            return collision_obstacles, collision_obstacles
        targets = (
            self._classified_targets(now_ns)
            if classified_targets is None else classified_targets)
        return collision_obstacles, targets

    def _selected_body_clear(self, pose, obstacles):
        first = self._active_previous_pose or pose
        solid = swept_body(
            self.generator.body, first, pose,
            margin=self.generator.config.obstacle_margin_m)
        shape = Polygon(solid)
        if not self.road.covers(solid):
            self.get_logger().warning('Selected body left the surveyed road')
            return False
        boundary = self.network.boundaries.swept_reason(solid)
        if boundary:
            self.get_logger().warning(f'Selected body boundary risk: {boundary}')
            return False
        if any(shape.intersects(obstacle) for obstacle in obstacles):
            self.get_logger().warning('Selected body intersects an obstacle footprint')
            return False
        self._active_previous_pose = pose
        return True

    def _handoff_ready(self, active, station, pose, obstacles):
        row = active.pair.at(min(max(0.0, station), active.pair.length))
        if row is None:
            return False
        center, tangent = row['original']
        lateral_error = math.dist(pose[:2], center[:2])
        lane_heading = math.atan2(tangent[1], tangent[0])
        heading_error = abs(math.atan2(
            math.sin(pose[2] - lane_heading),
            math.cos(pose[2] - lane_heading)))
        return (
            lateral_error <= self._handoff_lateral_tolerance_m
            and heading_error <= self._handoff_heading_tolerance_rad
            and self.generator.handoff_path_clear(
                active.pair, station, obstacles, self.road,
                boundary_reason=self.network.boundaries.swept_reason,
                horizon_m=self._handoff_clear_horizon_m)
        )

    def _lane_pairs(self):
        reference = reference_slice(
            self.reference_points, self.progress_m,
            self.progress_m + self._reference_horizon_m)
        if len(reference) < 2:
            return {}
        route_ids = live_route_links(
            self.network, self.current_link, reference)
        route_index = 0 if route_ids else resolve_route_index(
            self.route, self.map, self.current_link, self.progress_m)
        if route_index is None:
            return {}
        if not route_ids:
            route_ids = tuple(self.route['link_ids'])
        candidates = []
        for side in ('left', 'right'):
            native_paths = adjacent_lattice_paths(
                self.network, self.current_link, side,
                route_ids, route_link_index=route_index)
            for native in native_paths:
                if not self.road.authorizes(native.ids, side):
                    continue
                try:
                    pair = ReferenceLanePair(reference, native)
                except ValueError:
                    continue
                if (
                    pair.length
                    <= self.generator.config.minimum_transition_m * 2.0
                ):
                    continue
                key = side if pair.hops == 1 else f'{side}_{pair.hops}'
                candidates.append((key, pair))
        candidates.sort(key=lambda item: item[1].length, reverse=True)
        return dict(candidates)

    def _collect_candidate_plan(self):
        if self._candidate_future is None or not self._candidate_future.done():
            return
        future = self._candidate_future
        context = self._candidate_future_context
        self._candidate_future = None
        self._candidate_future_context = None
        try:
            plans = tuple(future.result() or ())
        except Exception as exc:
            logger = getattr(self, '_candidate_logger', None)
            if logger is not None:
                logger.error(
                    'Phase B candidate worker failed: '
                    f'{type(exc).__name__}: {exc}')
            plans = ()
        logger = getattr(self, '_candidate_logger', None)
        if logger is not None:
            if not plans:
                logger.info('Phase B candidate result: NO_FEASIBLE_PLAN')
            else:
                plan = plans[0]
                profile = plan.profile
                side_counts = {}
                for candidate in plans:
                    side_counts[candidate.side] = (
                        side_counts.get(candidate.side, 0) + 1)
                options = ','.join(
                    f'{side.upper()}:{count}'
                    for side, count in side_counts.items())
                logger.info(
                    f'Phase B candidate result: READY_{plan.side.upper()} '
                    f'entry={profile.entry_start_m:.2f} '
                    f'return={profile.return_end_m:.2f} '
                    f'alternatives={len(plans) - 1} '
                    f'options={options}')
        if (
            not plans
            or context is None
            or context[0] != self._candidate_epoch
        ):
            return
        lane_pairs, target_identities, target_snapshots = context[1:4]
        prepared = []
        for plan in plans:
            pair = lane_pairs.get(plan.side)
            target_index = getattr(plan, 'target_obstacle_index', -1)
            if (
                pair is not None
                and 0 <= target_index < len(target_identities)
            ):
                prepared.append(PreparedPlan(
                    plan, pair, target_identities[target_index],
                    target_snapshots[target_index]))
        if prepared:
            primary = prepared[0]
            self.prepared = PreparedPlan(
                primary.plan, primary.pair, primary.target_identity,
                primary.target_snapshot, tuple(prepared[1:]))

    def _start_candidate_plan(
        self, lane_pairs, ego_station, obstacles, identity, *,
        target_obstacles=None, attempt_key=None,
    ):
        attempt_key = identity if attempt_key is None else attempt_key
        if (
            self._candidate_future is not None
            or self._candidate_attempt_identity == attempt_key
        ):
            return
        targets = tuple(
            obstacles if target_obstacles is None else target_obstacles)
        target_identities = tuple(
            getattr(target, 'identity', identity) for target in targets)
        self._candidate_attempt_identity = attempt_key
        logger = getattr(self, '_candidate_logger', None)
        if logger is not None:
            logger.info(f'Phase B candidate submitted: {attempt_key[0]}')
        self._candidate_future_context = (
            self._candidate_epoch, lane_pairs, target_identities, targets)
        self._candidate_future = self._candidate_executor.submit(
            _plan_candidate_worker,
            lane_pairs, ego_station, self.motion_speed_kmh,
            obstacles, self.nominal_speed_kmh, targets,
        )

    def _pending_path_conflict(self, now_ns):
        self._collect_candidate_plan()
        if self.prepared is not None:
            return True
        obstacle_sets = self._obstacles(now_ns, ())
        if obstacle_sets is None or not obstacle_sets[0]:
            return False
        lane_pairs = self._lane_pairs()
        if not lane_pairs:
            return False
        pair = next(iter(lane_pairs.values()))
        ego_station = pair.original_index.project(self.motion_pose[:2])
        obstacle_station = self.generator.path_conflict_station(
            pair, ego_station, obstacle_sets[0])
        if obstacle_station is None:
            self._observed_approach = None
            return False
        steady_ns = time.monotonic_ns()
        self._observed_approach = (self.generator.observed_approach_speed(
            pair, ego_station, obstacle_station, self.motion_speed_kmh,
            self.nominal_speed_kmh), steady_ns)
        self._normal_conflict_until_ns = max(
            self._normal_conflict_until_ns,
            steady_ns + 60_000_000_000)
        self._set_obstacle_perception_enabled(True)
        status = self.sensor.matched[0]
        target = self._dynamic_selector.pending_target(
            now_ns, steady_ns, status['source_stamp_ns'],
            status['obstacle_digest'])
        if target is not None and target.memberships:
            self._start_candidate_plan(
                lane_pairs, ego_station, obstacle_sets[0], target.identity,
                target_obstacles=(target,),
                attempt_key=('PENDING', target.identity))
        else:
            self._start_candidate_plan(
                lane_pairs, ego_station, obstacle_sets[0],
                ('RAW_CONFLICT',), target_obstacles=obstacle_sets[0],
                attempt_key=('RAW_CONFLICT',))
        return True

    def _moving_candidate(self, prepared):
        # Keep the original precomputed lattice unless its own obstacle
        # is translating. Traffic in a different lane cannot delay entry.
        snapshot = prepared.target_snapshot
        shapes = ((snapshot,) if isinstance(snapshot, Polygon)
                  else getattr(snapshot, 'observed_shapes', ()))
        if not shapes:
            return False
        anchor = GeometryCollection(shapes).centroid
        pair = prepared.pair
        station = pair.original_index.project((anchor.x, anchor.y))
        section = pair.at(max(0., min(pair.length, station)))
        if section is None:
            return True
        _, (tx, ty) = section['original']
        for row in self._traffic:
            center = row.get('center_xy')
            if not center:
                continue
            dx, dy = center[0]-anchor.x, center[1]-anchor.y
            if abs(dx*ty-dy*tx) > 2.12 or not -4.93 <= dx*tx+dy*ty <= 9.86:
                continue
            if not row.get('missed') and row['id'] in self._moving_evidence.fixed_surface:
                continue
            if (row['id'] in self._moving_confirmed
                    or row['motion'] == 'MOVING'
                    or row['motion'] == 'UNKNOWN' and (
                        row['frames'] < 5 or row['velocity_xy_mps'][0]*tx
                        + row['velocity_xy_mps'][1]*ty > .3)):
                return True
        return False

    def _plan(self):
        self._collect_candidate_plan()
        now_ns = self._now_ns()
        steady_ns = time.monotonic_ns()
        raw_lidar_needed = bool(
            self.active is not None
            or self._dynamic_selected
            or self.prepared is not None
            or self._approach_active
            or steady_ns <= self._normal_conflict_until_ns)
        self._set_obstacle_perception_enabled(raw_lidar_needed)
        if self._dynamic_selected and self.active is None:
            # Forward the live perception frames but do not plan another
            # static maneuver on a path that D currently owns.
            self.prepared = None
            self._approach_active = False
            return
        ready = (
            self._motion_inputs_ready(now_ns)
            if self.active is not None
            else self._acquisition_inputs_ready(now_ns)
        )
        if not ready:
            if self.active is not None or self._approach_active:
                if self._approach_active:
                    self._classification_hold_until_ns = max(
                        self._classification_hold_until_ns,
                        steady_ns + 2 * self._timeout_ns)
                return
            self._publish_inactive('INPUT_NOT_CURRENT')
            return
        classified_targets = None
        if self._dynamic_selector is not None:
            classified_targets = self._classified_targets(now_ns)
            if self.active is None and classified_targets:
                self._classification_hold_until_ns = max(
                    self._classification_hold_until_ns,
                    steady_ns + 2 * self._timeout_ns)
            if (self.active is None and self.prepared is not None
                    and not self._moving_candidate(self.prepared)):
                classified_targets = ()
            elif self.active is None and not classified_targets:
                status = self.sensor.matched[0]
                classification_state = self._dynamic_selector.classification_state(
                    now_ns, time.monotonic_ns(), status['source_stamp_ns'],
                    status['obstacle_digest'])
                if classification_state == 'MOVING' and not self._moving_confirmed:
                    classification_state = 'PENDING'
                if classification_state in ('PENDING', 'STATIC'):
                    self._classification_hold_until_ns = max(
                        self._classification_hold_until_ns,
                        steady_ns + 2 * self._timeout_ns)
                pending_conflict = (
                    self._pending_path_conflict(now_ns)
                    if classification_state in ('PENDING', 'UNAVAILABLE')
                    else False)
                if pending_conflict:
                    self._classification_hold_until_ns = max(
                        self._classification_hold_until_ns,
                        steady_ns + 2 * self._timeout_ns)
                    self._publish_approach()
                    return
                if classification_state == 'PENDING' and (
                        self._approach_active):
                    self._publish_approach()
                    return
                if classification_state == 'STATIC' and self._approach_active:
                    self._publish_approach()
                    return
                if (
                    classification_state == 'UNAVAILABLE'
                    and self._approach_active
                    and steady_ns <= self._classification_hold_until_ns
                ):
                    self._publish_approach()
                    return
                if self._approach_active:
                    self._publish_handoff('STATIC_CLASSIFICATION_CLEARED')
                self.prepared = None
                return
        obstacle_sets = self._obstacles(now_ns, classified_targets)
        if obstacle_sets is None:
            self._publish_inactive('INVALID_FOOTPRINT_FRAME')
            return
        obstacles, avoidance_targets = obstacle_sets
        pose = self.motion_pose

        if (
            self.active is None
            and self.prepared is None
            and self._candidate_future is not None
        ):
            if self._approach_active:
                self._publish_approach()
            return

        if self.active is None and self.prepared is not None:
            if self._admit_prepared(pose, obstacles, avoidance_targets):
                return

        if self.active is not None:
            station = self.active.pair.original_index.project(pose[:2])
            if not self._selected_body_clear(pose, obstacles):
                self.active = None
                self._active_previous_pose = None
                self._publish_inactive('SELECTED_BODY_OR_BOUNDARY_RISK')
                return
            if self.active.target_identity is not None:
                updated_target = next((
                    target for target in avoidance_targets
                    if target.identity == self.active.target_identity
                ), None)
                if updated_target is not None:
                    if self.active.exact_return:
                        updated_plan = self.generator.revalidate_retained(
                            self.active.plan, obstacles, self.road,
                            updated_target,
                            boundary_reason=(
                                self.network.boundaries.swept_reason))
                    else:
                        updated_plan = self.generator.extend_return(
                            self.active.plan, self.active.pair, station,
                            obstacles, self.road, updated_target,
                            boundary_reason=(
                                self.network.boundaries.swept_reason))
                    if updated_plan is None:
                        conflict = self.generator.remaining_path_conflict(
                            self.active.plan, station, obstacles)
                        self.get_logger().warning(
                            'Phase B retained extension rejected: '
                            f'station={station:.2f} conflict={conflict}')
                        self._resolve_conflict(
                            pose, obstacles, avoidance_targets, conflict)
                        return
                    if updated_plan is not self.active.plan:
                        self.active = ActivePlan(
                            updated_plan, self.active.pair,
                            self.active.generation,
                            self.active.target_identity,
                            self.active.alternatives,
                            self.active.exact_return)
            finish = (
                self.active.plan.profile.return_end_m
                + self._completion_margin_m
            )
            if station >= finish and self._handoff_ready(
                    self.active, station, pose, obstacles):
                self.active = None
                self._active_previous_pose = None
                self._publish_handoff()
                return
            conflict = self.generator.remaining_path_conflict(
                self.active.plan, station, obstacles)
            if conflict is not None:
                self.get_logger().warning(
                    'Phase B retained sweep rejected: '
                    f'station={station:.2f} conflict={conflict}')
                self._resolve_conflict(
                    pose, obstacles, avoidance_targets, conflict)
                return
            if not self._output_active and not (
                    self._path_pose_compatible(self.active.plan, station, pose)
                    and self._prepared_speed_compatible(
                        self.active.plan, self.motion_speed_kmh)):
                return
            target = self.generator.target_speed(
                self.active.plan, station, self.nominal_speed_kmh)
            if target is None or target <= 0.0:
                self._publish_inactive('POSITIVE_SPEED_UNAVAILABLE')
                return
            self._publish_active(self.active, station, target)
            return

        if not obstacles or not avoidance_targets:
            return
        lane_pairs = self._lane_pairs()
        if not lane_pairs:
            return
        ego_station = next(iter(lane_pairs.values())).original_index.project(pose[:2])
        identities = tuple(
            getattr(target, 'identity', None)
            for target in avoidance_targets)
        if any(identity is None for identity in identities):
            return
        self._start_candidate_plan(
            lane_pairs, ego_station, obstacles, identities[0],
            target_obstacles=avoidance_targets,
            attempt_key=('STATIC', identities))
        if self._approach_active:
            self._publish_approach()

    def _prepared_target(self, prepared, targets):
        exact = next((
            target for target in targets
            if target.identity == prepared.target_identity
        ), None)
        if exact is not None:
            return exact
        previous_shapes = (
            (prepared.target_snapshot,)
            if isinstance(prepared.target_snapshot, Polygon)
            else getattr(prepared.target_snapshot, 'observed_shapes', ()))
        if not previous_shapes:
            return None
        previous = GeometryCollection(previous_shapes).convex_hull
        tolerance = self.generator.config.obstacle_margin_m
        if (
            not isinstance(previous, Polygon)
            or previous.is_empty
            or not previous.is_valid
            or not math.isfinite(tolerance)
            or tolerance < 0.0
        ):
            return None
        matches = []
        for target in targets:
            shapes = getattr(target, 'observed_shapes', ())
            if not shapes:
                continue
            current = GeometryCollection(shapes).convex_hull
            if (
                isinstance(current, Polygon)
                and not current.is_empty
                and current.is_valid
                and previous.distance(current) <= tolerance
            ):
                matches.append(target)
        return matches[0] if len(matches) == 1 else None

    def _admit_prepared(self, pose, obstacles, avoidance_targets):
        primary = self.prepared
        self.prepared = None
        candidates = (primary, *primary.alternatives)
        logger = getattr(self, '_candidate_logger', None)
        for index, prepared in enumerate(candidates):
            target = self._prepared_target(prepared, avoidance_targets)
            if self._dynamic_selector is not None and self._moving_candidate(prepared):
                continue
            station = prepared.pair.original_index.project(pose[:2])
            if not self._prepared_entry_compatible(prepared.plan, station, pose):
                rejection = 'ENTRY_PATH_DIVERGED'
            elif not self._prepared_speed_compatible(prepared.plan, self.motion_speed_kmh):
                # Decelerate on the original path before handing the controller
                # a lateral path designed for the existing maneuver speed.
                self.prepared = primary
                self._publish_approach()
                return True
            else:
                boundary_reason = self.network.boundaries.swept_reason
                if target is None:
                    plan = self.generator.revalidate_retained(
                        prepared.plan, obstacles, self.road,
                        boundary_reason=boundary_reason)
                else:
                    plan = self.generator.extend_return(
                        prepared.plan, prepared.pair, station, obstacles,
                        self.road, target, boundary_reason=boundary_reason)
                if plan is None:
                    rejection = 'CURRENT_GEOMETRY_REJECTED'
                elif not self.generator.remaining_path_clear(plan, station, obstacles):
                    rejection = 'REMAINING_PATH_OCCUPIED'
                else:
                    target_speed = self.generator.target_speed(
                        plan, station, self.nominal_speed_kmh)
                    if target_speed is not None and target_speed > 0.0:
                        self.generation += 1
                        self.active = ActivePlan(
                            plan, prepared.pair, self.generation,
                            target.identity if target is not None else None,
                            candidates[index + 1:])
                        self._active_previous_pose = pose
                        self._publish_active(self.active, station, target_speed)
                        return True
                    rejection = 'POSITIVE_SPEED_UNAVAILABLE'
            if logger is not None:
                logger.info(
                    f'Phase B prepared candidate rejected: {rejection} '
                    f'station={station:.2f} '
                    f'entry={prepared.plan.profile.entry_start_m:.2f}')
        return False

    def _prepared_entry_compatible(self, plan, station, pose):
        return self._path_pose_compatible(plan, station, pose)

    def _path_pose_compatible(self, plan, station, pose):
        stations = plan.stations_m
        points = plan.points
        if (
            len(stations) != len(points)
            or len(points) < 2
            or station < stations[0]
            or station > stations[-1]
        ):
            return
        right = min(len(stations) - 1, bisect_right(stations, station))
        left = max(0, right - 1)
        if left == right:
            left = max(0, right - 1)
        span = stations[right] - stations[left]
        if span <= 0.0:
            return False
        fraction = min(1.0, max(0.0, (station - stations[left]) / span))
        x = points[left][0] + fraction * (points[right][0] - points[left][0])
        y = points[left][1] + fraction * (points[right][1] - points[left][1])
        heading = math.atan2(
            points[right][1] - points[left][1],
            points[right][0] - points[left][0])
        heading_error = abs(math.atan2(
            math.sin(pose[2] - heading), math.cos(pose[2] - heading)))
        return (
            math.dist(pose[:2], (x, y))
            <= self._PREPARED_ENTRY_TRACKING_LIMIT_M
            and heading_error <= self._handoff_heading_tolerance_rad
        )

    def _resolve_conflict(self, pose, obstacles, targets, conflict):
        # Only a transient obstruction of the remaining sweep is retryable.
        # Keep checking the body and the entire remaining path on fresh frames.
        if self._output_active and self._switch_to_validated_alternative(
                pose, obstacles, targets, conflict):
            return
        if not conflict or conflict[0] != 'SWEEP_INTERSECTION':
            self.active = None
            self._active_previous_pose = None
        self._publish_inactive('RETAINED_PATH_OCCUPIED')

    def _switch_to_validated_alternative(
        self, pose, obstacles, avoidance_targets, conflict=None,
    ):
        active = self.active
        if active is None:
            return False
        blocking_obstacle = None
        if (
            isinstance(conflict, tuple)
            and len(conflict) > 3
            and conflict[0] == 'SWEEP_INTERSECTION'
            and isinstance(conflict[3], int)
            and 0 <= conflict[3] < len(obstacles)
        ):
            blocking_obstacle = obstacles[conflict[3]]
        seeds = [
            (-1, PreparedPlan(
                active.plan, active.pair,
                active.target_identity, None), False, None),
        ]
        seeds.extend(
            (index, prepared, False, None)
            for index, prepared in enumerate(active.alternatives))
        for side, pair in self._lane_pairs().items():
            seeds.append((
                -2,
                PreparedPlan(
                    active.plan, pair,
                    active.target_identity, None),
                True, side))
        valid = []
        for index, prepared, anchored, side in seeds:
            station = prepared.pair.original_index.project(pose[:2])
            pose_compatible = bool(self._path_pose_compatible(
                prepared.plan, station, pose))
            if index < 0:
                target = next((
                    item for item in avoidance_targets
                    if item.identity == active.target_identity), None)
            else:
                target = self._prepared_target(
                    prepared, avoidance_targets)
            target_identity = active.target_identity
            if target is not None:
                target_identity = target.identity
            if anchored:
                replanned = self.generator.replan_from_pose(
                    prepared.plan, prepared.pair, pose, station,
                    self.motion_speed_kmh, obstacles, self.road,
                    self.nominal_speed_kmh,
                    (blocking_obstacle
                     if blocking_obstacle is not None else target),
                    boundary_reason=self.network.boundaries.swept_reason,
                    side=side)
            elif pose_compatible:
                replanned = self.generator.replan_returns(
                    prepared.plan, prepared.pair, station,
                    self.motion_speed_kmh, obstacles, self.road,
                    self.nominal_speed_kmh, target,
                    boundary_reason=self.network.boundaries.swept_reason)
            else:
                continue
            for plan in replanned:
                if not self._path_pose_compatible(plan, station, pose):
                    continue
                speed_ready = self._prepared_speed_compatible(
                    plan, self.motion_speed_kmh)
                if not speed_ready:
                    speed_ready = (
                        self.generator.tracking_acceleration_safe(
                            plan, self.motion_speed_kmh)
                        and self.generator.can_decelerate_before_return(
                            plan, station, self.motion_speed_kmh))
                if not speed_ready:
                    continue
                target_speed = self.generator.target_speed(
                    plan, station, self.nominal_speed_kmh)
                if target_speed is None or target_speed <= 0.0:
                    continue
                valid.append((
                    plan.minimum_clearance_m,
                    target_speed,
                    -plan.lane_hops,
                    -plan.profile.return_end_m,
                    index, prepared, plan, station,
                    target_identity))
            if valid:
                break
        if not valid:
            return False
        (
            _, target_speed, _, _, index, prepared, plan, station,
            target_identity,
        ) = max(valid, key=lambda row: row[:4])
        self.generation += 1
        remaining = (
            active.alternatives if index < 0 else
            active.alternatives[:index] + active.alternatives[index + 1:])
        self.active = ActivePlan(
            plan, prepared.pair, self.generation,
            target_identity, remaining, True)
        self.prepared = None
        self._active_previous_pose = pose
        self.get_logger().info(
            'Phase B switched to replanned lattice: '
            f'{plan.side.upper()} hops={plan.lane_hops} '
            f'station={station:.2f} '
            f'return={plan.profile.return_end_m:.2f} '
            f'speed={target_speed:.2f} '
            f'clearance={plan.minimum_clearance_m:.2f}')
        self._publish_active(self.active, station, target_speed)
        return True

    def _prepared_speed_compatible(self, plan, speed_kmh):
        return (
            isinstance(plan, StaticAvoidancePlan)
            and math.isfinite(speed_kmh)
            and speed_kmh
            <= plan.target_speed_kmh + self._PREPARED_SPEED_TOLERANCE_KMH
        )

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
        message.common_stop = False
        message.handoff_ready = False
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
        self._approach_active = False

    def _publish_approach(self):
        source = self._normal_behavior_plan
        if (
            source is None
            or source.module_id != 'phase_a_normal'
            or not source.valid
            or source.header.frame_id.lstrip('/') != 'map'
            or not math.isfinite(float(source.target_speed_kmh))
            or float(source.target_speed_kmh) < 0.0
        ):
            return False
        if not self._approach_active:
            self.generation += 1
        message = BehaviorPlan()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.module_id = 'phase_b_static'
        message.generation = self.generation
        message.path = deepcopy(source.path)
        message.path.header = message.header
        cap = self.generator.config.avoidance_speed_kmh
        if self.prepared is not None and self.motion_pose is not None:
            prepared = self.prepared
            station = prepared.pair.original_index.project(self.motion_pose[:2])
            prepared_cap = self.generator.target_speed(
                prepared.plan, station, self.nominal_speed_kmh)
            if prepared_cap is not None:
                cap = prepared_cap
        elif self._observed_approach is not None:
            observed_cap, received_ns = self._observed_approach
            if 0 <= time.monotonic_ns() - received_ns <= self._timeout_ns:
                cap = observed_cap
        message.target_speed_kmh = min(float(source.target_speed_kmh), cap)
        message.active = bool(
            message.target_speed_kmh > 0.05
            and len(message.path.poses) >= 2)
        message.valid = True
        message.common_stop = bool(source.common_stop)
        message.handoff_ready = False
        message.target_error = float(source.target_error)
        message.control_state = 'STATIC_CLASSIFICATION_APPROACH'
        message.reason = 'STATIC_CLASSIFICATION_PENDING'
        self.publisher.publish(message)
        self._output_active = True
        self._approach_active = True

    def _publish_handoff(
        self, reason='STATIC_AVOIDANCE_COMPLETE', preserve_prepared=False,
    ):
        message = BehaviorPlan()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.module_id = 'phase_b_static'
        message.generation = self.generation
        message.active = False
        message.valid = True
        message.common_stop = False
        message.handoff_ready = True
        message.path.header = message.header
        message.target_speed_kmh = 0.0
        message.target_error = 0.0
        message.control_state = 'NORMAL'
        message.reason = reason
        self.publisher.publish(message)
        self._output_active = False
        self._approach_active = False
        if reason == 'STATIC_AVOIDANCE_COMPLETE':
            # Keep tracking through the ownership change while A refreshes.
            self._normal_conflict_until_ns = time.monotonic_ns() + 2 * self._timeout_ns
        if reason != 'INPUT_NOT_CURRENT':
            self._classification_hold_until_ns = 0
            self._candidate_epoch += 1
            self._candidate_attempt_identity = None
        if not preserve_prepared:
            self.prepared = None

    def _publish_inactive(self, reason):
        if not self._output_active:
            return
        if self._approach_active:
            self._publish_handoff(
                reason, preserve_prepared=(reason == 'INPUT_NOT_CURRENT'))
            return
        self.get_logger().warning('Phase B candidate released: ' + reason)
        message = BehaviorPlan()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.module_id = 'phase_b_static'
        message.generation = self.generation
        message.active = False
        message.valid = False
        message.common_stop = False
        message.handoff_ready = False
        message.path.header = message.header
        message.control_state = 'NORMAL'
        message.reason = reason
        self.publisher.publish(message)
        self._output_active = False
        self._approach_active = False

    def destroy_node(self):
        self._candidate_epoch += 1
        self._candidate_executor.shutdown(
            wait=False, cancel_futures=True)
        return super().destroy_node()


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
