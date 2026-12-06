"""Independent Phase B ROS adapter; it never publishes a vehicle command."""
from dataclasses import dataclass
from bisect import bisect_left, bisect_right
from collections import deque
import json
import math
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
from shapely.geometry import Polygon
from std_msgs.msg import Float32, Float64, String

from edgenode_perception.lidar_obstacle_node import pointcloud_xyz
from edgenode_perception.pose_history import PoseHistory

from .high_body_obstacles import HighBodyObstacleDetector
from .dynamic_static_selection import ExactStaticTargetSelector
from .planner import StaticAvoidancePathGenerator
from .reference_path import ReferenceLanePair, reference_slice, resolve_route_index


@dataclass(frozen=True)
class ActivePlan:
    plan: object
    pair: object
    generation: int
    target_identity: object | None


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
        self._active_previous_pose = None
        self.generation = 0
        self._output_active = False
        self._common_motion_allowed = False
        self._authority_received_ns = None
        self._pose_history = PoseHistory(max_gap_sec=sync)
        self._pending_high_body_clouds = deque(maxlen=4)
        self._requested_high_body_stamps = deque(maxlen=4)
        self._last_high_body_request_stamp_ns = None
        self._high_body_obstacles = ()
        self._high_body_detections = ()
        self._high_body_stamp_ns = None
        self._high_body_received_ns = None

        source_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher = self.create_publisher(
            BehaviorPlan, self.get_parameter('candidate_topic').value, 10)
        self._high_body_frame_pub = self.create_publisher(
            String, self.get_parameter('high_body_observation_topic').value, 1)
        self._tracking_frame_pub = (
            self.create_publisher(
                String, tracking_frame_topic, source_qos)
            if self._dynamic_classification_enabled else None)
        self.create_subscription(
            String, '/perception/lidar_frame', self._sensor_frame,
            source_qos if self._dynamic_classification_enabled else 1)
        if self._dynamic_classification_enabled:
            self.create_subscription(
                String, dynamic_tracking_topic, self._dynamic_tracking, 1)
        self.create_subscription(
            PointCloud2, '/lidar/points', self._raw_lidar,
            qos_profile_sensor_data)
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

    def _sensor_frame(self, message):
        now_ns = self._now_ns()
        steady_ns = time.monotonic_ns()
        self.sensor.frame(message.data, now_ns)
        if self._dynamic_selector is not None:
            valid_frame = self._dynamic_selector.receive_frame(
                message.data, now_ns, steady_ns)
            if not valid_frame:
                return
            high_body_pair_expected = False
            if self.sensor.matched is not None:
                source_stamp = self.sensor.matched[0]['source_stamp_ns']
                if (
                    (self._high_body_stamp_ns is None
                     or source_stamp > self._high_body_stamp_ns)
                    and (self._last_high_body_request_stamp_ns is None
                         or source_stamp
                         - self._last_high_body_request_stamp_ns >= 500_000_000)
                    and source_stamp not in self._requested_high_body_stamps
                ):
                    self._requested_high_body_stamps.append(source_stamp)
                    self._last_high_body_request_stamp_ns = source_stamp
                    high_body_pair_expected = True
                self._process_pending_high_body()
            # C must not delay every raw tracking frame for an optional
            # supplement.  Mark only the exact source frames for which B
            # requested high-body processing; all other frames can be tracked
            # immediately while preserving the configured source-time bound.
            envelope = json.loads(message.data)
            envelope['high_body_pair_expected'] = high_body_pair_expected
            self._tracking_frame_pub.publish(String(data=json.dumps(
                envelope, allow_nan=False, separators=(',', ':'))))

    def _dynamic_tracking(self, message):
        self._dynamic_selector.receive_tracking(
            message.data, self._now_ns(), time.monotonic_ns())

    def _normal_plan(self, message):
        if (
            message.module_id != 'phase_a_normal'
            or not message.valid
            or message.header.frame_id.lstrip('/') != 'map'
        ):
            return
        self._common_motion_allowed = not bool(message.common_stop)
        self._authority_received_ns = time.monotonic_ns()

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
        if (
            not self.road.covers(solid)
            or self.network.boundaries.swept_reason(solid)
            or any(shape.intersects(obstacle) for obstacle in obstacles)
        ):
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
        route_index = resolve_route_index(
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
        classified_targets = None
        if self._dynamic_selector is not None:
            classified_targets = self._classified_targets(now_ns)
            if self.active is None and not classified_targets:
                return
        obstacle_sets = self._obstacles(now_ns, classified_targets)
        if obstacle_sets is None:
            self._publish_inactive('INVALID_FOOTPRINT_FRAME')
            return
        obstacles, avoidance_targets = obstacle_sets
        pose = self.motion_pose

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
                    updated_plan = self.generator.extend_return(
                        self.active.plan, self.active.pair, station,
                        obstacles, self.road, updated_target,
                        boundary_reason=self.network.boundaries.swept_reason)
                    if updated_plan is None:
                        self.active = None
                        self._active_previous_pose = None
                        self._publish_inactive('RETAINED_PATH_OCCUPIED')
                        return
                    if updated_plan is not self.active.plan:
                        self.active = ActivePlan(
                            updated_plan, self.active.pair,
                            self.active.generation,
                            self.active.target_identity)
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
            if not self.generator.remaining_path_clear(
                    self.active.plan, station, obstacles):
                self.active = None
                self._active_previous_pose = None
                self._publish_inactive('RETAINED_PATH_OCCUPIED')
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
        plan = self.generator.plan(
            lane_pairs, ego_station, self.motion_speed_kmh, obstacles,
            self.road, self.nominal_speed_kmh,
            boundary_reason=self.network.boundaries.swept_reason,
            target_obstacles=avoidance_targets)
        if plan is None:
            return
        self.generation += 1
        target = avoidance_targets[plan.target_obstacle_index]
        self.active = ActivePlan(
            plan, lane_pairs[plan.side], self.generation,
            getattr(target, 'identity', None))
        self._active_previous_pose = pose
        station = self.active.pair.original_index.project(pose[:2])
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

    def _publish_handoff(self):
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
        message.reason = 'STATIC_AVOIDANCE_COMPLETE'
        self.publisher.publish(message)
        self._output_active = False

    def _publish_inactive(self, reason):
        if not self._output_active:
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
