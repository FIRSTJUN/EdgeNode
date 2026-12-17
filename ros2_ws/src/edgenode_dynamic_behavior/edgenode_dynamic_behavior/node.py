"""ROS adapter for independent, live-state Phase D overtaking."""
from copy import deepcopy
import json
import math
import time

import numpy as np
import rclpy
from edgenode_behavior_msgs.msg import BehaviorPlan
from edgenode_planning.lane_geometry import PolylineIndex, sample
from edgenode_static_avoidance.dynamic_static_selection import MovingEvidence
from geometry_msgs.msg import PoseStamped
from morai_ros2_msgs.msg import EgoVehicleStatus
from nav_msgs.msg import Odometry, Path
from rclpy.callback_groups import (
    MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup)
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32, Float64, String

from .planner import (
    DynamicOvertakePlanner, TrafficTrack, associate_vehicle_surfaces, parse_tracks)


NORMAL = 'phase_a_normal'
STATIC = 'phase_b_static'
DYNAMIC = 'phase_d_dynamic'


class DynamicBehaviorNode(Node):
    def __init__(self):
        super().__init__('dynamic_behavior_node')
        defaults = {
            'mgeo_dir': '/workspace/local_data/kcity_mgeo',
            'boundary_dir': '/workspace/local_data/kcity_hdmap',
            'surveyed_road_file': '',
            'surveyed_road_sha256': '',
            'route_start_link_id': '',
            'input_timeout_sec': 0.6,
            'detection_horizon_m': 55.0,
            'control_path_horizon_m': 80.0,
            'minimum_traffic_clearance_m': 0.40,
            'prediction_horizon_s': 2.3,
            'return_clearance_m': 8.0,
            'maximum_lateral_accel_mps2': 2.2,
            'tracking_margin_m': 0.15,
            'adjacent_lane_clearance_offset_m': 0.25,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.declare_parameter('route_node_ids', Parameter.Type.STRING_ARRAY)
        config = {name: self.get_parameter(name).value for name in defaults}
        config['route_node_ids'] = list(
            self.get_parameter('route_node_ids').value)
        self.timeout_ns = int(float(config['input_timeout_sec']) * 1e9)
        self.detection_horizon = float(config['detection_horizon_m'])
        self.return_clearance = float(config['return_clearance_m'])
        if (
            not 0.0 < self.timeout_ns <= 600_000_000
            or self.return_clearance < 8.0
            or float(config['minimum_traffic_clearance_m']) < 0.40
            or float(config['prediction_horizon_s']) < 2.3
        ):
            raise ValueError('Phase D safety contract reduced')
        self.planner = DynamicOvertakePlanner(config)

        self.pose = None
        self.speed_kmh = 0.0
        self.steering_rad = 0.0
        self.pose_receipt = None
        self.normal = None
        self.normal_receipt = None
        self.reference = None
        self.progress_m = None
        self.progress_receipt = None
        self.nominal_kmh = None
        self.nominal_receipt = None
        self.current_link = ''
        self.link_receipt = None
        self.map_matched = False
        self.map_receipt = None
        self.tracking = None
        self.tracks = ()
        self._moving_evidence = MovingEvidence()
        self._moving_confirmed = set()
        self.tracking_receipt = None
        self.actual_selected = NORMAL
        self.static_approach = False
        self.state = 'MONITOR'
        self.target_id = None
        self.target_last = None
        self.locked_side = None
        self.locked_pair = None
        self.transition_m = 40.0
        self.generation = 0
        self.last_path = ()
        self.last_reason = ''
        self.last_candidate_failure = None
        self.input_group = ReentrantCallbackGroup()
        self.plan_group = MutuallyExclusiveCallbackGroup()

        self.publisher = self.create_publisher(
            BehaviorPlan, '/behavior/dynamic/plan', 10)
        self.create_subscription(
            BehaviorPlan, '/behavior/normal/plan', self._normal, 10,
            callback_group=self.input_group)
        self.create_subscription(
            Path, '/planning/global_path', self._global_path,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=self.input_group)
        self.create_subscription(
            Odometry, '/localization/odometry', self._odometry, 10,
            callback_group=self.input_group)
        self.create_subscription(
            EgoVehicleStatus, '/ego_vehicle_status', self._ego_status, 10,
            callback_group=self.input_group)
        self.create_subscription(
            Float64, '/planning/local_path_progress_m', self._progress, 10,
            callback_group=self.input_group)
        self.create_subscription(
            Float32, '/planning/recommended_speed', self._nominal, 10,
            callback_group=self.input_group)
        self.create_subscription(
            String, '/planning/current_link', self._current_link, 10,
            callback_group=self.input_group)
        self.create_subscription(
            String, '/planning/map_match_status', self._map_status, 10,
            callback_group=self.input_group)
        self.create_subscription(
            String, '/dynamic_tracking/tracks', self._tracking, 1,
            callback_group=self.input_group)
        self.create_subscription(
            String, '/behavior/selected_motion_module', self._selection, 1,
            callback_group=self.input_group)
        self.create_timer(0.1, self._plan, callback_group=self.plan_group)
        self.get_logger().info('Independent live-state Phase D ready')

    @staticmethod
    def _stamp_ns(header):
        return header.stamp.sec * 10**9 + header.stamp.nanosec

    def _normal(self, message):
        if (
            message.module_id == NORMAL and message.valid
            and message.header.frame_id.lstrip('/') == 'map'
            and message.path.header.frame_id.lstrip('/') == 'map'
            and math.isfinite(float(message.target_speed_kmh))
        ):
            self.normal = message
            self.normal_receipt = time.monotonic_ns()

    def _global_path(self, message):
        if message.header.frame_id.lstrip('/') != 'map':
            return
        points = tuple((
            float(item.pose.position.x), float(item.pose.position.y),
            float(item.pose.position.z)) for item in message.poses)
        if len(points) >= 2 and all(
                math.isfinite(value) for point in points for value in point):
            self.reference = points

    def _odometry(self, message):
        if message.header.frame_id.lstrip('/') != 'map':
            return
        position = message.pose.pose.position
        q = message.pose.pose.orientation
        values = (position.x, position.y, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(value) for value in values):
            return
        yaw = math.atan2(
            2.0 * (q.w*q.z + q.x*q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z))
        velocity = message.twist.twist.linear
        self.pose = (float(position.x), float(position.y), yaw)
        self.speed_kmh = 3.6 * math.sqrt(
            velocity.x**2 + velocity.y**2 + velocity.z**2)
        self.pose_receipt = time.monotonic_ns()

    def _ego_status(self, message):
        if math.isfinite(float(message.front_steer_angle)):
            # MORAI reports right-positive degrees, candidate curvature is
            # left-positive and uses radians.
            self.steering_rad = -math.radians(float(message.front_steer_angle))

    def _progress(self, message):
        if math.isfinite(message.data) and message.data >= 0.0:
            self.progress_m = float(message.data)
            self.progress_receipt = time.monotonic_ns()

    def _nominal(self, message):
        if math.isfinite(message.data) and message.data > 0.0:
            self.nominal_kmh = float(message.data)
            self.nominal_receipt = time.monotonic_ns()

    def _current_link(self, message):
        if message.data in self.planner.map.links_by_id:
            self.current_link = message.data
            self.link_receipt = time.monotonic_ns()

    def _map_status(self, message):
        self.map_matched = message.data == 'MATCHED'
        self.map_receipt = time.monotonic_ns()

    def _tracking(self, message):
        try:
            payload = json.loads(message.data)
            source = payload.get('source_stamp_ns')
            if (
                payload.get('schema_version') != 1
                or type(source) is not int or source <= 0
            ):
                return
            self.tracking = payload
            self.tracks = parse_tracks(payload)
            self._moving_confirmed = self._moving_evidence.update(payload)
            self.tracking_receipt = time.monotonic_ns()
        except (TypeError, ValueError, json.JSONDecodeError):
            return

    def _selection(self, message):
        try:
            selection = json.loads(message.data)
            selected = selection.get('selected_module')
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        if selected in (NORMAL, STATIC, DYNAMIC):
            self.actual_selected = selected
            self.static_approach = selection.get('static_approach') is True

    def _inputs_ready(self):
        steady = time.monotonic_ns()
        if self.state in ('ENTRY', 'PASS', 'RETURN'):
            receipts = (self.pose_receipt, self.tracking_receipt)
            return (
                self.pose is not None and self.tracking is not None
                and self.tracking.get('ready') is True
                and all(receipt is not None
                        and 0 <= steady-receipt <= self.timeout_ns
                        for receipt in receipts)
                and 0.0 <= float(
                    self.tracking.get('source_age_s', math.inf)) <= 0.6
            )
        receipts = (
            self.pose_receipt, self.normal_receipt, self.progress_receipt,
            self.nominal_receipt, self.link_receipt, self.map_receipt,
            self.tracking_receipt)
        return (
            self.pose is not None and self.normal is not None
            and self.reference is not None and self.progress_m is not None
            and self.nominal_kmh is not None and self.current_link
            and self.map_matched and self.tracking is not None
            and self.tracking.get('ready') is True
            and all(receipt is not None and 0 <= steady-receipt <= self.timeout_ns
                    for receipt in receipts)
            and 0.0 <= float(self.tracking.get('source_age_s', math.inf)) <= 0.6
        )

    def _reference_index(self):
        # Both target association and prediction use the same immutable route.
        reference = self.reference
        index = getattr(self, '_route_index', None)
        if index is None or index.points is not reference:
            index = self._route_index = PolylineIndex(reference)
        return index

    def _relations(self):
        index = self._reference_index()
        ego_station = index.project(self.pose[:2])
        source_age = float(self.tracking.get('source_age_s', 0.0))
        result = []
        for track in self.tracks:
            center = track.center + source_age * track.velocity
            station = index.project(center)
            row = sample(
                index.points,
                max(0.0, min(index.lengths[-1], station)), index.lengths)
            if row is None:
                continue
            point, tangent = row
            normal = np.asarray((-tangent[1], tangent[0]))
            lateral = float(normal @ (center - np.asarray(point[:2])))
            forward_speed = float(np.asarray(tangent) @ track.velocity)
            delta = station - ego_station
            bumper_gap = delta - 3.80 - 0.5*4.93
            result.append({
                'track': track, 'center': center, 'station': station,
                'delta': delta, 'gap': bumper_gap, 'lateral': lateral,
                'forward_speed': forward_speed,
            })
        return result

    def _target(self, relations):
        if self.target_id is not None:
            exact = next((row for row in relations
                          if row['track'].identifier == self.target_id), None)
            if self.state in ('ENTRY', 'PASS', 'RETURN'):
                projected = exact or self._projected_target()
                if projected is not None:
                    # A partial face can get a new track ID. Reassociate
                    # only a unique, newly observed moving vehicle at the
                    # missing target's predicted position and velocity.
                    if exact is None or exact['track'].observed_ns < int(
                            self.tracking['source_stamp_ns']):
                        matches = [row for row in relations if (
                            row['track'].identifier != self.target_id
                            and row['track'].observed_ns == self.tracking['source_stamp_ns']
                            and row['track'].motion == 'MOVING'
                            and row['forward_speed'] > .3
                            and abs(row['station'] - projected['station']) <= 2.465
                            and abs(row['lateral'] - projected['lateral']) <= 1.06
                            and abs(row['forward_speed'] - projected['forward_speed']) <= 1.5)]
                        if len(matches) == 1:
                            exact = matches[0]
                            self.target_id = exact['track'].identifier
                    if exact is not None:
                        self.target_last = exact
                        return exact
                    return projected
            if exact is not None:
                self.target_last = exact
                return exact
        eligible = [row for row in relations if (
            -15.0 <= row['delta'] <= self.detection_horizon
            and abs(row['lateral']) <= 2.4
            and row['track'].motion in ('MOVING', 'UNKNOWN'))]
        if not eligible:
            if self.target_last is not None and self.state in (
                    'UNKNOWN', 'FOLLOW', 'ENTRY', 'PASS', 'RETURN'):
                observed = self.target_last['track'].observed_ns
                now_ns = self.get_clock().now().nanoseconds
                if 0 <= now_ns-observed <= self.timeout_ns:
                    return self.target_last
            return None
        target = min(eligible, key=lambda row: row['delta'])
        self.target_id = target['track'].identifier
        self.target_last = target
        return target

    def _projected_target(self):
        if self.target_last is None or self.reference is None:
            return None
        track = self.target_last['track']
        source_ns = int(self.tracking.get('source_stamp_ns', 0))
        # The tracker already propagates missed observations to its frame
        # epoch. Age the observation once, then predict only the residual.
        epoch = track.state_source_ns or track.observed_ns
        if not (track.observed_ns <= epoch <= source_ns
                and source_ns - track.observed_ns <= 3_500_000_000):
            return None
        elapsed = (source_ns - epoch) / 1e9
        F = np.eye(4)
        F[0, 2] = elapsed
        F[1, 3] = elapsed
        G = np.array(((0.5*elapsed*elapsed, 0.0),
                      (0.0, 0.5*elapsed*elapsed),
                      (elapsed, 0.0), (0.0, elapsed)))
        covariance = F @ track.covariance @ F.T + G @ (
            np.eye(2) * 1.5**2) @ G.T
        shift = elapsed * track.velocity
        center = track.center + shift
        footprints = tuple(tuple(tuple(np.asarray(point) + shift)
                                 for point in piece)
                           for piece in track.footprints)
        ghost = TrafficTrack(
            track.identifier, center, track.velocity, covariance,
            footprints, track.motion, track.lane_id, source_ns,
            track.confidence)
        index = self._reference_index()
        ego_station = index.project(self.pose[:2])
        station = index.project(center)
        row = sample(index.points, max(
            0.0, min(index.lengths[-1], station)), index.lengths)
        if row is None:
            return None
        point, tangent = row
        normal = np.asarray((-tangent[1], tangent[0]))
        return {
            'track': ghost, 'center': center, 'station': station,
            'delta': station - ego_station,
            'gap': station - ego_station - 3.80 - 0.5*4.93,
            'lateral': float(normal @ (center - np.asarray(point[:2]))),
            'forward_speed': float(np.asarray(tangent) @ track.velocity),
        }

    def _safety_tracks(self):
        tracks = list(self.tracks)
        if self.state in ('ENTRY', 'PASS', 'RETURN'):
            projected = self._projected_target()
            if projected is not None and not any(
                    row.identifier == projected['track'].identifier
                    for row in tracks):
                tracks.append(projected['track'])
            if len(tracks) > 1 and self.locked_pair is not None:
                pair = self.locked_pair
                station = pair.original_index.project(self.pose[:2])
                row = pair.at(max(0., min(pair.length, station)))
                if row is not None:
                    return tuple(associate_vehicle_surfaces(
                        tracks, self.target_id, row['original'][1],
                        self.get_clock().now().nanoseconds))
        return tuple(tracks)

    @staticmethod
    def _following_speed(gap_m, lead_mps, nominal_kmh):
        desired = 8.0 + max(0.0, lead_mps) * 2.0
        if gap_m <= 2.0:
            return 0.0
        command = max(0.0, 3.6 * lead_mps + 0.9 * (gap_m - desired))
        return min(float(nominal_kmh), command)

    def _overtake_speed(self):
        return min(float(self.nominal_kmh), 30.0)

    def _set_state(self, state, reason):
        if state != self.state:
            self.get_logger().info(f'Phase D {self.state}->{state}: {reason}')
        self.state = state
        self.last_reason = reason

    def _base_message(self):
        message = BehaviorPlan()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.module_id = DYNAMIC
        message.generation = self.generation
        message.valid = True
        message.common_stop = False
        message.target_error = 0.0
        message.path.header = message.header
        return message

    def _publish_path(self, points, speed_kmh, control_state, reason):
        if len(points) < 2:
            return False
        message = self._base_message()
        message.active = True
        message.handoff_ready = False
        for point in points:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = float(point[0])
            pose.pose.position.y = float(point[1])
            pose.pose.position.z = float(point[2]) if len(point) > 2 else 0.0
            pose.pose.orientation.w = 1.0
            message.path.poses.append(pose)
        message.target_speed_kmh = float(max(0.0, speed_kmh))
        message.control_state = control_state
        message.reason = reason
        self.publisher.publish(message)
        self.last_path = tuple(points)
        return True

    def _publish_follow(self, target, state='D_FOLLOW'):
        if self.normal is None or len(self.normal.path.poses) < 2:
            return False
        speed = self._following_speed(
            target['gap'], target['forward_speed'], self.normal.target_speed_kmh)
        message = self._base_message()
        message.active = True
        message.handoff_ready = False
        message.path = deepcopy(self.normal.path)
        message.path.header = message.header
        for pose in message.path.poses:
            pose.header = message.header
        message.target_speed_kmh = float(speed)
        message.target_error = float(self.normal.target_error)
        message.control_state = state
        message.reason = 'D_SAFE_FOLLOWING' if speed > 0.05 else 'D_SAFE_STOP'
        self.publisher.publish(message)
        self.last_path = tuple((
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z)
            for pose in message.path.poses)
        return True

    def _publish_stop(self, reason):
        points = self.last_path
        if len(points) < 2 and self.normal is not None:
            points = tuple((
                pose.pose.position.x, pose.pose.position.y,
                pose.pose.position.z) for pose in self.normal.path.poses)
        return self._publish_path(points, 0.0, 'D_SAFE_STOP', reason)

    def _handoff(self, reason):
        message = self._base_message()
        message.active = False
        message.handoff_ready = True
        message.target_speed_kmh = 0.0
        message.control_state = 'NORMAL'
        message.reason = reason
        self.publisher.publish(message)
        self._reset()

    def _reset(self):
        self.state = 'MONITOR'
        self.target_id = None
        self.target_last = None
        self.locked_side = None
        self.locked_pair = None
        self.last_path = ()

    def _pair_distance(self, pair):
        station = max(0.0, min(
            pair.length, pair.original_index.project(self.pose[:2])))
        row = pair.at(station)
        if row is None:
            return math.inf, math.inf, math.inf
        original, tangent = row['original']
        adjacent, _ = row['adjacent']
        heading = math.atan2(tangent[1], tangent[0])
        heading_error = abs(math.atan2(
            math.sin(self.pose[2]-heading), math.cos(self.pose[2]-heading)))
        return (math.dist(self.pose[:2], original[:2]),
                math.dist(self.pose[:2], adjacent[:2]), heading_error)

    def _candidate(self, pairs, mode, speed_kmh):
        base = max(32.0, min(54.0, self.speed_kmh/3.6*2.6))
        lengths = tuple(base + offset for offset in (0.0, 12.0, 24.0, 36.0))
        prediction_speed = max(speed_kmh, min(self.speed_kmh, speed_kmh+10.0))
        candidates = self.planner.candidates(
            pairs, self.pose, mode, lengths, prediction_speed,
            self._safety_tracks(), self.get_clock().now().nanoseconds,
            int(self.tracking['source_stamp_ns']), self.steering_rad,
            best_only=True)
        if not candidates:
            failure = json.dumps(
                self.planner.last_candidate_rejections, sort_keys=True)
            if failure != self.last_candidate_failure:
                self.get_logger().warning(
                    'Phase D candidate rejected: ' + failure)
                self.last_candidate_failure = failure
            return None
        self.last_candidate_failure = None
        return candidates[0]

    def _safe_lane_path(self, pair, lane, speed_kmh):
        # Rejoin the surveyed lane over the prediction distance. A fixed
        # five-metre correction at passing speed can exceed lateral limits.
        pose = self.pose
        speed = max(speed_kmh, self.speed_kmh)
        preview = max(12.0, speed / 3.6 * self.planner.prediction_s)
        reason = 'D_LANE_GEOMETRY_UNSAFE'
        for length in (preview, preview + 8., preview + 16.):
            points = self.planner.lane_path(pair, pose, lane, length)
            geometry, _ = self.planner.geometry(points, pose, speed)
            if not geometry:
                continue
            traffic, _, reason = self.planner.traffic(
                points, pose, speed, self._safety_tracks(),
                self.get_clock().now().nanoseconds,
                int(self.tracking['source_stamp_ns']))
            if traffic:
                return points, reason
        return None, reason

    def _retained_command(self, speed_kmh):
        if len(self.last_path) < 2:
            return None, 'D_RETAINED_PATH_UNAVAILABLE'
        pose, measured = self.pose, self.speed_kmh
        tracks = self._safety_tracks()
        source = int(self.tracking['source_stamp_ns'])
        # When acceleration is blocked, check holding the current speed
        # over the same horizon, including the measured speed in both checks.
        for command in (speed_kmh, measured):
            traffic, _, reason = self.planner.traffic(
                self.last_path, pose, max(command, measured), tracks,
                self.get_clock().now().nanoseconds, source)
            if traffic:
                return command, reason
            if reason != 'D_PREDICTED_TRAFFIC_CONFLICT':
                break
            self.get_logger().warning(
                f'{self.state} target={self.target_id} checked={max(command, measured):.1f} '
                f'{self.planner.last_conflict}', throttle_duration_sec=.4)
            if command <= measured or measured < 3.6:
                break
        return None, reason

    def _return_gap_ready(self, target):
        if target is None:
            return False
        sigma = math.sqrt(max(
            0.0, float(np.linalg.eigvalsh(
                target['track'].covariance[:2, :2]).max())))
        required = (self.return_clearance + 1.12 + 0.5*4.93 + 2.0*sigma)
        return -target['delta'] >= required

    def _plan(self):
        if self.actual_selected == STATIC or self.static_approach:
            if self.state != 'MONITOR' or self.target_id is not None:
                self._reset()
            return
        if not self._inputs_ready():
            if self.state != 'MONITOR' or self.actual_selected == DYNAMIC:
                self._publish_stop('D_INPUT_NOT_CURRENT')
            return
        relations = self._relations()
        target = self._target(relations)

        if self.state == 'MONITOR':
            if target is None or target['delta'] <= 0.0:
                return
            closing = self.speed_kmh/3.6 - target['forward_speed']
            if target['track'].motion == 'UNKNOWN' and target['gap'] <= 40.0:
                self.generation += 1
                self._set_state('UNKNOWN', 'D_UNKNOWN_AHEAD')
            elif (
                target['track'].motion == 'MOVING'
                and target['track'].identifier in self._moving_confirmed
                and target['delta'] <= self.detection_horizon and closing > 0.3
            ):
                self.generation += 1
                self._set_state('FOLLOW', 'D_MOVING_LEAD_CONFIRMED')
                self._publish_follow(target)
                return
            else:
                return

        if self.state == 'UNKNOWN':
            if target is None:
                self._handoff('D_UNKNOWN_CLEARED')
                return
            if target['track'].motion == 'STATIC':
                self._handoff('D_TARGET_CLASSIFIED_STATIC')
                return
            if (target['track'].motion == 'MOVING'
                    and target['track'].identifier in self._moving_confirmed):
                self._set_state('FOLLOW', 'D_TARGET_CLASSIFIED_MOVING')
                self._publish_follow(target)
                return
            else:
                self._publish_follow(target, 'D_UNKNOWN_WAIT')
                return

        if self.state == 'FOLLOW':
            if target is None:
                self._handoff('D_MOVING_TARGET_CLEARED')
                return
            if target['track'].motion == 'STATIC':
                self._handoff('D_TARGET_CLASSIFIED_STATIC')
                return
            if target['track'].motion != 'MOVING':
                self._publish_follow(target, 'D_UNKNOWN_WAIT')
                return
            # Publishing a follow request is not a grant. B may be slowing
            # on the normal path while its static maneuver is being admitted.
            if (self.actual_selected != DYNAMIC or target['forward_speed'] <= .3
                    or target['track'].identifier not in self._moving_confirmed):
                self._publish_follow(target)
                return
            pairs = self.planner.pairs(
                self.reference, self.progress_m, self.current_link)
            speed = self._overtake_speed()
            if target['forward_speed'] >= speed / 3.6:
                self._publish_follow(target)
                return
            # Reserve the pass, the minimum return transition and the
            # validated normal-lane run-out before committing to entry.
            closing = speed / 3.6 - target['forward_speed']
            pass_m = (target['delta'] + self.return_clearance + 1.12 + 2.465
                      + 2.0 * math.sqrt(np.linalg.eigvalsh(
                          target['track'].covariance[:2, :2]).max())) * (speed / 3.6) / closing
            pairs = tuple(pair for pair in pairs if (
                pair.length - max(0., pair.original_index.project(self.pose[:2]))
                >= max(32., pass_m) + 32. + 20.))
            candidate = self._candidate(pairs, 'OUT', speed)
            if candidate is None:
                self._publish_follow(target)
                return
            self.locked_side = candidate.side
            self.locked_pair = candidate.pair
            self.transition_m = candidate.transition_m
            self._set_state('ENTRY', 'D_SAFE_ENTRY_SELECTED')
            self._publish_path(
                candidate.points, speed, 'D_ENTRY',
                f'D_ENTRY_{candidate.side.upper()}')
            return

        pair = self.locked_pair
        if pair is None:
            self._publish_stop('D_LEGAL_ADJACENT_LANE_LOST')
            return
        speed = self._overtake_speed()
        if self.state == 'RETURN':
            # Keep the speed used to validate the return, subject to the
            # current nominal limit and all manager caps.
            speed = min(self.return_speed_kmh, float(self.nominal_kmh))

        if self.state == 'ENTRY':
            original_d, adjacent_d, _ = self._pair_distance(pair)
            if adjacent_d <= 0.70 and adjacent_d < original_d:
                self._set_state('PASS', 'D_ADJACENT_LANE_REACHED')
            else:
                speed, reason = self._retained_command(speed)
                if speed is None:
                    self._publish_stop(reason)
                else:
                    self._publish_path(
                        self.last_path, speed, 'D_ENTRY',
                        f'D_ENTRY_{self.locked_side.upper()}')
                return

        if self.state == 'PASS':
            if self._return_gap_ready(target):
                candidate = self._candidate((pair,), 'IN', speed)
                if candidate is not None:
                    self.transition_m = candidate.transition_m
                    self.return_speed_kmh = speed
                    self._set_state('RETURN', 'D_RETURN_GAP_CONFIRMED')
                    self._publish_path(
                        candidate.points, speed, 'D_RETURN',
                        'D_RETURN_TO_ORIGINAL')
                    return
            command, reason = self._retained_command(speed)
            if command is not None:
                self._publish_path(
                    self.last_path, command, 'D_PASS', 'D_PASSING')
                return
            if reason != 'SHORT_PREDICTION_PATH':
                self._publish_stop(reason)
                return
            points, reason = self._safe_lane_path(pair, 'adjacent', speed)
            if points is None:
                self._publish_stop(reason)
            else:
                self._publish_path(points, speed, 'D_PASS', 'D_PASSING')
            return

        if self.state == 'RETURN':
            original_d, _, heading_error = self._pair_distance(pair)
            if original_d <= 0.35 and heading_error <= 0.12217304763960307:
                normal_current = (
                    self.normal is not None and self.normal_receipt is not None
                    and 0 <= time.monotonic_ns()-self.normal_receipt
                    <= self.timeout_ns)
                if normal_current:
                    self._handoff('D_OVERTAKE_COMPLETE')
                else:
                    self._publish_stop('D_WAIT_FRESH_NORMAL_HANDOFF')
                return
            speed, reason = self._retained_command(speed)
            if speed is None:
                self._publish_stop(reason)
            else:
                self._publish_path(
                    self.last_path, speed, 'D_RETURN',
                    'D_RETURN_TO_ORIGINAL')


def main(args=None):
    rclpy.init(args=args)
    node = DynamicBehaviorNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
