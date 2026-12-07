"""Independent Phase D calculations; no ROS or vehicle-command publisher."""

from dataclasses import dataclass
import math
from types import SimpleNamespace

import numpy as np
from shapely.geometry import LineString, Polygon

from edgenode_dynamic_tracking.kinematics import closing_ttc
from edgenode_planning.avoidance_geometry import swept_body
from edgenode_planning.dynamic_traffic import following_speed_kmh
from edgenode_planning.lane_geometry import LanePair, PolylineIndex, sample
from edgenode_planning.lattice_path import curvatures, heading_error
from edgenode_planning.vehicle_geometry import morai_sonata_collision_envelope

from .fixed_path_work import control_local_path
from .lane_clearance import clearance_pair, parallel_clearance
from .rear_tracking import complete_rear_surfaces
from .return_safety import return_clearance
from .traffic import assess, rectangle
from .trajectory import APPROACH_M, extend_return, maneuver, transition_length


def rear_entry_reservation(
    entry_distance_m, initial_speed_kmh, entry_speed_kmh,
    maximum_rear_speed_kmh, minimum_gap_m,
):
    """Rear distance that covers the existing 0.8 m/s² entry model."""
    values = (
        entry_distance_m, initial_speed_kmh, entry_speed_kmh,
        maximum_rear_speed_kmh, minimum_gap_m)
    if (
        any(not isinstance(value, (int, float)) or isinstance(value, bool)
            or not math.isfinite(value) for value in values)
        or entry_distance_m <= 0.0 or initial_speed_kmh < 0.0
        or entry_speed_kmh <= 0.0 or maximum_rear_speed_kmh <= 0.0
        or minimum_gap_m <= 0.0
    ):
        raise ValueError('D_INVALID_REAR_ENTRY_RESERVATION')
    entry_mps = entry_speed_kmh / 3.6
    initial_mps = min(entry_mps, initial_speed_kmh / 3.6)
    acceleration_penalty_s = (
        (entry_mps - initial_mps) ** 2 / (2.0 * 0.8 * entry_mps))
    duration_s = entry_distance_m / entry_mps + acceleration_penalty_s
    maximum_rear_travel_m = maximum_rear_speed_kmh / 3.6 * duration_s
    closure_m = max(0.0, maximum_rear_travel_m - entry_distance_m)
    rear_distance_m = 2.0 * math.ceil(
        (minimum_gap_m + closure_m) / 2.0)
    return {
        'rear_distance_m': rear_distance_m,
        'entry_distance_m': entry_distance_m,
        'entry_duration_s': duration_s,
        'initial_speed_kmh': initial_mps * 3.6,
        'planned_entry_speed_kmh': entry_speed_kmh,
        'acceleration_time_penalty_s': acceleration_penalty_s,
        'maximum_rear_travel_m': maximum_rear_travel_m,
    }


def clearance_offsets_for_selection(offsets, proven_maximum_m=0.6):
    """Try the proven D lateral domain before optional wider extensions."""
    proven = sorted(
        (value for value in offsets if value <= proven_maximum_m),
        reverse=True)
    extensions = sorted(
        value for value in offsets if value > proven_maximum_m)
    return tuple(proven + extensions)


def prediction_lane_relevant(
    track, path_points, lane_ids, corridor_margin_m, reach_m,
):
    """Keep uncertain tracks unless exact-source MGeo proves irrelevance."""
    evidence = track.get('d_map_lane_evidence')
    source_ns = track.get('state_source_ns')
    if (
        not isinstance(evidence, dict)
        or evidence.get('evidence') != 'CURRENT_SOURCE_FOOTPRINT_MGEO_LINK'
        or evidence.get('source_stamp_ns') != source_ns
        or track.get('observed_ns') != source_ns
        or track.get('missed') is not False
        or evidence.get('c_lane_membership_flag_used') is not False
    ):
        return True
    link_id = evidence.get('link_id')
    if link_id in lane_ids:
        return True
    lane_points = evidence.get('lane_points')
    center = track.get('center_xy')
    if (
        not lane_points or len(lane_points) < 2
        or not path_points or len(path_points) < 2
        or not isinstance(center, (list, tuple)) or len(center) != 2
    ):
        return True
    try:
        index = PolylineIndex(lane_points)
        station = max(0.0, min(
            index.lengths[-1], index.project(center)))
        start = max(0.0, station - reach_m)
        end = min(index.lengths[-1], station + reach_m)
        if end - start <= 1e-6:
            return True
        first = sample(lane_points, start)[0]
        last = sample(lane_points, end)[0]
        local = [first]
        local.extend(
            point for distance_m, point in zip(index.lengths, lane_points)
            if start < distance_m < end)
        local.append(last)
        distance_m = LineString(
            [point[:2] for point in local]).distance(LineString(
                [point[:2] for point in path_points]))
    except (TypeError, ValueError, OverflowError):
        return True
    return distance_m <= corridor_margin_m


@dataclass(frozen=True)
class DynamicOvertakeConfig:
    desired_speed_kmh: float = 20.0
    entry_speed_kmh: float = 18.0
    maximum_lead_gap_m: float = 65.0
    minimum_relative_speed_mps: float = 1.0
    maximum_lead_lateral_m: float = 1.0
    maximum_heading_error_rad: float = math.radians(30.0)
    maximum_lateral_speed_mps: float = 0.75
    maximum_condition_heading_error_rad: float = math.radians(8.0)
    maximum_condition_lateral_speed_mps: float = 0.3
    minimum_track_frames: int = 25
    maximum_motion_sigma_mps: float = 0.3
    return_gap_m: float = 8.0
    # Preserve the completed Phase-D split: measured/fixed solids keep the
    # 0.25 m obstacle clearance while map boundaries reserve the independent
    # 0.15 m tracking allowance.  Timed traffic therefore retains the stated
    # 0.40 m live collision-and-tracking contract.
    obstacle_margin_m: float = 0.25
    tracking_margin_m: float = 0.15
    lateral_acceleration_limit_mps2: float = 1.2
    max_wheel_angle_rad: float = 0.610865
    max_front_steer_normalized: float = 0.70
    control_horizon_m: float = 80.0
    handoff_lateral_m: float = 0.15
    handoff_heading_rad: float = math.radians(8.0)
    rear_maximum_speed_kmh: float = 30.0
    rear_minimum_gap_m: float = 12.0
    rear_source_sync_s: float = 0.2
    return_extension_m: float = 5.0
    candidate_evaluation_period_s: float = 0.5
    lane_clearance_offsets_m: tuple = (
        0.0, 0.2, 0.35, 0.5, 0.6, 0.65, 0.7, 0.75, 0.8)

    def __post_init__(self):
        scalars = (
            self.desired_speed_kmh, self.entry_speed_kmh,
            self.maximum_lead_gap_m, self.minimum_relative_speed_mps,
            self.maximum_lead_lateral_m, self.maximum_heading_error_rad,
            self.maximum_lateral_speed_mps, self.maximum_motion_sigma_mps,
            self.maximum_condition_heading_error_rad,
            self.maximum_condition_lateral_speed_mps,
            self.return_gap_m, self.obstacle_margin_m,
            self.tracking_margin_m, self.lateral_acceleration_limit_mps2,
            self.max_wheel_angle_rad, self.max_front_steer_normalized,
            self.control_horizon_m, self.handoff_lateral_m,
            self.handoff_heading_rad, self.rear_maximum_speed_kmh,
            self.rear_minimum_gap_m, self.rear_source_sync_s,
            self.return_extension_m, self.candidate_evaluation_period_s)
        if (
            any(not isinstance(value, (int, float)) or isinstance(value, bool)
                or not math.isfinite(value) or value <= 0.0
                for value in scalars)
            or type(self.minimum_track_frames) is not int
            or self.minimum_track_frames < 5
            or not self.entry_speed_kmh <= self.desired_speed_kmh <= 20.0
            or not 0.0 < self.max_front_steer_normalized <= 1.0
            or not self.lane_clearance_offsets_m
            or any(not 0.0 <= value <= 0.8
                   for value in self.lane_clearance_offsets_m)
        ):
            raise ValueError('invalid Phase D configuration')


@dataclass(frozen=True)
class LeadVehicle:
    track: dict
    gap_m: float
    station_m: float
    lateral_m: float
    forward_speed_mps: float
    relative_speed_mps: float
    ttc_s: float


@dataclass(frozen=True)
class DynamicManeuver:
    pair: LanePair
    geometry: dict
    initial_pose: tuple
    initial_curvature: float
    lead_id: int
    tracker_session_id: str
    clearance_offset_m: float
    rear_proof: dict
    parallel_proof: dict
    timed_proof: dict
    minimum_fixed_clearance_m: float


def materialize_reference_pair(reference_pair, spacing_m=0.5):
    """Convert B's live-A correspondence to the retained D LanePair API."""
    if (
        reference_pair is None
        or not math.isfinite(spacing_m)
        or spacing_m <= 0.0
        or reference_pair.length <= spacing_m
    ):
        raise ValueError('valid live reference pair required')
    original, adjacent = [], []
    station = 0.0
    while station < reference_pair.length - 1e-9:
        row = reference_pair.at(station)
        if row is None:
            raise ValueError('D lane correspondence unavailable')
        original.append(tuple(row['original'][0]))
        adjacent.append(tuple(row['adjacent'][0]))
        station += spacing_m
    row = reference_pair.at(reference_pair.length)
    if row is None:
        raise ValueError('D lane correspondence unavailable')
    original.append(tuple(row['original'][0]))
    adjacent.append(tuple(row['adjacent'][0]))
    ids = list(reference_pair.ids)
    section_ends = [reference_pair.length] * len(ids)
    pair = LanePair(
        original, adjacent, ids, reference_pair.side, section_ends)
    # The live pair intentionally starts at A's current progress. Rear proof
    # must nevertheless follow the actual MGeo adjacent lane behind Ego,
    # rather than extrapolating that forward-only materialization as a line.
    pair.rear_native_adjacent = tuple(
        tuple(point) for point in reference_pair._adjacent_index.points)
    return pair


class DynamicOvertakePlanner:
    """Select, follow and pass one source-time MOVING lead."""

    def __init__(self, config=None, body=None):
        self.config = config or DynamicOvertakeConfig()
        self.body = body or morai_sonata_collision_envelope()

    @property
    def front_extent_m(self):
        return (
            self.body.rear_axle_from_pose_forward_m
            + self.body.wheelbase_m + self.body.front_overhang_m)

    def select_lead(
        self, reference, pose, ego_speed_kmh, tracks, *, now_ns, source_ns,
    ):
        age = (now_ns - source_ns) / 1e9 if type(source_ns) is int else math.inf
        if (
            len(reference) < 2
            or not -0.05 <= age <= 0.6
            or not math.isfinite(ego_speed_kmh)
            or ego_speed_kmh < 0.0
        ):
            return None, {'reason': 'D_TRACKING_SOURCE_UNAVAILABLE'}
        index = PolylineIndex(reference)
        ego_station = index.project(pose[:2])
        candidates = []
        rejected = []
        for track in tracks:
            identifier = track.get('id')
            reason = None
            if (
                track.get('motion') != 'MOVING'
                or track.get('usable') is not True
                or track.get('velocity_valid') is not True
                or track.get('missed') is not False
            ):
                reason = 'NOT_CURRENT_MOVING'
            elif (
                type(track.get('observed_ns')) is not int
                or track.get('observed_ns') != source_ns
                or track.get('state_source_ns') != source_ns
            ):
                reason = 'SOURCE_IDENTITY_MISMATCH'
            elif int(track.get('frames', 0)) < self.config.minimum_track_frames:
                reason = 'VELOCITY_WARMUP'
            sigma = track.get('motion_sigma_mps')
            if reason is None and (
                not isinstance(sigma, (int, float))
                or isinstance(sigma, bool)
                or not math.isfinite(sigma)
                or sigma > self.config.maximum_motion_sigma_mps
            ):
                reason = 'MOTION_UNCERTAINTY'
            try:
                center = np.asarray(track['center_xy'], dtype=float)
                velocity = np.asarray(track['velocity_xy_mps'], dtype=float)
                length = float(track['vehicle_length_model_m'])
                width = float(track['vehicle_width_model_m'])
                finite = (
                    center.shape == (2,) and velocity.shape == (2,)
                    and np.isfinite(center).all() and np.isfinite(velocity).all()
                    and math.isfinite(length) and math.isfinite(width)
                    and length > 0.0 and width > 0.0)
            except (KeyError, TypeError, ValueError, OverflowError):
                finite = False
            if reason is None and not finite:
                reason = 'INVALID_TRACK_GEOMETRY'
            if reason is not None:
                rejected.append({'id': identifier, 'reason': reason})
                continue
            station = index.project(center)
            point, tangent = sample(
                reference, max(0.0, min(index.lengths[-1], station)))
            tangent = np.asarray(tangent, dtype=float)
            normal = np.array((-tangent[1], tangent[0]))
            lateral = float(normal @ (center - np.asarray(point[:2])))
            forward_speed = float(tangent @ velocity)
            lateral_speed = float(normal @ velocity)
            track_heading = math.atan2(velocity[1], velocity[0])
            path_heading = math.atan2(tangent[1], tangent[0])
            heading_error_rad = abs(heading_error(track_heading, path_heading))
            gap = (
                station - ego_station - length / 2.0 - self.front_extent_m)
            relative = ego_speed_kmh / 3.6 - forward_speed
            if not 0.0 < gap <= self.config.maximum_lead_gap_m:
                reason = 'NOT_FORWARD_BLOCKING_RANGE'
            elif abs(lateral) > self.config.maximum_lead_lateral_m:
                reason = 'OUTSIDE_CURRENT_PATH_CORRIDOR'
            elif heading_error_rad > self.config.maximum_heading_error_rad:
                reason = 'ROAD_DIRECTION_UNPROVEN'
            elif abs(lateral_speed) > self.config.maximum_lateral_speed_mps:
                reason = 'LATERAL_MOTION_UNPROVEN'
            elif forward_speed <= 0.3:
                reason = 'FORWARD_MOTION_UNPROVEN'
            if reason is not None:
                rejected.append({'id': identifier, 'reason': reason})
                continue
            conditioned = dict(track)
            if (
                heading_error_rad
                <= self.config.maximum_condition_heading_error_rad
                and abs(lateral_speed)
                <= self.config.maximum_condition_lateral_speed_mps
            ):
                conditioned['d_map_motion_condition'] = {
                    'evidence': 'CURRENT_SOURCE_MAP_PROJECTION',
                    'source_stamp_ns': source_ns,
                    'path_heading_rad': path_heading,
                    'heading_error_rad': heading_error_rad,
                    'lateral_offset_m': lateral,
                    'lateral_speed_mps': lateral_speed,
                    'forward_speed_mps': forward_speed,
                    'forward_motion_proven': forward_speed > 0.3,
                    'direction_aligned': True,
                    'lateral_motion_bounded': True,
                    'history_velocity_uncertainty_bounded': True,
                    'history_velocity_sigma_mps': float(sigma),
                    'history_frames': int(track['frames']),
                    'legacy_flag_used': False,
                }
            candidates.append(LeadVehicle(
                track=conditioned, gap_m=gap, station_m=station,
                lateral_m=lateral, forward_speed_mps=forward_speed,
                relative_speed_mps=relative,
                ttc_s=closing_ttc(
                    gap, ego_speed_kmh / 3.6, forward_speed)))
        lead = min(candidates, key=lambda row: row.gap_m) if candidates else None
        return lead, {
            'reason': 'D_MOVING_LEAD' if lead else 'D_NO_MOVING_LEAD',
            'lead_id': None if lead is None else lead.track['id'],
            'rejected': rejected,
        }

    def following_speed_kmh(self, lead, desired_kmh):
        return following_speed_kmh(
            lead.gap_m, lead.forward_speed_mps * 3.6, desired_kmh)

    def preparation_follow_speed_kmh(
        self, lead, desired_kmh, pairs, pose,
    ):
        """Preserve the gap consumed before the Quintic reaches its lane.

        Ordinary following uses the retained Phase-A traffic policy unchanged.
        While D is proving a pass, its fixed approach and lane-transition
        distance are already known.  Reserve the relative closure over that
        interval so candidate search does not make its own timed proof
        impossible.  The retained following command remains the upper safety
        bound, so an already-small ordinary following gap is never relaxed.
        """
        normal = self.following_speed_kmh(lead, desired_kmh)
        if not pairs:
            return normal
        try:
            transition_m = max(
                transition_length(pair, pose, desired_kmh)
                for pair in pairs.values())
        except (TypeError, ValueError, OverflowError):
            return normal
        entry_mps = self.config.entry_speed_kmh / 3.6
        closure_mps = max(0.0, entry_mps - lead.forward_speed_mps)
        preparation_s = (APPROACH_M + transition_m) / entry_mps
        reserve_m = closure_mps * preparation_s
        prepared = following_speed_kmh(
            lead.gap_m - reserve_m,
            lead.forward_speed_mps * 3.6, desired_kmh)
        return min(
            normal, max(lead.forward_speed_mps * 3.6, prepared))

    def rear_clearance(
        self, pair, pose, ego_speed_kmh, rear_evidence, rear_tracks,
        *, now_ns,
    ):
        source_ns = rear_evidence.get('source_ns')
        ray = rear_evidence.get('ray')
        source_pose = rear_evidence.get('ego_source_pose')
        source_age_s = (
            (now_ns - source_ns) / 1e9
            if type(source_ns) is int else None)
        if (
            ray is None or source_pose is None or type(source_ns) is not int
            or not -0.05 <= source_age_s <= 0.6
        ):
            return {
                'proven': False, 'reason': 'D_RAW_REAR_PAIR_UNAVAILABLE',
                'source_age_s': source_age_s,
                'ray_present': ray is not None,
                'source_pose_present': source_pose is not None,
            }
        rear_source = rear_evidence.get('tracking_source_ns')
        tracking_age_s = (
            (now_ns - rear_source) / 1e9
            if type(rear_source) is int else None)
        source_delta_s = (
            abs(rear_source - source_ns) / 1e9
            if type(rear_source) is int else None)
        if (
            type(rear_source) is not int
            or source_delta_s > self.config.rear_source_sync_s
            or not -0.05 <= tracking_age_s <= 0.6
            or rear_evidence.get('tracking_ready') is not True
        ):
            return {
                'proven': False, 'reason': 'D_REAR_TRACKING_UNAVAILABLE',
                'source_age_s': source_age_s,
                'tracking_age_s': tracking_age_s,
                'source_delta_s': source_delta_s,
            }
        station = max(0.0, min(
            pair.original_index.lengths[-1],
            pair.original_index.project(pose[:2])))
        point, tangent = sample(pair.original, station)
        rear_points = getattr(
            pair, 'rear_native_adjacent', pair.adjacent)
        rear_index = PolylineIndex(rear_points)
        rear_station = max(0.0, min(
            rear_index.lengths[-1], rear_index.project(point[:2])))
        offset = float(getattr(pair, 'clearance_offset_m', 0.0))
        side_sign = 1.0 if pair.side == 'left' else -1.0
        entry_distance = (
            APPROACH_M
            + transition_length(pair, pose, self.config.desired_speed_kmh))
        reservation = rear_entry_reservation(
            entry_distance, max(0.0, ego_speed_kmh),
            self.config.entry_speed_kmh,
            self.config.rear_maximum_speed_kmh,
            self.config.rear_minimum_gap_m)
        duration = reservation['entry_duration_s']
        rear_distance = reservation['rear_distance_m']
        rows = []
        source_forward = np.array((
            math.cos(source_pose[2]), math.sin(source_pose[2])))
        source_left = np.array((-source_forward[1], source_forward[0]))
        offset_x = float(rear_evidence.get('offset_x_m', 0.431))
        offset_y = float(rear_evidence.get('offset_y_m', 0.0))
        for distance_m in np.arange(2.0, rear_distance + 1.0, 2.0):
            target_station = rear_station - distance_m
            if target_station < 0.0:
                target_point, target_tangent = sample(rear_points, 0.0)
                center = (
                    np.asarray(target_point[:2])
                    + target_station * np.asarray(target_tangent))
            else:
                target_point, target_tangent = sample(
                    rear_points, target_station)
                center = np.asarray(target_point[:2])
            target_tangent = np.asarray(target_tangent)
            center += side_sign * offset * np.array((
                -target_tangent[1], target_tangent[0]))
            heading = math.atan2(target_tangent[1], target_tangent[0])
            if not rear_evidence['road'].covers(rectangle(
                    center, heading, 4.93, self.body.width_m)):
                return {
                    'proven': False,
                    'reason': 'D_REAR_SURVEYED_ROAD_UNPROVEN',
                    **reservation,
                    'failed_distance_m': float(distance_m),
                    'failed_station_m': float(target_station),
                    'failed_center_xy': list(map(float, center)),
                    'native_length_m': float(rear_index.lengths[-1]),
                    'native_ego_station_m': float(rear_station),
                }
            for lateral_m in (-self.body.width_m / 2.0, 0.0,
                              self.body.width_m / 2.0):
                world = center + lateral_m * np.array((
                    -target_tangent[1], target_tangent[0]))
                delta = world - np.asarray(source_pose[:2])
                sensor_xy = (
                    float(delta @ source_forward) - offset_x,
                    float(delta @ source_left) - offset_y)
                proof = ray.support(sensor_xy, now_ns=now_ns)
                rows.append(proof)
        if not rows or not all(row['proven'] for row in rows):
            return {
                'proven': False,
                'reason': 'D_REAR_RAW_RAY_COVERAGE_UNPROVEN',
                **reservation,
                'targets': len(rows),
                'supported': sum(row['proven'] for row in rows),
            }

        observations = []
        track_by_observation = {}
        for track in rear_tracks:
            footprints = track.get('footprints')
            if not footprints:
                continue
            observation = SimpleNamespace(footprints=tuple(
                tuple(tuple(point) for point in piece) for piece in footprints))
            observations.append(observation)
            track_by_observation[id(observation)] = track
        complete, clipped = complete_rear_surfaces(
            observations, source_pose, offset_x)
        complete_ids = {id(row) for row in complete}
        clipped_ids = {id(row) for row in clipped}
        traffic_checks = []
        for observation in observations:
            track = track_by_observation[id(observation)]
            center = np.asarray(track.get('center_xy'), dtype=float)
            track_station = rear_index.project(center)
            point, lane_tangent = sample(
                rear_points,
                max(0.0, min(rear_index.lengths[-1], track_station)))
            lane_tangent = np.asarray(lane_tangent)
            lane_normal = np.array((-lane_tangent[1], lane_tangent[0]))
            point = np.asarray(point[:2]) + side_sign * offset * lane_normal
            lateral = abs(float(
                lane_normal @ (center - point)))
            if lateral > 1.5:
                continue
            relation = rear_station - track_station
            if relation < 0.0 or relation > rear_distance + 5.0:
                continue
            row = {
                'id': track.get('id'), 'rear_gap_m': relation,
                'lateral_m': lateral,
                'complete_surface': id(observation) in complete_ids,
            }
            traffic_checks.append(row)
            if id(observation) in clipped_ids:
                return {
                    'proven': False,
                    'reason': 'D_REAR_TRACK_CLIPPED_AT_ROI',
                    'track': row,
                }
            if (
                track.get('usable') is not True
                or track.get('missed') is not False
                or track.get('motion') == 'UNKNOWN'
            ):
                return {
                    'proven': False,
                    'reason': 'D_REAR_MOTION_UNPROVEN',
                    'track': row,
                }
            velocity = np.asarray(track['velocity_xy_mps'], dtype=float)
            forward_speed = float(lane_tangent @ velocity)
            covariance = np.asarray(track['covariance'], dtype=float)
            velocity_sigma = 2.0 * math.sqrt(max(
                0.0, float(lane_tangent @ covariance[2:, 2:] @ lane_tangent)))
            rear_travel = max(0.0, forward_speed + velocity_sigma) * duration
            future_gap = relation - max(0.0, rear_travel - entry_distance)
            row.update(
                forward_speed_mps=forward_speed,
                velocity_sigma_2s_mps=velocity_sigma,
                future_gap_m=future_gap)
            if future_gap < self.config.rear_minimum_gap_m:
                return {
                    'proven': False,
                    'reason': 'D_REAR_APPROACH_CONFLICT',
                    'track': row,
                }
        return {
            'proven': True,
            'reason': 'D_REAR_RAW_AND_TRACKED_CLEAR',
            **reservation,
            'targets': len(rows),
            'supported': len(rows),
            'traffic_checks': traffic_checks,
            'empty_track_list_grants_no_permission': True,
            'raw_ray_support_is_permission_basis': True,
        }

    def build_maneuver(
        self, pairs, pose, curvature, ego_speed_kmh, lead, tracks,
        raw_obstacles, fixed_obstacles, road, boundary_reason,
        rear_evidence, rear_tracks, *, now_ns, source_ns,
        tracker_session_id, search_cursor=0,
    ):
        # Admission is about the speed available while passing, not the
        # instantaneous Ego speed after safe following has already matched a
        # slow lead.  The latter made a valid 20 km/h pass impossible exactly
        # when longitudinal following had done its job.  The retained D ODD
        # instead proves that the configured passing speed exceeds the
        # source-time lead estimate by the required margin.
        passing_margin_mps = (
            self.config.desired_speed_kmh / 3.6
            - lead.forward_speed_mps)
        if passing_margin_mps < self.config.minimum_relative_speed_mps:
            return None, {
                'reason': 'D_NO_POSITIVE_PASSING_SPEED',
                'passing_margin_mps': passing_margin_mps,
            }
        opportunities = [
            (side, native_pair, offset)
            for side, native_pair in pairs.items()
            for offset in clearance_offsets_for_selection(
                self.config.lane_clearance_offsets_m)]
        if type(search_cursor) is not int or search_cursor < 0:
            search_cursor = 0
        ready_candidates = []
        best_check = None
        for side, native_pair, offset in opportunities:
            check = {'side': side, 'clearance_offset_m': offset}
            try:
                pair = clearance_pair(
                    native_pair, offset,
                    maximum_offset_m=max(
                        self.config.lane_clearance_offsets_m))
                source_age = max(
                    0.0, min(0.6, (now_ns - source_ns) / 1e9))
                parallel = parallel_clearance(
                    pair, lead.track, self.body, source_age)
            except (KeyError, TypeError, ValueError, OverflowError):
                check['reason'] = 'D_PARALLEL_CLEARANCE_INVALID'
                continue
            check['parallel'] = parallel
            if (
                best_check is None
                or parallel['minimum_gap_m']
                > best_check['parallel']['minimum_gap_m']
            ):
                best_check = check
            if not parallel['proven']:
                check['reason'] = 'D_PARALLEL_CLEARANCE_UNPROVEN'
                continue
            if not parallel['selection_ready']:
                check['reason'] = 'D_PARALLEL_SELECTION_RESERVE_UNPROVEN'
                continue
            ready_candidates.append((check, pair, offset, parallel))
        side_order = {side: index for index, side in enumerate(pairs)}
        ready_candidates.sort(key=lambda row: (
            side_order.get(row[0]['side'], len(side_order)), row[2]))
        selected_index = (
            search_cursor % len(ready_candidates)
            if ready_candidates else 0)
        next_cursor = (
            (selected_index + 1) % len(ready_candidates)
            if ready_candidates else 0)
        selected_candidates = (
            ready_candidates[selected_index:selected_index + 1]
            if ready_candidates else ())
        checks = (
            [selected_candidates[0][0]] if selected_candidates
            else ([best_check] if best_check is not None else []))
        for check, pair, offset, parallel in selected_candidates:
            rear = self.rear_clearance(
                pair, pose, ego_speed_kmh, rear_evidence, rear_tracks,
                now_ns=now_ns)
            check['rear'] = rear
            if not rear['proven']:
                check['reason'] = rear['reason']
                if rear['reason'] in (
                    'D_RAW_REAR_PAIR_UNAVAILABLE',
                    'D_REAR_TRACKING_UNAVAILABLE',
                ):
                    next_cursor = selected_index
                    break
                continue
            try:
                geometry = maneuver(
                    pair, pose, curvature, self.config.desired_speed_kmh,
                    lead.track, self.body,
                    return_gap_m=self.config.return_gap_m,
                    minimum_handoff_tail_m=20.0,
                    initial_speed_kmh=ego_speed_kmh,
                    entry_speed_kmh=self.config.entry_speed_kmh)
            except (KeyError, TypeError, ValueError, OverflowError) as error:
                check['reason'] = str(error)
                check['context'] = getattr(error, 'context', {})
                continue
            safety = self.path_safety(
                geometry['points'], pose, raw_obstacles, fixed_obstacles,
                road, boundary_reason)
            check['path_safety'] = safety
            if not safety['ready']:
                check['reason'] = safety['reason']
                continue
            prediction_tracks = self._prediction_tracks(
                tracks, conditioned=lead.track,
                path_points=geometry['points'], pair=pair)
            timed = assess(
                geometry['points'], pose,
                max(ego_speed_kmh, self.config.desired_speed_kmh),
                prediction_tracks, self.body, now_ns=now_ns,
                source_ns=source_ns,
                minimum_speed_kmh=min(
                    ego_speed_kmh, self.config.entry_speed_kmh),
                margin_m=(
                    self.config.obstacle_margin_m
                    + self.config.tracking_margin_m))
            check['timed'] = timed
            if not timed['ready']:
                check['reason'] = timed['reason']
                continue
            return DynamicManeuver(
                pair=pair, geometry=geometry,
                initial_pose=pose, initial_curvature=curvature,
                lead_id=int(lead.track['id']),
                tracker_session_id=tracker_session_id,
                clearance_offset_m=offset,
                rear_proof=rear, parallel_proof=parallel,
                timed_proof=timed,
                minimum_fixed_clearance_m=safety['minimum_clearance_m'],
            ), {
                'reason': 'D_MANEUVER_READY', 'checks': checks,
                'search_cursor': selected_index,
                'next_search_cursor': next_cursor,
                'candidate_opportunity_count': len(opportunities),
                'ready_candidate_count': len(ready_candidates),
            }
        return None, {
            'reason': 'D_PASSING_UNPROVEN', 'checks': checks,
            'search_cursor': selected_index,
            'next_search_cursor': next_cursor,
            'candidate_opportunity_count': len(opportunities),
            'ready_candidate_count': len(ready_candidates),
        }

    def path_safety(
        self, points, pose, raw_obstacles, fixed_obstacles, road,
        boundary_reason,
    ):
        try:
            curvature = tuple(map(abs, curvatures(points)))
        except (TypeError, ValueError, OverflowError):
            return {'ready': False, 'reason': 'D_INVALID_PATH_CURVATURE'}
        maximum_curvature = max(curvature, default=0.0)
        steering_limit = math.tan(
            self.config.max_wheel_angle_rad
            * self.config.max_front_steer_normalized) / self.body.wheelbase_m
        lateral_acceleration = (
            (self.config.desired_speed_kmh / 3.6) ** 2 * maximum_curvature)
        if maximum_curvature > steering_limit + 1e-9:
            return {'ready': False, 'reason': 'D_STEERING_LIMIT'}
        if lateral_acceleration > self.config.lateral_acceleration_limit_mps2 + 1e-9:
            return {'ready': False, 'reason': 'D_LATERAL_ACCELERATION_LIMIT'}
        poses = self._poses(points)
        if poses is None:
            return {'ready': False, 'reason': 'D_INVALID_PATH_POSES'}
        current_body = Polygon(swept_body(
            self.body, pose, pose, margin=self.config.obstacle_margin_m))
        if any(current_body.intersects(obstacle) for obstacle in raw_obstacles):
            return {
                'ready': False, 'reason': 'D_CURRENT_RAW_BODY_CONFLICT'}
        minimum = math.inf
        for segment_index, (first, second) in enumerate(
                zip(poses, poses[1:])):
            obstacle_solid = swept_body(
                self.body, first, second, margin=self.config.obstacle_margin_m)
            map_solid = swept_body(
                self.body, first, second,
                margin=self.config.tracking_margin_m)
            shape = Polygon(obstacle_solid)
            if not road.covers(map_solid):
                return {
                    'ready': False, 'reason': 'D_ROAD_CONTAINMENT',
                    'segment_index': segment_index,
                    'segment_xy': list(map(float, second[:2])),
                }
            boundary = boundary_reason(map_solid)
            if boundary:
                return {
                    'ready': False, 'reason': 'D_PHYSICAL_BOUNDARY',
                    'boundary_reason': boundary,
                    'segment_index': segment_index,
                    'segment_xy': list(map(float, second[:2])),
                }
            for obstacle in fixed_obstacles:
                if shape.intersects(obstacle):
                    return {'ready': False, 'reason': 'D_FIXED_OBSTACLE_CONFLICT'}
                minimum = min(minimum, shape.distance(obstacle))
        return {
            'ready': True,
            'reason': 'D_PATH_GEOMETRY_CLEAR',
            'maximum_curvature_1pm': maximum_curvature,
            'lateral_acceleration_mps2': lateral_acceleration,
            'steering_limit_1pm': steering_limit,
            'minimum_clearance_m': (
                None if not math.isfinite(minimum) else minimum),
            'raw_current_body_checked': True,
            'moving_future_checked_by_timed_prediction': True,
            'obstacle_margin_m': self.config.obstacle_margin_m,
            'map_tracking_margin_m': self.config.tracking_margin_m,
            'live_collision_and_tracking_margin_m': (
                self.config.obstacle_margin_m
                + self.config.tracking_margin_m),
        }

    def validate_live(
        self, maneuver_plan, pose, ego_speed_kmh, tracks, raw_obstacles,
        fixed_obstacles, road, boundary_reason, *, now_ns, source_ns,
    ):
        points = maneuver_plan.geometry['points']
        # The immutable maneuver was already checked over its complete path at
        # admission (and again when a return extension is created).  Repeating
        # those map and boundary queries over the complete suffix on every
        # 10 Hz source frame starves the atomic BehaviorPlan watchdog.  The
        # completed Phase-D implementation instead rechecked the currently
        # controllable three-second window while retaining the full immutable
        # admission proof.  Twenty metres is the lower bound at the D ODD and
        # remains well beyond the physical 20 km/h stopping distance.
        horizon_m = max(20.0, max(0.0, ego_speed_kmh) / 3.6 * 3.0)
        try:
            remaining = tuple(control_local_path(points, pose, horizon_m))
        except ValueError:
            return {'ready': False, 'reason': 'D_REMAINING_PATH_UNAVAILABLE'}
        safety = self.live_obstacle_safety(
            remaining, pose, raw_obstacles, fixed_obstacles)
        if not safety['ready']:
            return {'ready': False, 'reason': safety['reason'], 'path': safety}
        timed = assess(
            remaining, pose,
            max(ego_speed_kmh, self.config.desired_speed_kmh),
            self._prediction_tracks(
                tracks,
                conditioned=self._condition_track(
                    maneuver_plan.pair.original,
                    next((track for track in tracks if (
                        track.get('_view', 'main') == 'main'
                        and track.get('id') == maneuver_plan.lead_id)), None),
                    source_ns),
                path_points=remaining, pair=maneuver_plan.pair),
            self.body,
            now_ns=now_ns, source_ns=source_ns,
            minimum_speed_kmh=min(
                ego_speed_kmh, self.config.entry_speed_kmh),
            margin_m=(
                self.config.obstacle_margin_m + self.config.tracking_margin_m))
        return {
            'ready': timed['ready'],
            'reason': timed['reason'],
            'path': safety,
            'timed': timed,
            'live_validation_horizon_m': horizon_m,
            'full_path_admission_proof_retained': True,
            'immutable_map_and_boundary_proof_reused': True,
        }

    def live_obstacle_safety(
        self, points, pose, raw_obstacles, fixed_obstacles,
    ):
        """Recheck source-frame obstacles without repeating immutable proof.

        ``build_maneuver`` proves the complete immutable path against the
        surveyed road, physical boundaries, steering and curvature.  Return
        extension repeats that complete proof.  The node separately checks
        the current measured body against road and boundaries every source
        cycle.  The remaining live work is therefore the current raw body and
        newly observed fixed solids along the controllable path window.
        """
        poses = self._poses(points)
        if poses is None:
            return {'ready': False, 'reason': 'D_INVALID_PATH_POSES'}
        current_body = Polygon(swept_body(
            self.body, pose, pose, margin=self.config.obstacle_margin_m))
        if any(current_body.intersects(obstacle) for obstacle in raw_obstacles):
            return {
                'ready': False, 'reason': 'D_CURRENT_RAW_BODY_CONFLICT'}
        minimum = math.inf
        for first, second in zip(poses, poses[1:]):
            shape = Polygon(swept_body(
                self.body, first, second,
                margin=self.config.obstacle_margin_m))
            for obstacle in fixed_obstacles:
                if shape.intersects(obstacle):
                    return {
                        'ready': False,
                        'reason': 'D_FIXED_OBSTACLE_CONFLICT'}
                minimum = min(minimum, shape.distance(obstacle))
        return {
            'ready': True,
            'reason': 'D_LIVE_OBSTACLES_CLEAR',
            'minimum_clearance_m': (
                None if not math.isfinite(minimum) else minimum),
            'raw_current_body_checked': True,
            'fixed_window_checked': True,
            'immutable_map_and_boundary_proof_reused': True,
        }

    def return_ready(self, maneuver_plan, pose, target, now_ns):
        station = maneuver_plan.pair.original_index.project(pose[:2])
        target = self._condition_track(
            maneuver_plan.pair.original, target,
            target.get('state_source_ns') if isinstance(target, dict) else None)
        proof = return_clearance(
            maneuver_plan.pair.original_index, station,
            self.body, target, now_ns)
        proof['required_gap_m'] = self.config.return_gap_m
        proof['proven'] = bool(
            proof.get('ready')
            and proof.get('conservative_gap_m', -math.inf)
            >= self.config.return_gap_m)
        return proof

    def extend_maneuver(
        self, maneuver_plan, raw_obstacles, fixed_obstacles, road,
        boundary_reason,
    ):
        try:
            geometry = extend_return(
                maneuver_plan.pair, maneuver_plan.initial_pose,
                maneuver_plan.initial_curvature, maneuver_plan.geometry,
                self.config.return_extension_m)
        except (TypeError, ValueError, OverflowError):
            return None
        safety = self.path_safety(
            geometry['points'], maneuver_plan.initial_pose,
            raw_obstacles, fixed_obstacles, road, boundary_reason)
        if not safety['ready']:
            return None
        return DynamicManeuver(
            pair=maneuver_plan.pair, geometry=geometry,
            initial_pose=maneuver_plan.initial_pose,
            initial_curvature=maneuver_plan.initial_curvature,
            lead_id=maneuver_plan.lead_id,
            tracker_session_id=maneuver_plan.tracker_session_id,
            clearance_offset_m=maneuver_plan.clearance_offset_m,
            rear_proof=maneuver_plan.rear_proof,
            parallel_proof=maneuver_plan.parallel_proof,
            timed_proof=maneuver_plan.timed_proof,
            minimum_fixed_clearance_m=safety['minimum_clearance_m'],
        )

    def handoff_ready(self, maneuver_plan, pose):
        station = maneuver_plan.pair.original_index.project(pose[:2])
        if station < maneuver_plan.geometry['return_end_s']:
            return False, {}
        point, tangent = sample(
            maneuver_plan.pair.original,
            max(0.0, min(
                maneuver_plan.pair.original_index.lengths[-1], station)))
        lateral = math.dist(pose[:2], point[:2])
        heading = abs(heading_error(
            pose[2], math.atan2(tangent[1], tangent[0])))
        return (
            lateral <= self.config.handoff_lateral_m
            and heading <= self.config.handoff_heading_rad,
            {'lateral_m': lateral, 'heading_error_rad': heading})

    @staticmethod
    def phase(maneuver_plan, pose):
        station = maneuver_plan.pair.original_index.project(pose[:2])
        geometry = maneuver_plan.geometry
        if station < geometry['approach_end_s']:
            return 'DYNAMIC_APPROACH'
        if station < geometry['entry_end_s']:
            return 'DYNAMIC_ENTRY'
        if station < geometry['return_start_s']:
            return 'DYNAMIC_PASS'
        return 'DYNAMIC_RETURN'

    @staticmethod
    def _poses(points):
        if len(points) < 2:
            return None
        result = []
        for index, point in enumerate(points):
            before = points[max(0, index - 1)]
            after = points[min(len(points) - 1, index + 1)]
            dx, dy = after[0] - before[0], after[1] - before[1]
            if not all(math.isfinite(value) for value in point[:2]) or math.hypot(dx, dy) <= 1e-9:
                return None
            result.append((float(point[0]), float(point[1]), math.atan2(dy, dx)))
        return tuple(result)

    def _condition_track(self, reference, track, source_ns):
        if not isinstance(track, dict) or type(source_ns) is not int:
            return track
        try:
            center = np.asarray(track['center_xy'], dtype=float)
            velocity = np.asarray(track['velocity_xy_mps'], dtype=float)
            index = PolylineIndex(reference)
            station = index.project(center)
            point, tangent = sample(
                reference, max(0.0, min(index.lengths[-1], station)))
            tangent = np.asarray(tangent, dtype=float)
            normal = np.array((-tangent[1], tangent[0]))
            lateral = float(normal @ (center - np.asarray(point[:2])))
            forward_speed = float(tangent @ velocity)
            lateral_speed = float(normal @ velocity)
            path_heading = math.atan2(tangent[1], tangent[0])
            velocity_heading = math.atan2(velocity[1], velocity[0])
            direction_error = abs(heading_error(
                velocity_heading, path_heading))
        except (KeyError, TypeError, ValueError, OverflowError):
            return track
        if (
            center.shape != (2,) or velocity.shape != (2,)
            or not np.isfinite(center).all() or not np.isfinite(velocity).all()
            or track.get('motion') != 'MOVING'
            or track.get('usable') is not True
            or track.get('missed') is not False
            or track.get('observed_ns') != source_ns
            or track.get('state_source_ns') != source_ns
            or int(track.get('frames', 0)) < self.config.minimum_track_frames
            or abs(lateral) > self.config.maximum_lead_lateral_m
            or forward_speed <= 0.3
            or direction_error
            > self.config.maximum_condition_heading_error_rad
            or abs(lateral_speed)
            > self.config.maximum_condition_lateral_speed_mps
        ):
            return track
        sigma = track.get('motion_sigma_mps')
        if (
            not isinstance(sigma, (int, float)) or isinstance(sigma, bool)
            or not math.isfinite(sigma)
            or not 0.0 <= sigma <= self.config.maximum_motion_sigma_mps
        ):
            return track
        result = dict(track)
        result['d_map_motion_condition'] = {
            'evidence': 'CURRENT_SOURCE_MAP_PROJECTION',
            'source_stamp_ns': source_ns,
            'path_heading_rad': path_heading,
            'heading_error_rad': direction_error,
            'lateral_offset_m': lateral,
            'lateral_speed_mps': lateral_speed,
            'forward_speed_mps': forward_speed,
            'forward_motion_proven': True,
            'direction_aligned': True,
            'lateral_motion_bounded': True,
            'history_velocity_uncertainty_bounded': True,
            'history_velocity_sigma_mps': float(sigma),
            'history_frames': int(track['frames']),
            'legacy_flag_used': False,
        }
        return result

    def _prediction_tracks(
        self, tracks, conditioned=None, path_points=None, pair=None,
    ):
        result = [
            track for track in tracks
            if track.get('motion') in ('MOVING', 'UNKNOWN')
            and track.get('heading_rad') is not None
            and track.get('observed_ns') is not None
        ]
        if isinstance(conditioned, dict):
            key = (conditioned.get('_view', 'main'), conditioned.get('id'))
            result = [
                conditioned if (
                    track.get('_view', 'main'), track.get('id')) == key
                else track for track in result]
        if path_points is not None and pair is not None:
            lane_ids = {
                link_id for row in pair.ids for link_id in row
                if isinstance(link_id, str)}
            reach_m = (
                self.config.rear_maximum_speed_kmh / 3.6 * 2.0 + 10.0)
            result = [
                track for track in result
                if prediction_lane_relevant(
                    track, path_points, lane_ids,
                    self.body.width_m / 2.0
                    + float(track.get('vehicle_width_model_m', 2.12)) / 2.0
                    + self.config.obstacle_margin_m
                    + self.config.tracking_margin_m,
                    reach_m)]
        return result
