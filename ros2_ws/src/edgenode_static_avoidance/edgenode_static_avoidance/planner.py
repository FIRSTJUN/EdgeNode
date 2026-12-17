"""Static obstacle filtering and one-shot continuous avoidance planning."""
from dataclasses import dataclass
import math

from shapely.errors import ShapelyError
from shapely.geometry import GeometryCollection, Polygon
from shapely.ops import unary_union

from edgenode_planning.avoidance_geometry import swept_body
from edgenode_planning.lattice_path import curvatures
from edgenode_planning.vehicle_geometry import morai_sonata_collision_envelope

from .path_shifter import ShiftedPath, ShiftProfile, generate_shifted_path


@dataclass(frozen=True)
class StaticAvoidanceConfig:
    obstacle_margin_m: float = 0.35
    longitudinal_margin_m: float = 3.0
    detection_horizon_m: float = 100.0
    minimum_prepare_m: float = 5.0
    minimum_transition_m: float = 25.0
    post_return_m: float = 20.0
    path_spacing_m: float = 0.5
    avoidance_speed_kmh: float = 20.0
    approach_deceleration_mps2: float = 4.0
    lateral_acceleration_limit_mps2: float = 1.2
    tracking_lateral_acceleration_limit_mps2: float = 3.0
    braking_delay_s: float = 1.6
    braking_margin_m: float = 2.0
    max_wheel_angle_rad: float = 0.610865
    max_front_steer_normalized: float = 0.70

    def __post_init__(self):
        values = tuple(self.__dict__.values())
        if not all(isinstance(value, (int, float)) and math.isfinite(value) and value > 0.0
                   for value in values):
            raise ValueError('all static avoidance parameters must be positive and finite')
        if self.avoidance_speed_kmh > 20.0:
            raise ValueError('Phase B avoidance speed cannot exceed 20 km/h')
        if not 0.0 < self.max_front_steer_normalized <= 1.0:
            raise ValueError('valid normalized steering limit required')


@dataclass(frozen=True)
class StaticAvoidancePlan:
    side: str
    points: tuple
    stations_m: tuple
    profile: ShiftProfile
    target_obstacle_index: int
    target_speed_kmh: float
    minimum_clearance_m: float
    swept_solids: tuple
    swept_shapes: tuple
    lane_hops: int = 1


class StaticAvoidancePathGenerator:
    """Generate a candidate; it owns no FSM, stop, hold or recovery behavior."""

    _QUINTIC_SECOND_DERIVATIVE_MAX = 5.773502691896258

    def __init__(self, config=None, body=None):
        self.config = config or StaticAvoidanceConfig()
        self.body = body or morai_sonata_collision_envelope()

    def plan(
        self, lane_pairs, ego_station_m, ego_speed_kmh, obstacles,
        drivable_area, nominal_target_speed_kmh, boundary_reason=None,
        target_obstacles=None,
    ):
        candidates = self.plan_candidates(
            lane_pairs, ego_station_m, ego_speed_kmh, obstacles,
            drivable_area, nominal_target_speed_kmh, boundary_reason,
            target_obstacles)
        return candidates[0] if candidates else None

    def plan_candidates(
        self, lane_pairs, ego_station_m, ego_speed_kmh, obstacles,
        drivable_area, nominal_target_speed_kmh, boundary_reason=None,
        target_obstacles=None,
    ):
        if not lane_pairs or drivable_area is None or not obstacles:
            return None
        scalars = (ego_station_m, ego_speed_kmh, nominal_target_speed_kmh)
        if not all(math.isfinite(value) for value in scalars):
            return None
        if ego_speed_kmh < 0.0 or nominal_target_speed_kmh <= 0.0:
            return None

        obstacles = tuple(obstacles)
        if not self._valid_obstacles(obstacles):
            return None
        targets = (
            obstacles if target_obstacles is None
            else tuple(target_obstacles))
        target_records = self._target_records(targets)
        if not target_records:
            return None

        reference_pair = next(iter(lane_pairs.values()))
        target = self._nearest_path_obstacle(
            reference_pair, ego_station_m, target_records)
        if target is None:
            return None
        (
            target_index, obstacle_start_m, obstacle_end_m,
            target_occupancies,
        ) = target
        validation_obstacles = tuple(obstacles) + tuple(target_occupancies)
        obstacle_geometry = self._obstacle_union(validation_obstacles)
        if obstacle_geometry is None:
            return None

        candidates = []
        for side, lane_pair in lane_pairs.items():
            profiles = self._lattice_profiles(
                lane_pair, ego_station_m, ego_speed_kmh,
                obstacle_start_m, obstacle_end_m,
                validation_obstacles)
            for profile in profiles:
                candidate = self._validated_profile(
                    side, lane_pair, profile, ego_station_m,
                    validation_obstacles, obstacle_geometry,
                    drivable_area, nominal_target_speed_kmh,
                    target_index, boundary_reason)
                if candidate is not None:
                    candidates.append(candidate)
        if not candidates:
            return None
        return tuple(sorted(
            candidates, key=self._initial_candidate_rank, reverse=True))

    def _nearest_path_obstacle(self, lane_pair, ego_station_m, targets):
        cfg = self.config
        end_m = min(lane_pair.length, ego_station_m + cfg.detection_horizon_m)
        if end_m <= ego_station_m:
            return None
        reference = self._reference_points(lane_pair, ego_station_m, end_m)
        reference_poses = self._poses(reference)
        if reference_poses is None:
            return None
        sweeps = self._sweeps(reference_poses)
        matches = []
        for index, (observed, occupancy) in enumerate(targets):
            if not any(
                sweep.intersects(obstacle)
                for sweep in sweeps for obstacle in observed
            ):
                continue
            stations = [
                lane_pair.original_index.project(point)
                for obstacle in occupancy
                for point in obstacle.exterior.coords
            ]
            stations = [station for station in stations if math.isfinite(station)]
            if not stations or max(stations) < ego_station_m - self._rear_extent_m:
                continue
            matches.append((
                max(ego_station_m, min(stations)), max(stations), index,
                occupancy))
        if not matches:
            return None
        obstacle_start_m, obstacle_end_m, index, occupancy = min(
            matches, key=lambda row: (row[0], row[1], row[2]))
        return index, obstacle_start_m, obstacle_end_m, occupancy

    def _lattice_profiles(
        self, lane_pair, ego_station_m, ego_speed_kmh,
        obstacle_start_m, obstacle_end_m, obstacles,
    ):
        cfg = self.config
        row = lane_pair.at(0.5 * (obstacle_start_m + obstacle_end_m))
        if row is None:
            return ()
        shift_m = abs(float(row['separation']))
        if not math.isfinite(shift_m) or shift_m <= self.body.width_m * 0.5:
            return ()
        entry_end_m = (
            obstacle_start_m - self._front_extent_m
            - cfg.longitudinal_margin_m)
        entry_lengths = self._transition_lengths(
            shift_m, ego_speed_kmh, include_comfort=True)
        return_pairs = self._return_pairs(
            lane_pair, ego_station_m, obstacle_end_m,
            shift_m, obstacles)
        profiles = []
        seen = set()
        for entry_length_m in entry_lengths:
            entry_start_m = entry_end_m - entry_length_m
            if entry_start_m < ego_station_m + cfg.minimum_prepare_m:
                continue
            for return_start_m, return_end_m in return_pairs:
                key = (
                    round(entry_start_m, 6), round(entry_end_m, 6),
                    round(return_start_m, 6), round(return_end_m, 6))
                if key in seen:
                    continue
                seen.add(key)
                try:
                    profiles.append(ShiftProfile(
                        entry_start_m, entry_end_m,
                        return_start_m, return_end_m))
                except ValueError:
                    continue
        return tuple(profiles)

    def _transition_lengths(
        self, shift_m, current_speed_kmh, *, include_comfort,
    ):
        cfg = self.config
        steering_limit = math.tan(
            cfg.max_wheel_angle_rad * cfg.max_front_steer_normalized
        ) / self.body.wheelbase_m
        steering_m = math.sqrt(
            self._QUINTIC_SECOND_DERIVATIVE_MAX * shift_m
            / steering_limit)
        current_mps = max(0.0, current_speed_kmh) / 3.6
        tracking_m = current_mps * math.sqrt(
            self._QUINTIC_SECOND_DERIVATIVE_MAX * shift_m
            / cfg.tracking_lateral_acceleration_limit_mps2)
        spacing = cfg.path_spacing_m
        physical_m = spacing * math.ceil(
            max(steering_m, tracking_m, spacing) / spacing - 1e-9)
        lengths = {physical_m}
        if include_comfort:
            lengths.add(self._transition_distance(shift_m))
        return tuple(sorted(lengths, reverse=True))

    def _obstacle_intervals(
        self, lane_pair, ego_station_m, obstacles,
    ):
        cfg = self.config
        horizon = min(
            getattr(lane_pair, 'original_length', lane_pair.length),
            ego_station_m + cfg.detection_horizon_m)
        padding = self.body.width_m * 0.5 + cfg.obstacle_margin_m
        intervals = []
        for obstacle in obstacles:
            center = obstacle.centroid
            station = lane_pair.original_index.project(center.coords[0])
            row = lane_pair.at(min(max(0.0, station), lane_pair.length))
            if row is None:
                continue
            original, tangent = row['original']
            lateral = (
                tangent[0] * (center.y - original[1])
                - tangent[1] * (center.x - original[0]))
            separation = float(row['separation'])
            low = min(0.0, separation) - padding
            high = max(0.0, separation) + padding
            if lateral < low or lateral > high:
                continue
            stations = [
                lane_pair.original_index.project(point)
                for point in obstacle.exterior.coords
            ]
            if not stations or not all(math.isfinite(value) for value in stations):
                continue
            start_m = max(ego_station_m, min(stations))
            end_m = min(horizon, max(stations))
            if end_m >= ego_station_m and end_m >= start_m:
                intervals.append((start_m, end_m))
        merged = []
        for start_m, end_m in sorted(intervals):
            if merged and start_m <= merged[-1][1] + cfg.path_spacing_m:
                merged[-1] = (merged[-1][0], max(merged[-1][1], end_m))
            else:
                merged.append((start_m, end_m))
        return tuple(merged)

    def _return_pairs(
        self, lane_pair, ego_station_m, target_end_m,
        shift_m, obstacles,
    ):
        cfg = self.config
        spacing = cfg.path_spacing_m
        natural_m = self._transition_distance(shift_m)
        minimum_m = self._transition_lengths(
            shift_m, 0.0, include_comfort=False)[0]
        intervals = self._obstacle_intervals(
            lane_pair, ego_station_m, obstacles)
        starts = {
            spacing * math.ceil(target_end_m / spacing - 1e-9),
            self._return_start(target_end_m),
        }
        for _, end_m in intervals:
            if end_m > target_end_m + spacing:
                starts.add(spacing * math.ceil(end_m / spacing - 1e-9))
                starts.add(self._return_start(end_m))
        pairs = set()
        original_length = getattr(
            lane_pair, 'original_length', lane_pair.length)
        for start_m in sorted(starts):
            if start_m <= ego_station_m or start_m > lane_pair.length:
                continue
            ends = {start_m + natural_m}
            for obstacle_start_m, _ in intervals:
                deadline_m = spacing * math.floor(
                    (obstacle_start_m - self._front_extent_m
                     - cfg.obstacle_margin_m) / spacing + 1e-9)
                if start_m + minimum_m <= deadline_m < start_m + natural_m:
                    ends.add(deadline_m)
            for end_m in ends:
                if (
                    end_m <= lane_pair.length + 1e-9
                    and end_m + cfg.post_return_m
                    <= original_length + 1e-9
                ):
                    pairs.add((start_m, end_m))
        return tuple(sorted(pairs))

    def _validated_profile(
        self, side, lane_pair, profile, ego_station_m,
        obstacles, obstacle_geometry, drivable_area,
        nominal_target_speed_kmh, target_index,
        boundary_reason,
    ):
        cfg = self.config
        try:
            path = generate_shifted_path(
                lane_pair, profile, max(0.0, ego_station_m - 2.0),
                profile.return_end_m + cfg.post_return_m,
                cfg.path_spacing_m)
        except ValueError:
            return None
        return self._validated_path(
            side, lane_pair, profile, path, ego_station_m,
            obstacle_geometry, drivable_area,
            nominal_target_speed_kmh, target_index,
            boundary_reason)

    def _validated_path(
        self, side, lane_pair, profile, path, ego_station_m,
        obstacle_geometry, drivable_area,
        nominal_target_speed_kmh, target_index,
        boundary_reason,
    ):
        cfg = self.config
        path_poses = self._poses(path.points)
        if path_poses is None:
            return None
        try:
            maximum_curvature = max(
                map(abs, curvatures(path.points)), default=0.0)
        except ValueError:
            return None
        steering_limit = math.tan(
            cfg.max_wheel_angle_rad * cfg.max_front_steer_normalized
        ) / self.body.wheelbase_m
        if maximum_curvature > steering_limit + 1e-9:
            return None
        curve_speed_kmh = (
            math.inf if maximum_curvature <= 1e-9 else
            3.6 * math.sqrt(
                cfg.tracking_lateral_acceleration_limit_mps2
                / maximum_curvature))
        avoidance_speed_kmh = min(cfg.avoidance_speed_kmh, curve_speed_kmh)
        if avoidance_speed_kmh <= 0.0:
            return None
        validated = self._validate_candidate_sweeps(
            path_poses, obstacle_geometry, drivable_area, boundary_reason)
        if validated is None:
            return None
        swept_solids, swept_shapes, clearance = validated
        target_speed = self._target_speed(
            ego_station_m, profile.entry_start_m,
            nominal_target_speed_kmh, avoidance_speed_kmh)
        if target_speed <= 0.0:
            return None
        return StaticAvoidancePlan(
            side=side,
            points=path.points,
            stations_m=path.stations_m,
            profile=profile,
            target_obstacle_index=target_index,
            target_speed_kmh=avoidance_speed_kmh,
            minimum_clearance_m=clearance,
            swept_solids=tuple(swept_solids),
            swept_shapes=tuple(swept_shapes),
            lane_hops=max(1, int(getattr(lane_pair, 'hops', 1))),
        )

    @staticmethod
    def _initial_candidate_rank(plan):
        return (
            -plan.lane_hops,
            plan.target_speed_kmh,
            plan.minimum_clearance_m,
            -plan.profile.return_end_m,
            plan.side.startswith('left'),
        )

    def extend_return(
        self, plan, lane_pair, ego_station_m, obstacles, drivable_area,
        target, boundary_reason=None,
    ):
        """Monotonically extend a retained return using the same object ID.

        The entry and shift-out profile is never changed.  An update is
        accepted only before the committed return begins and only after the
        complete replacement path passes the existing collision, road,
        boundary, curvature and steering checks.
        """
        if (
            not isinstance(plan, StaticAvoidancePlan)
            or lane_pair is None
            or not math.isfinite(ego_station_m)
            or not self._valid_obstacles(tuple(obstacles))
        ):
            return None
        records = self._target_records((target,))
        if not records:
            return None
        _, occupancy = records[0]
        stations = [
            lane_pair.original_index.project(point)
            for obstacle in occupancy
            for point in obstacle.exterior.coords
        ]
        if not stations or not all(math.isfinite(value) for value in stations):
            return None
        required_return_start_m = self._return_start(max(stations))
        if required_return_start_m <= plan.profile.return_start_m + 1e-9:
            return plan
        if ego_station_m >= required_return_start_m:
            return plan
        if ego_station_m >= plan.profile.return_start_m - 1e-9:
            return None

        transition_m = (
            plan.profile.return_end_m - plan.profile.return_start_m)
        return_end_m = required_return_start_m + transition_m
        original_length = getattr(
            lane_pair, 'original_length', lane_pair.length)
        if (
            return_end_m > lane_pair.length
            or return_end_m + self.config.post_return_m > original_length
        ):
            return None
        profile = ShiftProfile(
            plan.profile.entry_start_m, plan.profile.entry_end_m,
            required_return_start_m, return_end_m)
        path = generate_shifted_path(
            lane_pair, profile, max(0.0, ego_station_m - 2.0),
            return_end_m + self.config.post_return_m,
            self.config.path_spacing_m)
        path_poses = self._poses(path.points)
        if path_poses is None:
            return None
        try:
            maximum_curvature = max(
                map(abs, curvatures(path.points)), default=0.0)
        except ValueError:
            return None
        steering_limit = math.tan(
            self.config.max_wheel_angle_rad
            * self.config.max_front_steer_normalized
        ) / self.body.wheelbase_m
        if maximum_curvature > steering_limit + 1e-9:
            return None

        validation_obstacles = tuple(obstacles) + tuple(occupancy)
        obstacle_geometry = self._obstacle_union(validation_obstacles)
        if obstacle_geometry is None:
            return None
        validated = self._validate_candidate_sweeps(
            path_poses, obstacle_geometry, drivable_area, boundary_reason)
        if validated is None:
            return None
        swept_solids, swept_shapes, clearance = validated
        return StaticAvoidancePlan(
            side=plan.side,
            points=path.points,
            stations_m=path.stations_m,
            profile=profile,
            target_obstacle_index=plan.target_obstacle_index,
            target_speed_kmh=plan.target_speed_kmh,
            minimum_clearance_m=clearance,
            swept_solids=tuple(swept_solids),
            swept_shapes=tuple(swept_shapes),
            lane_hops=plan.lane_hops,
        )

    def replan_returns(
        self, plan, lane_pair, ego_station_m, ego_speed_kmh,
        obstacles, drivable_area, nominal_target_speed_kmh,
        target=None, boundary_reason=None,
    ):
        """Rebuild return nodes from the latest occupancy without changing entry."""
        if (
            not isinstance(plan, StaticAvoidancePlan)
            or lane_pair is None
            or not all(math.isfinite(value) for value in (
                ego_station_m, ego_speed_kmh, nominal_target_speed_kmh))
            or not self._valid_obstacles(tuple(obstacles))
        ):
            return ()
        occupancies = ()
        target_end_m = plan.profile.return_start_m
        if target is not None:
            records = self._target_records((target,))
            if not records:
                return ()
            _, occupancies = records[0]
            target_stations = [
                lane_pair.original_index.project(point)
                for obstacle in occupancies
                for point in obstacle.exterior.coords
            ]
            if not target_stations or not all(
                    math.isfinite(value) for value in target_stations):
                return ()
            target_end_m = max(target_stations)
        validation_obstacles = tuple(obstacles) + tuple(occupancies)
        obstacle_geometry = self._obstacle_union(validation_obstacles)
        if obstacle_geometry is None:
            return ()
        sample_station = min(
            lane_pair.length,
            max(0.0, 0.5 * (
                plan.profile.entry_end_m + plan.profile.return_start_m)))
        row = lane_pair.at(sample_station)
        if row is None:
            return ()
        shift_m = abs(float(row['separation']))
        pairs = self._return_pairs(
            lane_pair, ego_station_m, target_end_m,
            shift_m, validation_obstacles)
        pairs = tuple(sorted(set(pairs + ((
            plan.profile.return_start_m,
            plan.profile.return_end_m),))))
        candidates = []
        for return_start_m, return_end_m in pairs:
            if return_start_m <= ego_station_m + self.config.path_spacing_m:
                continue
            try:
                profile = ShiftProfile(
                    plan.profile.entry_start_m,
                    plan.profile.entry_end_m,
                    return_start_m, return_end_m)
            except ValueError:
                continue
            candidate = self._validated_profile(
                plan.side, lane_pair, profile, ego_station_m,
                validation_obstacles, obstacle_geometry,
                drivable_area, nominal_target_speed_kmh,
                plan.target_obstacle_index, boundary_reason)
            if candidate is not None:
                candidates.append(candidate)
        return tuple(sorted(
            candidates,
            key=lambda candidate: (
                candidate.minimum_clearance_m,
                candidate.target_speed_kmh,
                -candidate.profile.return_end_m),
            reverse=True))

    def replan_from_pose(
        self, plan, lane_pair, pose, ego_station_m, ego_speed_kmh,
        obstacles, drivable_area, nominal_target_speed_kmh,
        target=None, boundary_reason=None, side=None,
    ):
        """Build a new legal-lane entry beginning at the measured ego pose."""
        if (
            not isinstance(plan, StaticAvoidancePlan)
            or lane_pair is None
            or len(pose) < 3
            or not all(math.isfinite(value) for value in (
                pose[0], pose[1], pose[2], ego_station_m,
                ego_speed_kmh, nominal_target_speed_kmh))
            or ego_speed_kmh < 0.0
            or not self._valid_obstacles(tuple(obstacles))
        ):
            return ()

        if target is None:
            records = self._target_records(tuple(obstacles))
            nearest = self._nearest_path_obstacle(
                lane_pair, ego_station_m, records)
            if nearest is None:
                return ()
            _, target_start_m, target_end_m, occupancies = nearest
        else:
            records = self._target_records((target,))
            if not records:
                return ()
            _, occupancies = records[0]
            target_stations = [
                lane_pair.original_index.project(point)
                for obstacle in occupancies
                for point in obstacle.exterior.coords
            ]
            if not target_stations or not all(
                    math.isfinite(value) for value in target_stations):
                return ()
            target_start_m = min(target_stations)
            target_end_m = max(target_stations)

        validation_obstacles = tuple(obstacles) + tuple(occupancies)
        obstacle_geometry = self._obstacle_union(validation_obstacles)
        row = lane_pair.at(ego_station_m)
        if obstacle_geometry is None or row is None:
            return ()
        full_shift_m = abs(float(row['separation']))
        target_point, target_tangent = row['adjacent']
        remaining_shift_m = math.dist(pose[:2], target_point[:2])
        if not all(math.isfinite(value) for value in (
                full_shift_m, remaining_shift_m)) or full_shift_m <= 0.0:
            return ()

        cfg = self.config
        spacing = cfg.path_spacing_m
        entry_deadline_m = (
            target_start_m - self._front_extent_m
            - cfg.longitudinal_margin_m)
        available_m = entry_deadline_m - ego_station_m
        if available_m < spacing:
            return ()
        speed_mps = ego_speed_kmh / 3.6
        steering_limit = math.tan(
            cfg.max_wheel_angle_rad * cfg.max_front_steer_normalized
        ) / self.body.wheelbase_m
        tracking_limit = (
            math.inf if speed_mps <= 1e-9 else
            cfg.tracking_lateral_acceleration_limit_mps2
            / (speed_mps * speed_mps))
        curvature_limit = min(steering_limit, tracking_limit)
        target_heading = math.atan2(target_tangent[1], target_tangent[0])
        heading_error = abs(math.atan2(
            math.sin(target_heading - pose[2]),
            math.cos(target_heading - pose[2])))
        heading_distance_m = (
            0.0 if heading_error <= 1e-9 else
            heading_error / max(curvature_limit, 1e-9))
        lengths = {
            spacing * math.ceil(
                max(length, heading_distance_m, spacing) / spacing - 1e-9)
            for length in self._transition_lengths(
                max(remaining_shift_m, spacing * 0.1),
                ego_speed_kmh, include_comfort=True)
        }
        lengths.add(spacing * math.floor(available_m / spacing + 1e-9))

        return_pairs = self._return_pairs(
            lane_pair, ego_station_m, target_end_m,
            full_shift_m, validation_obstacles)
        selected_side = plan.side if side is None else side
        candidates = []
        for entry_length_m in sorted(lengths, reverse=True):
            entry_end_m = ego_station_m + entry_length_m
            if entry_end_m > entry_deadline_m + 1e-9:
                continue
            length_candidates = []
            for return_start_m, return_end_m in return_pairs:
                try:
                    profile = ShiftProfile(
                        ego_station_m, entry_end_m,
                        return_start_m, return_end_m)
                    path = self._pose_anchored_path(
                        lane_pair, profile, pose)
                except ValueError:
                    continue
                candidate = self._validated_path(
                    selected_side, lane_pair, profile, path,
                    ego_station_m, obstacle_geometry, drivable_area,
                    nominal_target_speed_kmh,
                    plan.target_obstacle_index, boundary_reason)
                if candidate is not None:
                    length_candidates.append(candidate)
            if length_candidates:
                candidates.extend(length_candidates)
                break
        return tuple(sorted(
            candidates,
            key=lambda candidate: (
                candidate.minimum_clearance_m,
                candidate.target_speed_kmh,
                -candidate.lane_hops,
                -candidate.profile.return_end_m),
            reverse=True))

    def _pose_anchored_path(self, lane_pair, profile, pose):
        cfg = self.config
        path = generate_shifted_path(
            lane_pair, profile, profile.entry_start_m,
            profile.return_end_m + cfg.post_return_m,
            cfg.path_spacing_m)
        end_row = lane_pair.at(profile.entry_end_m)
        if end_row is None:
            raise ValueError('adjacent lane unavailable at entry end')
        end_point, end_tangent = end_row['adjacent']
        length_m = profile.entry_end_m - profile.entry_start_m
        start_derivative = (
            length_m * math.cos(pose[2]),
            length_m * math.sin(pose[2]))
        end_derivative = (
            length_m * end_tangent[0],
            length_m * end_tangent[1])
        points = list(path.points)
        for index, station_m in enumerate(path.stations_m):
            if station_m > profile.entry_end_m + 1e-9:
                break
            fraction = (
                (station_m - profile.entry_start_m) / length_m)
            x, y = self._quintic_hermite_xy(
                pose[:2], end_point[:2],
                start_derivative, end_derivative, fraction)
            base = points[index]
            points[index] = (x, y) + tuple(base[2:])
        return ShiftedPath(
            tuple(points), path.stations_m, path.fractions)

    @staticmethod
    def _quintic_hermite_xy(start, end, start_derivative,
                            end_derivative, fraction):
        t = min(1.0, max(0.0, float(fraction)))
        values = []
        for p0, p1, d0, d1 in zip(
                start, end, start_derivative, end_derivative):
            delta = p1 - p0
            a3 = 10.0 * delta - 6.0 * d0 - 4.0 * d1
            a4 = -15.0 * delta + 8.0 * d0 + 7.0 * d1
            a5 = 6.0 * delta - 3.0 * d0 - 3.0 * d1
            values.append(
                p0 + t * (d0 + t * t * (a3 + t * (a4 + t * a5))))
        return tuple(values)

    def revalidate_retained(
        self, plan, obstacles, drivable_area, target=None,
        boundary_reason=None,
    ):
        """Revalidate an unchanged alternate against the latest full geometry."""
        if (
            not isinstance(plan, StaticAvoidancePlan)
            or not self._valid_obstacles(tuple(obstacles))
        ):
            return None
        occupancies = ()
        if target is not None:
            records = self._target_records((target,))
            if not records:
                return None
            _, occupancies = records[0]
        obstacle_geometry = self._obstacle_union(
            tuple(obstacles) + tuple(occupancies))
        path_poses = self._poses(plan.points)
        if obstacle_geometry is None or path_poses is None:
            return None
        validated = self._validate_candidate_sweeps(
            path_poses, obstacle_geometry, drivable_area,
            boundary_reason)
        if validated is None:
            return None
        swept_solids, swept_shapes, clearance = validated
        return StaticAvoidancePlan(
            side=plan.side,
            points=plan.points,
            stations_m=plan.stations_m,
            profile=plan.profile,
            target_obstacle_index=plan.target_obstacle_index,
            target_speed_kmh=plan.target_speed_kmh,
            minimum_clearance_m=clearance,
            swept_solids=tuple(swept_solids),
            swept_shapes=tuple(swept_shapes),
            lane_hops=plan.lane_hops,
        )

    def can_decelerate_before_return(
        self, plan, ego_station_m, ego_speed_kmh,
    ):
        """Require the variant's curvature speed before its return begins."""
        if (
            not isinstance(plan, StaticAvoidancePlan)
            or not all(math.isfinite(value) for value in (
                ego_station_m, ego_speed_kmh,
            ))
            or ego_speed_kmh < 0.0
            or ego_station_m >= plan.profile.return_start_m
        ):
            return False
        cfg = self.config
        current_mps = ego_speed_kmh / 3.6
        target_mps = plan.target_speed_kmh / 3.6
        braking_m = max(
            0.0,
            (current_mps * current_mps - target_mps * target_mps)
            / (2.0 * cfg.approach_deceleration_mps2))
        required_m = (
            current_mps * cfg.braking_delay_s
            + braking_m
            + cfg.braking_margin_m)
        return plan.profile.return_start_m - ego_station_m >= required_m

    def tracking_acceleration_safe(self, plan, speed_kmh):
        """Check the whole alternate at the measured switch speed."""
        if (
            not isinstance(plan, StaticAvoidancePlan)
            or not math.isfinite(speed_kmh)
            or speed_kmh < 0.0
        ):
            return False
        try:
            maximum_curvature = max(
                map(abs, curvatures(plan.points)), default=0.0)
        except ValueError:
            return False
        speed_mps = speed_kmh / 3.6
        return (
            speed_mps * speed_mps * maximum_curvature
            <= self.config.tracking_lateral_acceleration_limit_mps2 + 1e-9)

    def target_speed(self, plan, ego_station_m, nominal_target_speed_kmh):
        """Positive speed envelope; it never creates a stop target."""
        if not isinstance(plan, StaticAvoidancePlan):
            return None
        if not all(math.isfinite(value) for value in (
            ego_station_m, nominal_target_speed_kmh,
        )) or nominal_target_speed_kmh <= 0.0:
            return None
        if ego_station_m < plan.profile.entry_start_m:
            return self._target_speed(
                ego_station_m, plan.profile.entry_start_m,
                nominal_target_speed_kmh, plan.target_speed_kmh)
        return min(float(nominal_target_speed_kmh), plan.target_speed_kmh)

    def pending_approach_speed(
        self, plan, ego_station_m, nominal_target_speed_kmh,
    ):
        """Keep an unclassified object reachable without crossing shift entry."""
        if not isinstance(plan, StaticAvoidancePlan):
            return None
        if not all(math.isfinite(value) for value in (
            ego_station_m, nominal_target_speed_kmh,
        )) or nominal_target_speed_kmh < 0.0:
            return None
        cfg = self.config
        distance = max(0.0, plan.profile.entry_start_m - ego_station_m)
        usable = max(0.0, distance - cfg.braking_margin_m)
        acceleration = cfg.approach_deceleration_mps2
        delay_speed = acceleration * cfg.braking_delay_s
        envelope_mps = max(
            0.0,
            math.sqrt(delay_speed * delay_speed + 2.0 * acceleration * usable)
            - delay_speed)
        return min(float(nominal_target_speed_kmh), 3.6 * envelope_mps)

    def has_path_conflict(self, lane_pair, ego_station_m, obstacles):
        """Return whether measured geometry occupies the original lane ahead."""
        return self.path_conflict_station(lane_pair, ego_station_m, obstacles) is not None

    def path_conflict_station(self, lane_pair, ego_station_m, obstacles):
        """Return the first observed obstacle station on the original path."""
        obstacles = tuple(obstacles)
        if (
            lane_pair is None
            or not math.isfinite(ego_station_m)
            or not obstacles
            or not self._valid_obstacles(obstacles)
        ):
            return None
        records = self._target_records(obstacles)
        target = self._nearest_path_obstacle(lane_pair, ego_station_m, records) if records else None
        return target[1] if target is not None else None

    def observed_approach_speed(self, lane_pair, station, obstacle_station,
                                current_speed_kmh, nominal_speed_kmh):
        """Reserve the existing lane-shift distance before decelerating to entry speed."""
        row = lane_pair.at(obstacle_station)
        if row is None:
            return self.config.avoidance_speed_kmh
        lengths = self._transition_lengths(
            abs(float(row['separation'])), current_speed_kmh, include_comfort=True)
        entry = (obstacle_station - self._front_extent_m
                 - self.config.longitudinal_margin_m - max(lengths))
        return self._target_speed(station, entry, nominal_speed_kmh,
                                  self.config.avoidance_speed_kmh)

    def remaining_path_clear(self, plan, ego_station_m, obstacles):
        """Validate the retained path against the newest complete footprint frame."""
        return self.remaining_path_conflict(
            plan, ego_station_m, obstacles) is None

    def remaining_path_conflict(self, plan, ego_station_m, obstacles):
        """Return the first measured polygon intersecting the retained sweep."""
        if not isinstance(plan, StaticAvoidancePlan) or not math.isfinite(ego_station_m):
            return ('INVALID_PLAN',)
        obstacles = tuple(obstacles)
        if not self._valid_obstacles(obstacles):
            return ('INVALID_OBSTACLE_FRAME',)
        start_m = ego_station_m - self._rear_extent_m
        for segment, (end_m, shape) in enumerate(zip(
                plan.stations_m[1:], plan.swept_shapes)):
            if end_m < start_m:
                continue
            for obstacle_index, obstacle in enumerate(obstacles):
                if self._geometry_clearance(shape, obstacle) is None:
                    return (
                        'SWEEP_INTERSECTION', segment, float(end_m),
                        obstacle_index,
                        tuple(round(value, 3) for value in shape.bounds),
                        tuple(round(value, 3) for value in obstacle.bounds),
                    )
        return None

    def handoff_path_clear(
        self, lane_pair, ego_station_m, obstacles, drivable_area,
        boundary_reason=None, horizon_m=20.0,
    ):
        """Validate the original-lane body corridor before handing back to A."""
        if (
            lane_pair is None or not math.isfinite(ego_station_m)
            or not math.isfinite(horizon_m) or horizon_m <= 0.0
        ):
            return False
        obstacles = tuple(obstacles)
        if not self._valid_obstacles(obstacles):
            return False
        obstacle_geometry = self._obstacle_union(obstacles)
        if obstacle_geometry is None:
            return False
        start_m = max(0.0, ego_station_m - 2.0)
        end_m = min(lane_pair.length, ego_station_m + horizon_m)
        points = self._reference_points(lane_pair, start_m, end_m)
        path_poses = self._poses(points)
        if path_poses is None:
            return False
        for solid, shape in self._swept_solids(path_poses):
            if not self._area_covers(drivable_area, solid):
                return False
            if boundary_reason is not None and boundary_reason(solid):
                return False
            if self._geometry_clearance(shape, obstacle_geometry) is None:
                return False
        return True

    def _transition_distance(self, shift_m):
        cfg = self.config
        speed_mps = cfg.avoidance_speed_kmh / 3.6
        acceleration_distance = speed_mps * math.sqrt(
            self._QUINTIC_SECOND_DERIVATIVE_MAX * shift_m
            / cfg.lateral_acceleration_limit_mps2)
        return max(cfg.minimum_transition_m, acceleration_distance)

    def _return_start(self, obstacle_end_m):
        """Place the return on the next existing path-sampling boundary."""
        raw = (
            obstacle_end_m + self._rear_extent_m
            + self.config.longitudinal_margin_m)
        spacing = self.config.path_spacing_m
        return spacing * math.ceil((raw - 1e-9) / spacing)

    def _target_speed(
        self, ego_station_m, entry_start_m, nominal_target_speed_kmh,
        avoidance_speed_kmh,
    ):
        cfg = self.config
        distance = max(0.0, entry_start_m - ego_station_m)
        avoidance_mps = avoidance_speed_kmh / 3.6
        usable = max(0.0, distance - cfg.braking_margin_m)
        acceleration = cfg.approach_deceleration_mps2
        envelope_mps = (
            math.sqrt(
                (acceleration * cfg.braking_delay_s) ** 2
                + avoidance_mps ** 2 + 2.0 * acceleration * usable)
            - acceleration * cfg.braking_delay_s)
        envelope_kmh = 3.6 * max(avoidance_mps, envelope_mps)
        return min(float(nominal_target_speed_kmh), envelope_kmh)

    def _reference_points(self, lane_pair, start_m, end_m):
        points = []
        station = start_m
        while station < end_m - 1e-9:
            row = lane_pair.at(station)
            if row is None:
                return []
            points.append(row['original'][0][:2])
            station += self.config.path_spacing_m
        row = lane_pair.at(end_m)
        if row is None:
            return []
        points.append(row['original'][0][:2])
        return points

    @property
    def _front_extent_m(self):
        return (
            self.body.rear_axle_from_pose_forward_m
            + self.body.wheelbase_m
            + self.body.front_overhang_m
        )

    @property
    def _rear_extent_m(self):
        return self.body.rear_overhang_m - self.body.rear_axle_from_pose_forward_m

    @staticmethod
    def _poses(points):
        if len(points) < 2:
            return None
        poses = []
        for index, point in enumerate(points):
            if len(point) < 2 or not all(math.isfinite(value) for value in point[:2]):
                return None
            before = points[max(0, index - 1)]
            after = points[min(len(points) - 1, index + 1)]
            dx = after[0] - before[0]
            dy = after[1] - before[1]
            if math.hypot(dx, dy) <= 1e-9:
                return None
            poses.append((float(point[0]), float(point[1]), math.atan2(dy, dx)))
        return tuple(poses)

    def _swept_solids(self, poses):
        for first, second in zip(poses, poses[1:]):
            solid = swept_body(
                self.body, first, second, margin=self.config.obstacle_margin_m)
            yield solid, Polygon(solid)

    def _sweeps(self, poses):
        return tuple(shape for _, shape in self._swept_solids(poses))

    def _validate_candidate_sweeps(
        self, path_poses, obstacle_geometry, drivable_area,
        boundary_reason,
    ):
        sweeps = tuple(self._swept_solids(path_poses))
        if not sweeps:
            return None
        solids = tuple(row[0] for row in sweeps)
        shapes = tuple(row[1] for row in sweeps)
        try:
            swept_geometry = unary_union(shapes)
            if swept_geometry.is_empty or not swept_geometry.is_valid:
                return None
            if getattr(drivable_area, 'geom_type', None) is not None:
                if not drivable_area.covers(swept_geometry):
                    return None
            elif hasattr(drivable_area, 'covers_geometry'):
                if not drivable_area.covers_geometry(swept_geometry):
                    return None
            elif not all(
                self._area_covers(drivable_area, solid)
                for solid in solids
            ):
                return None
            if boundary_reason is not None:
                owner = getattr(boundary_reason, '__self__', None)
                geometry_reason = getattr(
                    owner, 'swept_geometry_reason', None)
                if callable(geometry_reason):
                    if geometry_reason(swept_geometry):
                        return None
                elif any(boundary_reason(solid) for solid in solids):
                    return None
            clearance = self._geometry_clearance(
                swept_geometry, obstacle_geometry)
            if clearance is None:
                return None
            return solids, shapes, clearance
        except (TypeError, ValueError, ShapelyError):
            return None

    @staticmethod
    def _valid_obstacles(obstacles):
        return not any(
            not isinstance(obstacle, Polygon)
            or obstacle.is_empty
            or not obstacle.is_valid
            or obstacle.area <= 0.0
            for obstacle in obstacles
        )

    def _target_records(self, targets):
        records = []
        for target in targets:
            if isinstance(target, Polygon):
                observed = occupancy = (target,)
            else:
                observed = tuple(getattr(target, 'observed_shapes', ()))
                occupancy = tuple(getattr(target, 'occupancy_shapes', ()))
            if (
                not observed
                or not occupancy
                or not self._valid_obstacles(observed)
                or not self._valid_obstacles(occupancy)
            ):
                return ()
            records.append((observed, occupancy))
        return tuple(records)

    @staticmethod
    def _area_covers(drivable_area, solid):
        try:
            if getattr(drivable_area, 'geom_type', None) is not None:
                return bool(drivable_area.covers(Polygon(solid)))
            return bool(drivable_area.covers(solid))
        except (TypeError, ValueError, ShapelyError):
            return False

    @staticmethod
    def _obstacle_union(obstacles):
        """Exact union; overlapping observations never form an invalid collection."""
        try:
            geometry = (
                unary_union(obstacles) if obstacles else GeometryCollection())
            return geometry if geometry.is_valid else None
        except (TypeError, ValueError, ShapelyError):
            return None

    @staticmethod
    def _geometry_clearance(shape, obstacle_geometry):
        try:
            if shape.intersects(obstacle_geometry):
                return None
            if obstacle_geometry.is_empty:
                return math.inf
            return shape.distance(obstacle_geometry)
        except (TypeError, ValueError, ShapelyError):
            return None

    @classmethod
    def _obstacle_clearance(cls, shape, obstacles):
        geometry = cls._obstacle_union(tuple(obstacles))
        return None if geometry is None else cls._geometry_clearance(
            shape, geometry)
