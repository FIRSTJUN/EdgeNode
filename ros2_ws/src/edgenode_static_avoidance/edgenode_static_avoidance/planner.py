"""Static obstacle filtering and one-shot continuous avoidance planning."""
from dataclasses import dataclass
import math

from shapely.errors import ShapelyError
from shapely.geometry import GeometryCollection, Polygon
from shapely.ops import unary_union

from edgenode_planning.avoidance_geometry import swept_body
from edgenode_planning.lattice_path import curvatures
from edgenode_planning.morai_speed_safety import required_deceleration_distance
from edgenode_planning.vehicle_geometry import morai_sonata_collision_envelope

from .path_shifter import ShiftProfile, generate_shifted_path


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

        candidates = []
        for side, lane_pair in lane_pairs.items():
            candidate = self._candidate(
                side, lane_pair, ego_station_m, ego_speed_kmh, obstacles,
                drivable_area, nominal_target_speed_kmh,
                target_index, obstacle_start_m, obstacle_end_m,
                boundary_reason, target_occupancies)
            if candidate is not None:
                candidates.append(candidate)
        if not candidates:
            return None
        return max(
            candidates,
            key=lambda plan: (plan.minimum_clearance_m, -abs(
                plan.profile.entry_end_m - plan.profile.entry_start_m),
                plan.side == 'left'))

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

    def _candidate(
        self, side, lane_pair, ego_station_m, ego_speed_kmh, obstacles,
        drivable_area, nominal_target_speed_kmh,
        target_index, obstacle_start_m, obstacle_end_m,
        boundary_reason, target_occupancies,
    ):
        cfg = self.config
        validation_obstacles = tuple(obstacles) + tuple(target_occupancies)
        row = lane_pair.at(0.5 * (obstacle_start_m + obstacle_end_m))
        if row is None:
            return None
        shift_m = abs(float(row['separation']))
        if not math.isfinite(shift_m) or shift_m <= self.body.width_m * 0.5:
            return None

        transition_m = self._transition_distance(shift_m)
        entry_end_m = (
            obstacle_start_m - self._front_extent_m - cfg.longitudinal_margin_m)
        entry_start_m = entry_end_m - transition_m
        return_start_m = self._return_start(obstacle_end_m)
        return_end_m = return_start_m + transition_m
        if entry_start_m < ego_station_m + cfg.minimum_prepare_m:
            return None
        required_20_m = required_deceleration_distance(
            ego_speed_kmh, cfg.avoidance_speed_kmh,
            deceleration_mps2=cfg.approach_deceleration_mps2,
            delay_s=cfg.braking_delay_s, margin_m=cfg.braking_margin_m)
        if entry_start_m - ego_station_m + 1e-9 < required_20_m:
            return None
        original_length = getattr(
            lane_pair, 'original_length', lane_pair.length)
        if (
            return_end_m > lane_pair.length
            or return_end_m + cfg.post_return_m > original_length
        ):
            return None

        profile = ShiftProfile(
            entry_start_m, entry_end_m, return_start_m, return_end_m)
        path = generate_shifted_path(
            lane_pair, profile, max(0.0, ego_station_m - 2.0),
            return_end_m + cfg.post_return_m, cfg.path_spacing_m)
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
                cfg.lateral_acceleration_limit_mps2 / maximum_curvature))
        avoidance_speed_kmh = min(cfg.avoidance_speed_kmh, curve_speed_kmh)
        required_path_m = required_deceleration_distance(
            ego_speed_kmh, avoidance_speed_kmh,
            deceleration_mps2=cfg.approach_deceleration_mps2,
            delay_s=cfg.braking_delay_s, margin_m=cfg.braking_margin_m)
        if entry_start_m - ego_station_m + 1e-9 < required_path_m:
            return None
        obstacle_geometry = self._obstacle_union(validation_obstacles)
        if obstacle_geometry is None:
            return None
        validated = self._validate_candidate_sweeps(
            path_poses, obstacle_geometry, drivable_area, boundary_reason)
        if validated is None:
            return None
        swept_solids, swept_shapes, clearance = validated
        target_speed = self._target_speed(
            ego_station_m, entry_start_m, nominal_target_speed_kmh,
            avoidance_speed_kmh)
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
        )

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
        obstacles = tuple(obstacles)
        if (
            lane_pair is None
            or not math.isfinite(ego_station_m)
            or not obstacles
            or not self._valid_obstacles(obstacles)
        ):
            return False
        records = self._target_records(obstacles)
        return bool(records and self._nearest_path_obstacle(
            lane_pair, ego_station_m, records) is not None)

    def remaining_path_clear(self, plan, ego_station_m, obstacles):
        """Validate the retained path against the newest complete footprint frame."""
        if not isinstance(plan, StaticAvoidancePlan) or not math.isfinite(ego_station_m):
            return False
        obstacles = tuple(obstacles)
        if not self._valid_obstacles(obstacles):
            return False
        obstacle_geometry = self._obstacle_union(obstacles)
        if obstacle_geometry is None:
            return False
        start_m = ego_station_m - self._rear_extent_m
        for end_m, shape in zip(plan.stations_m[1:], plan.swept_shapes):
            if end_m < start_m:
                continue
            if self._geometry_clearance(shape, obstacle_geometry) is None:
                return False
        return True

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
