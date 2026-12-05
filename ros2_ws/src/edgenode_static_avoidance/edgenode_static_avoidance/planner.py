"""Static obstacle filtering and one-shot continuous avoidance planning."""
from dataclasses import dataclass
import math

from shapely.geometry import Polygon

from edgenode_planning.avoidance_geometry import swept_body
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
    approach_deceleration_mps2: float = 2.0
    lateral_acceleration_limit_mps2: float = 1.2

    def __post_init__(self):
        values = tuple(self.__dict__.values())
        if not all(isinstance(value, (int, float)) and math.isfinite(value) and value > 0.0
                   for value in values):
            raise ValueError('all static avoidance parameters must be positive and finite')
        if self.avoidance_speed_kmh > 20.0:
            raise ValueError('Phase B avoidance speed cannot exceed 20 km/h')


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

        reference_pair = next(iter(lane_pairs.values()))
        target = self._nearest_path_obstacle(reference_pair, ego_station_m, obstacles)
        if target is None:
            return None
        target_index, obstacle_start_m, obstacle_end_m = target

        candidates = []
        for side, lane_pair in lane_pairs.items():
            candidate = self._candidate(
                side, lane_pair, ego_station_m, ego_speed_kmh, obstacles,
                drivable_area, nominal_target_speed_kmh,
                target_index, obstacle_start_m, obstacle_end_m,
                boundary_reason)
            if candidate is not None:
                candidates.append(candidate)
        if not candidates:
            return None
        return max(
            candidates,
            key=lambda plan: (plan.minimum_clearance_m, -abs(
                plan.profile.entry_end_m - plan.profile.entry_start_m),
                plan.side == 'left'))

    def _nearest_path_obstacle(self, lane_pair, ego_station_m, obstacles):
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
        for index, obstacle in enumerate(obstacles):
            if not any(sweep.intersects(obstacle) for sweep in sweeps):
                continue
            stations = [lane_pair.original_index.project(point) for point in obstacle.exterior.coords]
            stations = [station for station in stations if math.isfinite(station)]
            if not stations or max(stations) < ego_station_m - self._rear_extent_m:
                continue
            matches.append((max(ego_station_m, min(stations)), max(stations), index))
        if not matches:
            return None
        obstacle_start_m, obstacle_end_m, index = min(matches)
        return index, obstacle_start_m, obstacle_end_m

    def _candidate(
        self, side, lane_pair, ego_station_m, ego_speed_kmh, obstacles,
        drivable_area, nominal_target_speed_kmh,
        target_index, obstacle_start_m, obstacle_end_m,
        boundary_reason,
    ):
        cfg = self.config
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
        return_start_m = (
            obstacle_end_m + self._rear_extent_m + cfg.longitudinal_margin_m)
        return_end_m = return_start_m + transition_m
        if entry_start_m < ego_station_m + cfg.minimum_prepare_m:
            return None
        if return_end_m + cfg.post_return_m > lane_pair.length:
            return None

        profile = ShiftProfile(
            entry_start_m, entry_end_m, return_start_m, return_end_m)
        path = generate_shifted_path(
            lane_pair, profile, max(0.0, ego_station_m - 2.0),
            return_end_m + cfg.post_return_m, cfg.path_spacing_m)
        path_poses = self._poses(path.points)
        if path_poses is None:
            return None
        swept_solids = []
        swept_shapes = []
        clearance = math.inf
        for solid, shape in self._swept_solids(path_poses):
            if not self._area_covers(drivable_area, solid):
                return None
            if boundary_reason is not None:
                try:
                    if boundary_reason(solid):
                        return None
                except (TypeError, ValueError):
                    return None
            if any(shape.intersects(obstacle) for obstacle in obstacles):
                return None
            swept_solids.append(solid)
            swept_shapes.append(shape)
            clearance = min(
                clearance, *(shape.distance(obstacle) for obstacle in obstacles))
        target_speed = self._target_speed(
            ego_station_m, entry_start_m, nominal_target_speed_kmh)
        if target_speed <= 0.0:
            return None
        return StaticAvoidancePlan(
            side=side,
            points=path.points,
            stations_m=path.stations_m,
            profile=profile,
            target_obstacle_index=target_index,
            target_speed_kmh=target_speed,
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
                nominal_target_speed_kmh)
        return min(float(nominal_target_speed_kmh), self.config.avoidance_speed_kmh)

    def remaining_path_clear(self, plan, ego_station_m, obstacles):
        """Validate the retained path against the newest complete footprint frame."""
        if not isinstance(plan, StaticAvoidancePlan) or not math.isfinite(ego_station_m):
            return False
        obstacles = tuple(obstacles)
        if not self._valid_obstacles(obstacles):
            return False
        start_m = ego_station_m - self._rear_extent_m
        for end_m, shape in zip(plan.stations_m[1:], plan.swept_shapes):
            if end_m < start_m:
                continue
            if any(shape.intersects(obstacle) for obstacle in obstacles):
                return False
        return True

    def _transition_distance(self, shift_m):
        cfg = self.config
        speed_mps = cfg.avoidance_speed_kmh / 3.6
        acceleration_distance = speed_mps * math.sqrt(
            self._QUINTIC_SECOND_DERIVATIVE_MAX * shift_m
            / cfg.lateral_acceleration_limit_mps2)
        return max(cfg.minimum_transition_m, acceleration_distance)

    def _target_speed(self, ego_station_m, entry_start_m, nominal_target_speed_kmh):
        cfg = self.config
        distance = max(0.0, entry_start_m - ego_station_m)
        avoidance_mps = cfg.avoidance_speed_kmh / 3.6
        envelope_kmh = 3.6 * math.sqrt(
            avoidance_mps * avoidance_mps
            + 2.0 * cfg.approach_deceleration_mps2 * distance)
        return min(float(nominal_target_speed_kmh), max(cfg.avoidance_speed_kmh, envelope_kmh))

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

    @staticmethod
    def _valid_obstacles(obstacles):
        return not any(
            not isinstance(obstacle, Polygon)
            or obstacle.is_empty
            or not obstacle.is_valid
            or obstacle.area <= 0.0
            for obstacle in obstacles
        )

    @staticmethod
    def _area_covers(drivable_area, solid):
        try:
            if getattr(drivable_area, 'geom_type', None) is not None:
                return bool(drivable_area.covers(Polygon(solid)))
            return bool(drivable_area.covers(solid))
        except (TypeError, ValueError):
            return False
