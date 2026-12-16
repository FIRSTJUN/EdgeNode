"""Camera-free crosswalk risk gate over the shared atomic LiDAR frame."""

from dataclasses import dataclass
import math

from shapely.geometry import LineString, Point, Polygon
from .morai_speed_safety import (
    required_deceleration_distance, stopping_speed_cap)
from .obstacle_tracking import ObstacleTracking, observations_from_frame


STATES = ('CLEAR', 'APPROACH', 'DECELERATING', 'HOLD',
          'CLEAR_CONFIRMING')


@dataclass(frozen=True)
class CrosswalkLidarConfig:
    source_timeout_sec: float = .6
    input_timeout_sec: float = .6
    lookahead_m: float = 80.
    entry_margin_m: float = 1.5
    prediction_sec: float = 2.
    motion_threshold_mps: float = .15
    deceleration_mps2: float = 2.
    response_delay_sec: float = 1.6
    stop_margin_m: float = 2.
    vehicle_front_m: float = 3.80
    clear_time_sec: float = 1.
    clear_unique_frames: int = 5
    stopped_speed_kmh: float = .5

    def __post_init__(self):
        numeric = (
            self.source_timeout_sec, self.input_timeout_sec,
            self.lookahead_m, self.entry_margin_m, self.prediction_sec,
            self.motion_threshold_mps, self.deceleration_mps2,
            self.response_delay_sec, self.stop_margin_m,
            self.vehicle_front_m, self.clear_time_sec,
            self.stopped_speed_kmh)
        if (any(isinstance(v, bool) or not isinstance(v, (int, float))
                or not math.isfinite(v) for v in numeric)
                or min(numeric) < 0 or self.deceleration_mps2 <= 0
                or self.source_timeout_sec <= 0
                or self.input_timeout_sec <= 0
                or self.lookahead_m <= 0
                or type(self.clear_unique_frames) is not int
                or self.clear_unique_frames < 2):
            raise ValueError('invalid crosswalk LiDAR configuration')


def _geometry_points(geometry):
    if geometry.is_empty:
        return ()
    if hasattr(geometry, 'geoms'):
        return tuple(point for part in geometry.geoms
                     for point in _geometry_points(part))
    if hasattr(geometry, 'coords'):
        return tuple(geometry.coords)
    return ()


class CrosswalkLidarGate:
    def __init__(self, areas, config=None):
        self.areas = tuple(areas)
        if not self.areas:
            raise ValueError('official crosswalk areas are required')
        self.config = config or CrosswalkLidarConfig()
        self.tracker = ObstacleTracking(
            measurement_std_m=.2, acceleration_std_mps2=1.,
            max_missed_s=self.config.source_timeout_sec)
        self.state = 'CLEAR'
        self.reason = 'WAITING_FOR_INPUT'
        self.last_source_ns = None
        self.clear_started_ns = None
        self.clear_frames = 0
        self.latched_area_key = None
        self.last_result = self._result(active=True, cap=0.)

    def _result(self, *, active, cap, **values):
        result = dict(state=self.state, reason=self.reason, active=active,
                      cap_kmh=cap, crosswalk_distance_m=None,
                      risk_object_distance_m=None, risk_object_count=0,
                      crosswalk_ids=[], crosswalk_link_id=None,
                      source_stamp_ns=self.last_source_ns)
        result.update(values)
        return result

    def _upcoming(self, path, ego_xy):
        line = LineString(path)
        if line.is_empty or not line.is_simple or line.length <= 0:
            raise ValueError('selected path must be a finite simple line')
        ego = Point(ego_xy)
        if line.distance(ego) > 8.:
            raise ValueError('ego is not associated with selected path')
        ego_station = line.project(ego)
        candidates = []
        for area in self.areas:
            intersection = line.intersection(area.geometry)
            points = _geometry_points(intersection)
            if not points:
                continue
            stations = [line.project(Point(point[:2])) for point in points]
            ahead = [station for station in stations
                     if station >= ego_station - .5]
            if not ahead:
                continue
            distance = max(0., min(ahead) - ego_station
                           - self.config.vehicle_front_m)
            if distance <= self.config.lookahead_m:
                candidates.append((distance, area, line))
        return min(candidates, key=lambda row: row[0]) if candidates else None

    def _risks(self, area, line, tracks):
        zone = area.geometry
        entry = zone.buffer(self.config.entry_margin_m)
        path_zone = line.intersection(entry).buffer(1.56)
        risks = []
        for track in tracks:
            pieces = [Polygon(piece) for piece in track.observation.footprints]
            if any(piece.is_empty or not piece.is_valid for piece in pieces):
                raise ValueError('invalid measured LiDAR footprint')
            direct = any(piece.intersects(zone) for piece in pieces)
            velocity = track.state[2:]
            speed = float(math.hypot(*velocity))
            predicted = False
            if speed >= self.config.motion_threshold_mps:
                center = track.observation.center_xy
                motion = LineString((center, (
                    center[0] + float(velocity[0]) * self.config.prediction_sec,
                    center[1] + float(velocity[1]) * self.config.prediction_sec)))
                predicted = (motion.intersects(entry)
                             and motion.intersects(path_zone))
            if direct or predicted:
                distance = min(piece.distance(path_zone) for piece in pieces)
                risks.append((track, distance, direct, predicted))
        return risks

    def update(self, frame, path, ego_xy, speed_kmh, now_ns,
               *, pose_received_ns, speed_received_ns):
        c = self.config
        try:
            status = frame['status']
            source_ns = status['source_stamp_ns']
            if (frame.get('schema_version') != 1
                    or frame.get('frame_id') != 'map'
                    or not str(status.get('state', '')).startswith('READY_')
                    or type(source_ns) is not int or source_ns <= 0
                    or (self.last_source_ns is not None
                        and source_ns <= self.last_source_ns)
                    or not -50_000_000 <= now_ns - source_ns <= int(
                        c.source_timeout_sec * 1e9)
                    or not 0 <= now_ns - pose_received_ns <= int(
                        c.input_timeout_sec * 1e9)
                    or not 0 <= now_ns - speed_received_ns <= int(
                        c.input_timeout_sec * 1e9)
                    or not math.isfinite(speed_kmh) or speed_kmh < 0
                    or len(path) < 2
                    or any(len(point) != 2 or not all(map(math.isfinite, point))
                           for point in path)
                    or len(ego_xy) != 2
                    or not all(map(math.isfinite, ego_xy))):
                raise ValueError('stale or invalid crosswalk input')
            observations = observations_from_frame(frame)
            tracks = self.tracker.update(source_ns, observations)
            self.last_source_ns = source_ns
            upcoming = self._upcoming(path, ego_xy)
        except (KeyError, TypeError, ValueError, OverflowError):
            self.state = 'HOLD'
            self.reason = 'INPUT_INVALID_OR_STALE'
            self.clear_started_ns = None
            self.clear_frames = 0
            self.last_result = self._result(active=True, cap=0.)
            return self.last_result

        if upcoming is None:
            risks = []
            distance = None
            area = None
        else:
            distance, area, line = upcoming
            risks = self._risks(area, line, tracks)
        if risks:
            self.latched_area_key = area.key
            self.clear_started_ns = None
            self.clear_frames = 0
            cap = stopping_speed_cap(
                distance, c.deceleration_mps2,
                c.response_delay_sec, c.stop_margin_m)
            required = required_deceleration_distance(
                speed_kmh, 0., deceleration_mps2=c.deceleration_mps2,
                delay_s=c.response_delay_sec, margin_m=c.stop_margin_m)
            retained_without_current_measurement = any(
                row[0].observed_ns < source_ns for row in risks)
            if retained_without_current_measurement:
                self.state, self.reason, cap = (
                    'HOLD', 'CROSSWALK_RISK_MISSED_OR_OCCLUDED', 0.)
            elif cap <= c.stopped_speed_kmh or (
                    speed_kmh <= c.stopped_speed_kmh
                    and distance <= c.stop_margin_m + .5):
                self.state, self.reason, cap = (
                    'HOLD', 'CROSSWALK_RISK_HOLD', 0.)
            elif distance <= required:
                self.state, self.reason = (
                    'DECELERATING', 'CROSSWALK_RISK_BRAKING')
            else:
                self.state, self.reason = (
                    'APPROACH', 'CROSSWALK_RISK_APPROACH')
            self.last_result = self._result(
                active=True, cap=max(0., cap),
                crosswalk_distance_m=distance,
                risk_object_distance_m=min(row[1] for row in risks),
                risk_object_count=len(risks),
                crosswalk_ids=list(area.identifiers),
                crosswalk_link_id=area.link_id,
                required_stop_distance_m=required)
            return self.last_result

        if self.latched_area_key is not None:
            if self.clear_started_ns is None:
                self.clear_started_ns = source_ns
                self.clear_frames = 1
            else:
                self.clear_frames += 1
            elapsed = max(0., (source_ns - self.clear_started_ns) / 1e9)
            if (self.clear_frames < c.clear_unique_frames
                    or elapsed < c.clear_time_sec):
                self.state = 'CLEAR_CONFIRMING'
                self.reason = 'CROSSWALK_CLEAR_CONFIRMING'
                self.last_result = self._result(
                    active=True, cap=0., crosswalk_distance_m=distance,
                    clear_unique_frames=self.clear_frames,
                    clear_elapsed_sec=elapsed,
                    crosswalk_ids=([] if area is None
                                   else list(area.identifiers)),
                    crosswalk_link_id=(None if area is None else area.link_id))
                return self.last_result
            self.latched_area_key = None
        self.state = 'CLEAR'
        self.reason = ('NO_UPCOMING_CROSSWALK' if area is None
                       else 'CROSSWALK_CLEAR')
        self.clear_started_ns = None
        self.clear_frames = 0
        self.last_result = self._result(
            active=False, cap=None, crosswalk_distance_m=distance,
            crosswalk_ids=([] if area is None else list(area.identifiers)),
            crosswalk_link_id=(None if area is None else area.link_id))
        return self.last_result

    def stale(self, now_ns):
        if (self.last_source_ns is None or now_ns - self.last_source_ns
                > int(self.config.source_timeout_sec * 1e9)):
            self.state = 'HOLD'
            self.reason = 'LIDAR_SOURCE_STALE'
            self.last_result = self._result(active=True, cap=0.)
        return self.last_result
