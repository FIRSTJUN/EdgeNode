"""Camera-free crosswalk risk gate over the shared atomic LiDAR frame."""

from dataclasses import dataclass
import math

from shapely.geometry import LineString, Point, Polygon
from .morai_speed_safety import (
    required_deceleration_distance, stopping_speed_cap)
from .obstacle_tracking import ObstacleTracking, observations_from_frame


def _has_vehicle_sized_footprint(pieces):
    # A fragmented or partial observation cannot establish vehicle size.
    if len(pieces) != 1:
        return False
    rectangle = pieces[0].minimum_rotated_rectangle
    if rectangle.geom_type != 'Polygon':
        return False
    corners = rectangle.exterior.coords
    width, length = sorted((math.dist(corners[0], corners[1]),
                            math.dist(corners[1], corners[2])))
    return width >= 1.4 and length >= 2.5


STATES = ('CLEAR', 'APPROACH', 'DECELERATING', 'HOLD',
          'CLEAR_CONFIRMING')


@dataclass(frozen=True)
class CrosswalkLidarConfig:
    source_timeout_sec: float = .6
    input_timeout_sec: float = .6
    path_timeout_sec: float = .75
    lookahead_m: float = 80.
    entry_margin_m: float = 1.5
    prediction_sec: float = 2.
    maximum_prediction_sec: float = 8.
    arrival_guard_sec: float = .5
    motion_threshold_mps: float = .15
    deceleration_mps2: float = 2.
    response_delay_sec: float = 1.6
    stop_margin_m: float = 2.
    vehicle_front_m: float = 3.80
    clear_time_sec: float = 1.
    clear_unique_frames: int = 5
    stopped_speed_kmh: float = .5
    stationary_revalidation_m: float = .75

    def __post_init__(self):
        numeric = (
            self.source_timeout_sec, self.input_timeout_sec,
            self.path_timeout_sec,
            self.lookahead_m, self.entry_margin_m, self.prediction_sec,
            self.maximum_prediction_sec, self.arrival_guard_sec,
            self.motion_threshold_mps, self.deceleration_mps2,
            self.response_delay_sec, self.stop_margin_m,
            self.vehicle_front_m, self.clear_time_sec,
            self.stopped_speed_kmh, self.stationary_revalidation_m)
        if (any(isinstance(v, bool) or not isinstance(v, (int, float))
                or not math.isfinite(v) for v in numeric)
                or min(numeric) < 0 or self.deceleration_mps2 <= 0
                or self.source_timeout_sec <= 0
                or self.input_timeout_sec <= 0
                or self.path_timeout_sec <= 0
                or self.lookahead_m <= 0
                or self.maximum_prediction_sec < self.prediction_sec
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
        self.last_source_received_ns = None
        self.latest_tracks = ()
        self.clear_started_ns = None
        self.clear_frames = 0
        self.latched_area_key = None
        self.latched_area = None
        self.latched_path = None
        self.latched_pose_xy = None
        self.last_prediction_horizon_sec = None
        self.last_result = self._result(active=True, cap=0.)

    def _result(self, *, active, cap, **values):
        result = dict(state=self.state, reason=self.reason, active=active,
                      cap_kmh=cap, crosswalk_distance_m=None,
                      risk_object_distance_m=None, risk_object_count=0,
                      crosswalk_ids=[], crosswalk_link_id=None,
                      source_stamp_ns=self.last_source_ns,
                      source_received_ns=self.last_source_received_ns,
                      prediction_horizon_sec=self.last_prediction_horizon_sec)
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

    def _latched_context(self, ego_xy):
        if self.latched_area is None or self.latched_path is None:
            return None
        line = LineString(self.latched_path)
        ego = Point(ego_xy)
        intersection = line.intersection(self.latched_area.geometry)
        points = _geometry_points(intersection)
        if not points or line.distance(ego) > 8.:
            return None
        station = line.project(ego)
        entries = [line.project(Point(point[:2])) for point in points]
        distance = max(0., min(entries) - station
                       - self.config.vehicle_front_m)
        return distance, self.latched_area, line

    def _ingest_lidar(self, frame, now_ns):
        """Accept LiDAR independently of path, speed and drive state."""
        c = self.config
        status = frame['status']
        source_ns = status['source_stamp_ns']
        if (frame.get('schema_version') != 1
                or frame.get('frame_id') != 'map'
                or not str(status.get('state', '')).startswith('READY_')
                or type(source_ns) is not int or source_ns <= 0
                or not -50_000_000 <= now_ns - source_ns <= int(
                    c.source_timeout_sec * 1e9)):
            raise ValueError('invalid or stale LiDAR frame')
        if self.last_source_ns is not None:
            if source_ns == self.last_source_ns:
                return False
            if source_ns < self.last_source_ns:
                raise ValueError('out-of-order LiDAR frame')
        observations = observations_from_frame(frame)
        self.latest_tracks = self.tracker.update(source_ns, observations)
        self.last_source_ns = source_ns
        self.last_source_received_ns = now_ns
        return True

    def _risks(self, area, line, tracks, distance_m, speed_kmh):
        zone = area.geometry
        entry = zone.buffer(self.config.entry_margin_m)
        path_zone = line.intersection(entry).buffer(1.56)
        speed_mps = speed_kmh / 3.6
        if speed_mps > self.config.stopped_speed_kmh / 3.6:
            arrival_sec = distance_m / speed_mps
        elif self.latched_area_key is not None:
            # While stopped, keep evaluating a person already approaching the
            # crossing instead of releasing merely because Ego has no speed.
            arrival_sec = self.config.maximum_prediction_sec
        else:
            arrival_sec = self.config.prediction_sec
        braking_sec = (self.config.response_delay_sec
                       + speed_mps / self.config.deceleration_mps2)
        prediction_sec = min(
            self.config.maximum_prediction_sec,
            max(self.config.prediction_sec,
                arrival_sec + self.config.arrival_guard_sec,
                braking_sec))
        self.last_prediction_horizon_sec = prediction_sec
        risks = []
        for track in tracks:
            pieces = [Polygon(piece) for piece in track.observation.footprints]
            if any(piece.is_empty or not piece.is_valid for piece in pieces):
                raise ValueError('invalid measured LiDAR footprint')
            direct = any(piece.intersects(zone) for piece in pieces)
            # NGII B3 is painted marking geometry, not a filled pedestrian
            # occupancy polygon. A person can stand between or just beside
            # the paint while already overlapping the selected vehicle path.
            # Require both the official entry buffer and the current path body
            # corridor so unrelated roadside objects do not become risk.
            entry_conflict = any(
                piece.intersects(entry) and piece.intersects(path_zone)
                for piece in pieces)
            velocity = track.state[2:]
            speed = float(math.hypot(*velocity))
            predicted = False
            if speed >= self.config.motion_threshold_mps:
                center = track.observation.center_xy
                motion = LineString((center, (
                    center[0] + float(velocity[0]) * prediction_sec,
                    center[1] + float(velocity[1]) * prediction_sec)))
                predicted = (motion.intersects(entry)
                             and motion.intersects(path_zone))
            # A vehicle-sized solid touching only the markings remains an
            # obstacle for the driving planners. Keep this gate's protection
            # for present or predicted corridor conflicts of any size.
            if (direct and not entry_conflict and not predicted
                    and _has_vehicle_sized_footprint(pieces)):
                direct = False
            if direct or entry_conflict or predicted:
                distance = min(piece.distance(path_zone) for piece in pieces)
                risks.append((
                    track, distance, direct, predicted, entry_conflict))
        return risks

    def update(self, frame, path, ego_xy, speed_kmh, now_ns,
               *, pose_received_ns, speed_received_ns,
               path_received_ns=None):
        c = self.config
        try:
            accepted = self._ingest_lidar(frame, now_ns)
        except (KeyError, TypeError, ValueError, OverflowError):
            self.state = 'HOLD'
            self.reason = 'LIDAR_INPUT_INVALID_OR_STALE'
            self.clear_started_ns = None
            self.clear_frames = 0
            self.last_result = self._result(active=True, cap=0.)
            return self.last_result

        # A repeated transport sample cannot prove an additional safe frame.
        if not accepted:
            return self.last_result
        source_ns = self.last_source_ns

        pose_fresh = (len(ego_xy) == 2
                      and all(map(math.isfinite, ego_xy))
                      and 0 <= now_ns - pose_received_ns <= int(
                          c.input_timeout_sec * 1e9))
        speed_fresh = (isinstance(speed_kmh, (int, float))
                       and not isinstance(speed_kmh, bool)
                       and math.isfinite(speed_kmh) and speed_kmh >= 0
                       and 0 <= now_ns - speed_received_ns <= int(
                           c.input_timeout_sec * 1e9))
        if not pose_fresh or not speed_fresh:
            self.state = 'HOLD'
            self.reason = ('POSE_INPUT_STALE_HOLD' if not pose_fresh
                           else 'SPEED_INPUT_STALE_HOLD')
            self.clear_started_ns = None
            self.clear_frames = 0
            self.last_result = self._result(active=True, cap=0.)
            return self.last_result

        path_valid = (len(path) >= 2
                      and all(len(point) == 2
                              and all(map(math.isfinite, point))
                              for point in path))
        if path_received_ns is None and path_valid:
            path_received_ns = now_ns
        path_fresh = (path_valid and type(path_received_ns) is int
                      and 0 <= now_ns - path_received_ns <= int(
                          c.path_timeout_sec * 1e9))
        upcoming = None
        if path_fresh:
            try:
                upcoming = self._upcoming(path, ego_xy)
            except (TypeError, ValueError):
                path_fresh = False

        # A stop request may make selected_plan invalid or empty.  Continue
        # checking the exact crosswalk/path that caused the stop, but permit
        # release on that retained geometry only while fresh localization
        # proves the vehicle stayed at the same stop context.
        using_latched_context = False
        if self.latched_area_key is not None:
            latched = self._latched_context(ego_xy)
            if latched is None:
                self.state = 'HOLD'
                self.reason = 'LATCHED_STOP_CONTEXT_UNPROVEN'
                self.clear_started_ns = None
                self.clear_frames = 0
                self.last_result = self._result(active=True, cap=0.)
                return self.last_result
            upcoming = latched
            using_latched_context = not path_fresh
        elif path_fresh:
            # A fresh selected path supersedes the stop-time release cache.
            self.latched_area = None
            self.latched_path = None
            self.latched_pose_xy = None
        elif self.latched_area is not None:
            # After this gate releases its cap, Behavior Manager may need one
            # cycle to publish an uncapped valid plan.  Keep observing fresh
            # LiDAR against the stop geometry during that gap.  Old geometry
            # may prove continued clearance only while Ego is still stopped
            # at the same place; it never authorizes motion elsewhere.
            latched = self._latched_context(ego_xy)
            if (latched is None or speed_kmh > c.stopped_speed_kmh
                    or self.latched_pose_xy is None
                    or math.dist(tuple(ego_xy), self.latched_pose_xy)
                    > c.stationary_revalidation_m):
                self.state = 'HOLD'
                self.reason = 'RELEASED_PATH_REFRESH_REQUIRED'
                self.clear_started_ns = None
                self.clear_frames = 0
                self.last_result = self._result(active=True, cap=0.)
                return self.last_result
            upcoming = latched
            using_latched_context = True
        elif not path_fresh:
            self.state = 'HOLD'
            self.reason = 'WAITING_FOR_VALID_SELECTED_PATH'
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
            risks = self._risks(
                area, line, self.latest_tracks, distance, speed_kmh)
        if risks:
            self.latched_area_key = area.key
            self.latched_area = area
            self.latched_path = tuple(path) if path_fresh else self.latched_path
            if any(row[0].observed_ns == source_ns for row in risks):
                self.latched_pose_xy = (
                    tuple(ego_xy)
                    if speed_kmh <= c.stopped_speed_kmh else None)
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
                entry_conflict_count=sum(bool(row[4]) for row in risks),
                predicted_risk_count=sum(bool(row[3]) for row in risks),
                crosswalk_ids=list(area.identifiers),
                crosswalk_link_id=area.link_id,
                required_stop_distance_m=required)
            return self.last_result

        if self.latched_area_key is not None:
            if using_latched_context:
                if speed_kmh <= c.stopped_speed_kmh:
                    if self.latched_pose_xy is None:
                        # First fresh stopped pose establishes the release
                        # reference; later frames must remain near it.
                        self.latched_pose_xy = tuple(ego_xy)
                    retained_release_unproven = math.dist(
                        tuple(ego_xy), self.latched_pose_xy
                    ) > c.stationary_revalidation_m
                else:
                    retained_release_unproven = True
                if retained_release_unproven:
                    self.state = 'HOLD'
                    self.reason = 'RETAINED_PATH_RELEASE_UNPROVEN'
                    self.clear_started_ns = None
                    self.clear_frames = 0
                    self.last_result = self._result(
                        active=True, cap=0., crosswalk_distance_m=distance,
                        crosswalk_ids=list(self.latched_area.identifiers),
                        crosswalk_link_id=self.latched_area.link_id)
                    return self.last_result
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
            # Retain stop geometry briefly as a release cache.  It prevents
            # our own cap=0 selected plan from immediately recreating HOLD;
            # fresh path reception clears this cache above.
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
