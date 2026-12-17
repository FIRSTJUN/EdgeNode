"""Live-state Phase D path generation and conservative traffic checks."""
from dataclasses import dataclass, replace
import math

import numpy as np
from shapely.errors import ShapelyError
from shapely.geometry import Polygon
from shapely.ops import unary_union

from edgenode_planning.avoidance_geometry import (
    bounds_distance, convex_hull, inflate, polygon_bounds, polygon_distance, swept_body)
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.hdmap_boundaries import HDMapBoundaries
from edgenode_planning.lane_geometry import LaneNetwork, PolylineIndex, arc, sample
from edgenode_planning.surveyed_road_artifact import load_artifact
from edgenode_planning.vehicle_geometry import morai_sonata_collision_envelope
from edgenode_static_avoidance.reference_path import (
    ReferenceLanePair, adjacent_lattice_paths, live_route_links,
    reference_slice, resolve_route_index)


@dataclass(frozen=True)
class TrafficTrack:
    identifier: int
    center: np.ndarray
    velocity: np.ndarray
    covariance: np.ndarray
    footprints: tuple
    motion: str
    lane_id: str
    observed_ns: int
    confidence: float
    state_source_ns: int = 0


def associate_vehicle_surfaces(tracks, target_id, tangent, now_ns):
    """Keep every measured solid, with shared motion for a split vehicle."""
    lead = next((t for t in tracks if t.identifier == target_id), None)
    if (lead is None or lead.motion != 'MOVING' or lead.velocity @ tangent <= .3
            or not 0 <= now_ns - lead.observed_ns <= 600_000_000):
        return tracks
    axes = np.array((tangent, (-tangent[1], tangent[0])))
    half = np.array((4.93, 2.12)) / 2.
    parts, separate = list(lead.footprints), []
    observed = lead.observed_ns
    for track in tracks:
        if track is lead:
            continue
        # Only an unresolved component inside the same passenger-car
        # envelope may share its motion. Test both the fitted centres and
        # the full extent of all measured surfaces in road coordinates.
        if (track.motion == 'UNKNOWN' and track.state_source_ns == lead.state_source_ns
                and 0 <= now_ns - track.observed_ns <= 600_000_000
                and np.all(np.abs(axes @ (track.center-lead.center)) <= half)):
            vertices = np.array([p for piece in (*parts, *track.footprints)
                                 for p in piece]) @ axes.T
            if np.all(np.ptp(vertices, axis=0) <= 2.*half):
                parts.extend(track.footprints)
                observed = max(observed, track.observed_ns)
                continue
        separate.append(track)
    if len(parts) == len(lead.footprints):
        return tracks
    return (*separate, replace(lead, footprints=tuple(parts), observed_ns=observed))


@dataclass(frozen=True)
class Candidate:
    points: tuple
    side: str
    transition_m: float
    speed_kmh: float
    minimum_gap_m: float
    maximum_curvature: float
    score: float
    pair: object


def parse_tracks(payload):
    rows = []
    for raw in payload.get('tracks', ()):
        try:
            center = np.asarray(raw['center_xy'], dtype=float)
            velocity = np.asarray(raw['velocity_xy_mps'], dtype=float)
            covariance = np.asarray(raw['covariance'], dtype=float)
            pieces = tuple(tuple(tuple(map(float, point)) for point in piece)
                           for piece in raw['footprints'])
            lane = raw.get('lane') or {}
            values = np.concatenate((center, velocity, covariance.reshape(-1)))
            if (
                center.shape != (2,) or velocity.shape != (2,)
                or covariance.shape != (4, 4) or not np.isfinite(values).all()
                or not pieces or any(len(piece) < 3 for piece in pieces)
                or raw.get('motion') not in ('STATIC', 'MOVING', 'UNKNOWN')
            ):
                continue
            rows.append(TrafficTrack(
                int(raw['id']), center, velocity, covariance, pieces,
                str(raw['motion']), str(lane.get('link_id', '')),
                int(raw['observed_ns']), float(raw.get('confidence_score', 0.0)),
                int(raw.get('state_source_ns', raw['observed_ns']))))
        except (KeyError, TypeError, ValueError, OverflowError):
            continue
    return tuple(rows)


class DynamicOvertakePlanner:
    """Generate no path unless map, body, traffic and timing gates all pass."""

    def __init__(self, config):
        self.map = DijkstraPlanner(config['mgeo_dir'])
        self.route = self.map.plan_route(
            config['route_start_link_id'], config['route_node_ids'])
        if self.route is None:
            raise ValueError('Phase D route unavailable')
        self.network = LaneNetwork(
            self.map, require_explicit_permission=False,
            morai_unmarked_junction_experiment=True)
        self.boundaries = HDMapBoundaries(
            config['boundary_dir'], config['mgeo_dir'])
        self.network.boundaries = self.boundaries
        self.network.road_corridor = self.boundaries.road_surface_corridor(
            self.network)
        self.road = load_artifact(
            config['surveyed_road_file'], config['surveyed_road_sha256'],
            self.network)
        self.network.road_corridor = self.road
        self.body = morai_sonata_collision_envelope()
        self.clearance_m = float(config['minimum_traffic_clearance_m'])
        self.prediction_s = float(config['prediction_horizon_s'])
        self.lateral_accel = float(config['maximum_lateral_accel_mps2'])
        self.tracking_margin = float(config['tracking_margin_m'])
        self.control_horizon = float(config['control_path_horizon_m'])
        self.adjacent_offset = float(
            config.get('adjacent_lane_clearance_offset_m', 0.25))
        self.last_candidate_rejections = {}
        self.last_geometry_reason = ''

    def pairs(self, reference_points, progress_m, current_link):
        reference = reference_slice(
            reference_points, progress_m, progress_m + 320.0)
        if len(reference) < 2:
            return ()
        route_ids = live_route_links(self.network, current_link, reference)
        route_index = 0 if route_ids else resolve_route_index(
            self.route, self.map, current_link, progress_m)
        if route_index is None:
            return ()
        if not route_ids:
            route_ids = tuple(self.route['link_ids'])
        result = []
        for side in ('left', 'right'):
            native_paths = adjacent_lattice_paths(
                self.network, current_link, side, route_ids,
                route_link_index=route_index)
            for native in native_paths:
                if getattr(native, 'hops', 1) != 1:
                    continue
                if not self.road.authorizes(native.ids, side):
                    continue
                try:
                    pair = ReferenceLanePair(reference, native)
                except ValueError:
                    continue
                if pair.length >= 120.0:
                    result.append(pair)
        return tuple(result)

    @staticmethod
    def _bezier(start, start_yaw, target, target_tangent, length_m):
        p0 = np.asarray(start[:2], dtype=float)
        p3 = np.asarray(target[:2], dtype=float)
        t0 = np.asarray((math.cos(start_yaw), math.sin(start_yaw)))
        t1 = np.asarray(target_tangent, dtype=float)
        scale = min(length_m / 3.0, math.dist(p0, p3) / 2.0 + 3.0)
        p1 = p0 + scale * t0
        p2 = p3 - scale * t1
        count = max(12, int(math.ceil(length_m / 0.75)))
        result = []
        for u in np.linspace(0.0, 1.0, count + 1):
            point = ((1-u)**3*p0 + 3*(1-u)**2*u*p1
                     + 3*(1-u)*u*u*p2 + u**3*p3)
            result.append((float(point[0]), float(point[1]), 0.0))
        return result

    def _lane_sample(self, pair, row, lane):
        point, tangent = row[lane]
        if lane != 'adjacent' or self.adjacent_offset <= 0.0:
            return point, tangent
        sign = 1.0 if pair.side == 'left' else -1.0
        normal = (-tangent[1], tangent[0])
        return ((point[0] + sign*self.adjacent_offset*normal[0],
                 point[1] + sign*self.adjacent_offset*normal[1],
                 point[2]), tangent)

    def _append_lane(self, points, pair, start_m, end_m, lane):
        station = start_m + 0.75
        while station < end_m - 1e-9:
            row = pair.at(station)
            if row is None:
                break
            points.append(tuple(self._lane_sample(pair, row, lane)[0]))
            station += 0.75
        row = pair.at(min(end_m, pair.length))
        if row is not None:
            points.append(tuple(self._lane_sample(pair, row, lane)[0]))

    def path(self, pair, pose, mode, transition_m):
        station = max(0.0, min(pair.length, pair.original_index.project(pose[:2])))
        end = station + transition_m
        if end + 20.0 > pair.length:
            return ()
        target = pair.at(end)
        if target is None:
            return ()
        lane = 'adjacent' if mode == 'OUT' else 'original'
        point, tangent = self._lane_sample(pair, target, lane)
        points = self._bezier(pose, pose[2], point, tangent, transition_m)
        # After the return the normal planner owns the next bend. Supply
        # the entire shift and its 20 m run-out, checked as one path.
        stop = end + 20.0 if mode == 'IN' else station + self.control_horizon
        self._append_lane(
            points, pair, end, min(pair.length, stop), lane)
        return tuple(points)

    def lane_path(self, pair, pose, lane, transition_m=5.0):
        station = max(0.0, min(pair.length, pair.original_index.project(pose[:2])))
        if transition_m <= 0.0 or station + transition_m > pair.length:
            return ()
        row = pair.at(station + transition_m)
        if row is None:
            return ()
        point, tangent = self._lane_sample(pair, row, lane)
        points = self._bezier(pose, pose[2], point, tangent, transition_m)
        self._append_lane(
            points, pair, station + transition_m,
            min(pair.length, station + self.control_horizon), lane)
        return tuple(points)

    @staticmethod
    def _poses(points):
        result = []
        for index, point in enumerate(points):
            if index + 1 < len(points):
                dx = points[index + 1][0] - point[0]
                dy = points[index + 1][1] - point[1]
            else:
                dx = point[0] - points[index - 1][0]
                dy = point[1] - points[index - 1][1]
            result.append((point[0], point[1], math.atan2(dy, dx)))
        return result

    def geometry(self, points, pose, speed_kmh):
        if len(points) < 12:
            self.last_geometry_reason = 'SHORT_PATH'
            return False, math.inf
        maximum = 0.0
        for a, b, c in zip(points, points[1:], points[2:]):
            ab = math.dist(a[:2], b[:2])
            bc = math.dist(b[:2], c[:2])
            ac = math.dist(a[:2], c[:2])
            denominator = ab * bc * ac
            if denominator > 1e-6:
                curvature = abs(2.0 * ((b[0]-a[0])*(c[1]-b[1])
                                       - (b[1]-a[1])*(c[0]-b[0])) / denominator)
                maximum = max(maximum, curvature)
        speed_mps = max(0.1, speed_kmh / 3.6)
        if maximum > 0.18:
            self.last_geometry_reason = 'CURVATURE'
            return False, maximum
        if speed_mps * speed_mps * maximum > self.lateral_accel:
            self.last_geometry_reason = 'LATERAL_ACCEL'
            return False, maximum
        # Check the same full body sweeps together, including the live pose.
        poses = self._poses(points)
        poses[0] = pose
        try:
            swept = unary_union([
                Polygon(swept_body(self.body, a, b, margin=self.tracking_margin))
                for a, b in zip(poses, poses[1:])])
            if not self.road.covers_geometry(swept):
                self.last_geometry_reason = 'ROAD_CONTAINMENT'
                return False, math.inf
            if self.boundaries.swept_geometry_reason(swept):
                self.last_geometry_reason = 'BOUNDARY_CONTACT'
                return False, math.inf
        except (ValueError, ShapelyError):
            self.last_geometry_reason = 'INVALID_SWEEP'
            return False, math.inf
        self.last_geometry_reason = ''
        return True, maximum

    @staticmethod
    def _predicted_polygons(track, seconds, source_age_s):
        elapsed = seconds + source_age_s
        H = np.array(((1., 0., elapsed, 0.), (0., 1., 0., elapsed)))
        covariance = H @ track.covariance @ H.T
        speed = float(np.linalg.norm(track.velocity))
        if speed > 0.3:
            forward = track.velocity / speed
        else:
            forward = np.array((1.0, 0.0))
        lateral = np.array((-forward[1], forward[0]))
        along = 2.0 * math.sqrt(max(0.0, float(forward @ covariance @ forward)))
        lateral_covariance = (track.covariance[:2, :2]
                              if track.motion == 'MOVING' else covariance)
        across = 2.0 * math.sqrt(max(
            0.0, float(lateral @ lateral_covariance @ lateral)))
        along += 0.25 * elapsed * elapsed
        shift = elapsed * track.velocity
        offsets = tuple(forward*a + lateral*b for a, b in (
            (-along, -across), (along, -across),
            (along, across), (-along, across)))
        return tuple(convex_hull([
            tuple(np.asarray(point) + shift + offset)
            for point in piece for offset in offsets]) for piece in track.footprints)

    def traffic(self, points, pose, speed_kmh, tracks, now_ns, source_ns):
        self.last_conflict = None
        age = (now_ns - source_ns) / 1e9
        if not 0.0 <= age <= 0.6 or len(points) < 2:
            return False, 0.0, 'TRAFFIC_SOURCE_STALE'
        index = PolylineIndex(points)
        start = max(0.0, min(index.lengths[-1], index.project(pose[:2])))
        speed = max(1.0, speed_kmh / 3.6)
        horizon = max(2.3, self.prediction_s)
        horizon = min(horizon, max(0.0, (index.lengths[-1] - start) / speed))
        if horizon < 2.3:
            return False, 0.0, 'SHORT_PREDICTION_PATH'
        minimum = math.inf
        previous_pose = pose
        ticks = int(math.ceil(horizon / 0.2))
        for tick in range(ticks + 1):
            seconds = horizon * tick / ticks
            row = sample(points, start + speed * seconds, index.lengths)
            if row is None:
                return False, 0.0, 'SHORT_PREDICTION_PATH'
            point, tangent = row
            current = (point[0], point[1], math.atan2(tangent[1], tangent[0]))
            ego = swept_body(self.body, previous_pose, current)
            ego_bounds = polygon_bounds(ego)
            for track in tracks:
                if not 0.0 <= (now_ns - track.observed_ns) / 1e9 <= 0.6:
                    continue
                for other in self._predicted_polygons(track, seconds, age):
                    # A lower bound above the exact minimum cannot change
                    # either the candidate score or the collision decision.
                    if bounds_distance(ego_bounds, polygon_bounds(other)) > minimum:
                        continue
                    gap = polygon_distance(ego, other)
                    minimum = min(minimum, gap)
                    if gap <= self.clearance_m:
                        self.last_conflict = (
                            f'id={track.identifier} {track.motion} '
                            f'xy={track.center.round(2)} v={track.velocity.round(2)} '
                            f'var={track.covariance.diagonal().round(3)} '
                            f'gap={gap:.3f} t={seconds:.2f} age={age:.3f}')
                        return False, gap, 'D_PREDICTED_TRAFFIC_CONFLICT'
            previous_pose = current
        return True, minimum, 'D_TRAFFIC_CLEAR'

    def candidates(self, pairs, pose, mode, lengths, speed_kmh, tracks,
                   now_ns, source_ns, steering_rad, *, best_only=False):
        result = []
        rejected = {'pairs': len(pairs), 'geometry': {}, 'traffic': {}}
        for pair in pairs:
            for length in lengths:
                # Clearance can reduce the score by at most one metre.
                # Skip only paths that cannot improve the current winner.
                if (best_only and result
                        and length - 1.0 >= min(row.score for row in result)):
                    continue
                points = self.path(pair, pose, mode, length)
                geometry_ok, curvature = self.geometry(points, pose, speed_kmh)
                if not geometry_ok:
                    reason = self.last_geometry_reason or 'UNKNOWN'
                    rejected['geometry'][reason] = (
                        rejected['geometry'].get(reason, 0) + 1)
                    continue
                traffic_ok, gap, reason = self.traffic(
                    points, pose, speed_kmh, tracks, now_ns, source_ns)
                if not traffic_ok:
                    rejected['traffic'][reason] = (
                        rejected['traffic'].get(reason, 0) + 1)
                    continue
                expected = math.tan(steering_rad) / self.body.wheelbase_m
                initial = 0.0
                if len(points) >= 3:
                    a, b, c = points[:3]
                    denominator = math.dist(a[:2], b[:2]) * math.dist(
                        b[:2], c[:2]) * math.dist(a[:2], c[:2])
                    if denominator > 1e-6:
                        initial = 2.0 * ((b[0]-a[0])*(c[1]-b[1])
                                         - (b[1]-a[1])*(c[0]-b[0])) / denominator
                score = length + 25.0*curvature + 4.0*abs(initial-expected)
                score -= min(gap, 20.0) * 0.05
                result.append(Candidate(
                    points, pair.side, length, speed_kmh, gap,
                    curvature, score, pair))
        self.last_candidate_rejections = rejected
        ordered = tuple(sorted(result, key=lambda item: item.score))
        return ordered[:1] if best_only else ordered
