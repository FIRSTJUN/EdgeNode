"""Lane-internal clearance candidates with the preserved D thresholds."""

import math

from shapely.geometry import Polygon

from edgenode_planning.avoidance_geometry import swept_body
from edgenode_planning.lane_geometry import LanePair, arc, sample

from .traffic import projected_piece


def clearance_pair(pair, offset_m, *, maximum_offset_m=0.6):
    if (
        not 0.0 <= maximum_offset_m <= 1.0
        or not 0.0 <= offset_m <= maximum_offset_m
    ):
        raise ValueError('D lane clearance candidate outside configured bound')
    if offset_m == 0.0:
        return pair
    cache = getattr(pair, '_d_clearance_pair_cache', None)
    if cache is None:
        cache = {}
        pair._d_clearance_pair_cache = cache
    key = (float(offset_m), float(maximum_offset_m))
    if key in cache:
        return cache[key]
    lengths = arc(pair.adjacent)
    points = []
    sign = 1.0 if pair.side == 'left' else -1.0
    for point, station in zip(pair.adjacent, lengths):
        _, tangent = sample(pair.adjacent, station, lengths)
        points.append((
            point[0] - sign * offset_m * tangent[1],
            point[1] + sign * offset_m * tangent[0],
            *point[2:]))
    shifted = LanePair(
        pair.original, points, pair.ids, pair.side, pair.section_ends)
    shifted.clearance_offset_m = offset_m
    shifted.native_adjacent = pair.adjacent
    if hasattr(pair, 'rear_native_adjacent'):
        shifted.rear_native_adjacent = pair.rear_native_adjacent
    cache[key] = shifted
    return shifted


def parallel_clearance(pair, track, body, source_age_s=0.6):
    if (
        isinstance(source_age_s, bool)
        or not isinstance(source_age_s, (int, float))
        or not math.isfinite(source_age_s)
        or not 0.0 <= source_age_s <= 0.6
    ):
        raise ValueError('D parallel clearance source age outside freshness bound')
    age = float(source_age_s)
    seconds = 2.0
    future = tuple(
        center + (seconds + age) * velocity
        for center, velocity in zip(
            track['center_xy'], track['velocity_xy_mps']))
    station = pair.adjacent_index.project(future)
    station = max(0.0, min(pair.adjacent_index.lengths[-1], station))
    point, tangent = sample(pair.adjacent, station)
    pose = (*point[:2], math.atan2(tangent[1], tangent[0]))
    ego = Polygon(swept_body(body, pose, pose))
    other = Polygon(projected_piece(track, seconds, age, 1.5))
    gap = ego.distance(other)
    required = 0.7
    selection_required = 0.85
    return {
        'proven': gap >= required,
        'selection_ready': gap >= selection_required,
        'minimum_gap_m': gap,
        'required_gap_m': required,
        'selection_required_gap_m': selection_required,
        'live_collision_and_tracking_margin_m': 0.4,
        'view_change_reserve_m': 0.3,
        'repeated_view_evolution_reserve_m': 0.15,
        'source_age_s': age,
        'source_age_bound_s': 0.6,
        'prediction_s': seconds,
        'offset_m': getattr(pair, 'clearance_offset_m', 0.0),
    }
