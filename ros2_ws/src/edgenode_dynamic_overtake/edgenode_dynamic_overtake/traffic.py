"""Source-time covariance prediction and timed full-body checks."""

from functools import lru_cache
import math

import numpy as np

from edgenode_planning.avoidance_geometry import (
    convex_hull as original_convex_hull,
    swept_body as original_swept_body,
)
from edgenode_planning.native_obstacle_geometry import distance
from edgenode_planning.lane_geometry import sample

from .fixed_path_work import polyline_index


def convex_hull(points):
    return original_convex_hull(points, native=True)


@lru_cache(maxsize=8192)
def _cached_swept_body(body, first, second):
    return original_swept_body(body, first, second, native=True)


def swept_body(body, first, second):
    return _cached_swept_body(body, tuple(first), tuple(second))


def polygon_distance(first, second):
    return max(0.0, distance(first, second) - 1e-9)


def rectangle(center, yaw, length, width):
    forward = np.array((math.cos(yaw), math.sin(yaw)))
    left = np.array((-forward[1], forward[0]))
    center = np.asarray(center)
    return tuple(
        tuple(center + along * forward + across * left)
        for along, across in (
            (-length / 2.0, -width / 2.0),
            (length / 2.0, -width / 2.0),
            (length / 2.0, width / 2.0),
            (-length / 2.0, width / 2.0)))


def projected_piece(
    track, seconds, source_age, acceleration_std, lateral_std=0.15,
):
    yaw = float(track['heading_rad'])
    forward = np.array((math.cos(yaw), math.sin(yaw)))
    left = np.array((-forward[1], forward[0]))
    elapsed = seconds + source_age
    velocity = np.asarray(track['velocity_xy_mps'], dtype=float)
    center = np.asarray(track['center_xy'], dtype=float) + elapsed * velocity
    covariance = np.asarray(track['covariance'], dtype=float)
    if covariance.shape != (4, 4) or not np.isfinite(covariance).all():
        raise ValueError('D traffic covariance unavailable')
    h = np.array(((1.0, 0.0, elapsed, 0.0),
                  (0.0, 1.0, 0.0, elapsed)))
    g = np.eye(2) * elapsed * elapsed / 2.0
    # Current C does not publish the old road_motion_conditioned contract.
    # D may use the retained lateral model only with an exact-source map
    # projection produced from the current observed center and velocity.
    condition = track.get('d_map_motion_condition')
    conditioned = (
        isinstance(condition, dict)
        and condition.get('evidence') == 'CURRENT_SOURCE_MAP_PROJECTION'
        and condition.get('source_stamp_ns') == track.get('observed_ns')
        and condition.get('source_stamp_ns') == track.get('state_source_ns')
        and condition.get('forward_motion_proven') is True
        and condition.get('direction_aligned') is True
        and condition.get('lateral_motion_bounded') is True
        and condition.get('history_velocity_uncertainty_bounded') is True)
    history_sigma = (
        condition.get('history_velocity_sigma_mps')
        if conditioned else None)
    conditioned = bool(
        conditioned
        and isinstance(history_sigma, (int, float))
        and not isinstance(history_sigma, bool)
        and math.isfinite(history_sigma)
        and 0.0 <= history_sigma <= 0.3)
    lateral = lateral_std if conditioned else acceleration_std
    process = (
        acceleration_std ** 2 * np.outer(forward, forward)
        + lateral ** 2 * np.outer(left, left))
    position_covariance = h @ covariance @ h.T + g @ process @ g.T
    along = 2.0 * math.sqrt(max(
        0.0, float(forward @ position_covariance @ forward))) + 0.1
    if conditioned:
        # C's fitted source-time motion sigma is calculated from the retained
        # observation history.  Once the same source is also proven aligned
        # to the live map reference, it bounds lateral velocity more directly
        # than C's intentionally isotropic CV future covariance.  Keep the
        # current position covariance, add its unknown correlation with the
        # fitted velocity conservatively, and retain lateral process noise.
        position_sigma = math.sqrt(max(
            0.0, float(left @ covariance[:2, :2] @ left)))
        state_sigma = position_sigma + elapsed * float(history_sigma)
        process_sigma = lateral_std * elapsed * elapsed / 2.0
        lateral_sigma = math.hypot(state_sigma, process_sigma)
        across = 2.0 * lateral_sigma + 0.1
    else:
        across = 2.0 * math.sqrt(max(
            0.0, float(left @ position_covariance @ left))) + 0.1
    padding = [
        along_value * forward + across_value * left
        for along_value, across_value in (
            (-along, -across), (along, -across),
            (along, across), (-along, across))]
    shape = rectangle(
        center, yaw, float(track['vehicle_length_model_m']),
        float(track['vehicle_width_model_m']))
    return convex_hull([
        tuple(np.asarray(point) + offset)
        for point in shape for offset in padding])


def assess(
    points, pose, speed_kmh, tracks, body, *, now_ns, source_ns,
    acceleration_std=1.5, horizon_s=2.0, margin_m=0.25,
    minimum_speed_kmh=None,
):
    age = (now_ns - source_ns) / 1e9
    if not -0.05 <= age <= 0.6:
        return {'ready': False, 'reason': 'D_TRAFFIC_SOURCE_STALE'}
    index = polyline_index(points)
    station = max(0.0, index.project(pose[:2]))
    speed = speed_kmh / 3.6
    lower = speed if minimum_speed_kmh is None else minimum_speed_kmh / 3.6
    if not 0.0 <= lower <= speed:
        return {'ready': False, 'reason': 'D_INVALID_EGO_SPEED_ENVELOPE'}
    horizon_s = max(horizon_s, 0.3 + speed / (2.0 * 4.0) + 0.6)
    if index.lengths[-1] - station < speed * horizon_s + 1.0:
        return {'ready': False, 'reason': 'D_SHORT_TIMED_PATH'}
    previous = {}
    minimum = math.inf
    last_t = 0.0
    for raw_t in np.arange(0.0, horizon_s + 0.05, 0.1):
        t = float(raw_t)
        low = station + lower * last_t
        high = station + speed * t
        stations = [low]
        stations.extend(value for value in index.lengths if low < value < high)
        stations.append(high)
        first, tangent = sample(points, low, index.lengths)
        prior = (
            pose if last_t == 0.0 else
            (*first[:2], math.atan2(tangent[1], tangent[0])))
        pieces = []
        for path_station in stations:
            point, tangent = sample(points, path_station, index.lengths)
            current = (*point[:2], math.atan2(tangent[1], tangent[0]))
            pieces.extend(swept_body(body, prior, current))
            prior = current
        ego = convex_hull(pieces)
        for track in tracks:
            observed_ns = track.get('observed_ns')
            track_source_ns = track.get('state_source_ns', observed_ns)
            if (
                type(observed_ns) is not int
                or type(track_source_ns) is not int
                or not -0.05 <= (now_ns - observed_ns) / 1e9 <= 0.6
                or not -0.05 <= (now_ns - track_source_ns) / 1e9 <= 0.6
            ):
                return {'ready': False, 'reason': 'D_TRAFFIC_TRACK_STALE'}
            try:
                shape = projected_piece(
                    track, t, max(0.0, (now_ns - track_source_ns) / 1e9),
                    acceleration_std)
            except (KeyError, TypeError, ValueError, OverflowError):
                return {'ready': False, 'reason': 'D_TRAFFIC_TRACK_INVALID'}
            key = (track.get('_view', 'main'), track.get('id'))
            before = previous.get(key, shape)
            gap = polygon_distance(ego, convex_hull(list(before) + list(shape)))
            minimum = min(minimum, gap)
            if gap <= margin_m:
                return {
                    'ready': False,
                    'reason': 'D_PREDICTED_TRAFFIC_CONFLICT',
                    'track': key,
                    'time_s': t,
                    'gap_m': gap,
                    'horizon_s': horizon_s,
                }
            previous[key] = shape
        last_t = t
    return {
        'ready': True,
        'reason': 'D_TIMED_WINDOW_CLEAR',
        'minimum_gap_m': None if not math.isfinite(minimum) else minimum,
        'horizon_s': horizon_s,
        'source_age_s': age,
        'ego_speed_envelope_kmh': [lower * 3.6, speed * 3.6],
    }
