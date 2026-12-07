"""Return reservation and fresh covariance-enclosed front clearance."""

import math

import numpy as np

from .traffic import projected_piece


def nominal_return_reserve(lead, forward, upper_speed_mps):
    axis = np.asarray(forward, dtype=float)
    covariance = np.asarray(lead['covariance'], dtype=float)
    if covariance.shape != (4, 4) or not np.isfinite(covariance).all():
        raise ValueError('D_RETURN_COVARIANCE_UNAVAILABLE')
    variance = float(axis @ covariance[:2, :2] @ axis)
    if variance < 0.0:
        raise ValueError('D_RETURN_COVARIANCE_INVALID')
    return (
        max(0.0, upper_speed_mps) * 0.6
        + 2.0 * math.sqrt(variance) + 0.5)


def return_clearance(index, ego_station, body, track, now_ns):
    source = track.get('state_source_ns', track.get('observed_ns'))
    observed = track.get('observed_ns')
    if (
        type(source) is not int
        or type(observed) is not int
        or not -0.05 <= (now_ns - source) / 1e9 <= 0.6
        or not -0.05 <= (now_ns - observed) / 1e9 <= 0.6
        or track.get('missed')
    ):
        return {'ready': False, 'reason': 'D_RETURN_TRACK_SOURCE_UNAVAILABLE'}
    age = max(0.0, (now_ns - source) / 1e9)
    try:
        shape = projected_piece(track, 0.0, age, 1.5)
    except (KeyError, TypeError, ValueError, OverflowError):
        return {'ready': False, 'reason': 'D_RETURN_TRACK_SOURCE_UNAVAILABLE'}
    front = max(index.project(point) for point in shape)
    gap = ego_station - body.rear_overhang_m - front
    return {
        'ready': math.isfinite(gap),
        'reason': 'D_RETURN_CURRENT_COVARIANCE_ENCLOSED_FRONT',
        'conservative_gap_m': gap,
        'npc_front_station_upper_m': front,
        'source_ns': source,
        'observation_ns': observed,
        'evaluation_ns': now_ns,
        'source_age_s': age,
        'covariance_and_original_motion_uncertainty_included': True,
    }
