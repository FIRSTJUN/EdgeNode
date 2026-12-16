"""Conservative calibrated person distance used by the safety state machine."""

import math

from .person_distance_estimator import estimate_distance as interpolate_distance


NEAR_HEIGHT = 251.54
FAR_HEIGHT = 22.23


def estimate_distance(height):
    result = {
        'status': 'INVALID',
        'old_distance_m': None,
        'interpolated_distance_m': None,
        'decision_candidate_m': None,
    }
    if (isinstance(height, bool) or not isinstance(height, (int, float))
            or not math.isfinite(height) or height <= 0):
        return result
    old_distance = 1068.26 / height + 1.85
    result['old_distance_m'] = old_distance
    if height > NEAR_HEIGHT:
        result['status'] = 'NEAR_RANGE'
        return result
    if height < FAR_HEIGHT:
        result['status'] = 'FAR_OR_UNCERTAIN'
        return result
    new_distance = interpolate_distance(height)
    if new_distance is None:
        result['status'] = 'UNCERTAIN'
        return result
    result.update(
        status='VALID_RANGE',
        interpolated_distance_m=new_distance,
        decision_candidate_m=min(old_distance, new_distance),
    )
    return result
