"""Original stopping threshold with a separate release hysteresis."""

import math


EXTRA_MARGIN_M = 2.5
RELEASE_MARGIN_M = 1.0


def evaluate_stop(data):
    result = {
        'decision': 'HOLD_REQUIRED',
        'reason': 'UNCERTAIN',
        'stop_threshold_m': None,
        'release_threshold_m': None,
    }
    if data.get('analysis_status') != 'CALCULATED':
        result['reason'] = 'INVALID_ANALYSIS'
        return result
    stopping_distance = data.get('test_stopping_distance_m')
    if (isinstance(stopping_distance, bool)
            or not isinstance(stopping_distance, (int, float))
            or not math.isfinite(stopping_distance)
            or stopping_distance <= 0):
        result['reason'] = 'INVALID_STOPPING_DISTANCE'
        return result
    stop_threshold = stopping_distance + EXTRA_MARGIN_M
    release_threshold = stop_threshold + RELEASE_MARGIN_M
    result.update(stop_threshold_m=stop_threshold,
                  release_threshold_m=release_threshold)
    zone = data.get('risk_zone')
    if zone == 'NEAR_UNCERTAIN':
        result['reason'] = 'PERSON_TOO_CLOSE'
        return result
    if zone == 'FAR_OR_UNCERTAIN':
        result['reason'] = 'DISTANCE_UNCERTAIN'
        return result
    if zone == 'NO_OBSERVATION':
        result.update(decision='NO_OBSERVATION', reason='PERSON_NOT_OBSERVED')
        return result
    if zone not in ('IN_PATH', 'BOUNDARY', 'OUTSIDE_CANDIDATE'):
        result['reason'] = 'INVALID_RISK_ZONE'
        return result
    values = (data.get('filtered_distance_m'),
              data.get('decision_candidate_m'))
    if any(isinstance(value, bool) or not isinstance(value, (int, float))
           or not math.isfinite(value) or value <= 0 for value in values):
        result['reason'] = 'INVALID_PERSON_DISTANCE'
        return result
    distance = min(values)
    result['evaluation_distance_m'] = distance
    if zone == 'OUTSIDE_CANDIDATE':
        result.update(
            decision=('HOLD_REQUIRED' if distance <= stop_threshold
                      else 'SIDE_MONITOR'),
            reason=('CLOSE_SIDE_PERSON' if distance <= stop_threshold
                    else 'SIDE_PERSON'))
    elif distance <= stop_threshold:
        result.update(decision='STOP_CANDIDATE',
                      reason='PERSON_WITHIN_STOP_RANGE')
    else:
        result.update(decision='MONITOR', reason='PERSON_BEYOND_STOP_RANGE')
    return result
