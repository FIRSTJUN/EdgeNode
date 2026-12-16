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

    stopping_distance = data.get(
        'test_stopping_distance_m'
    )

    if (
        not isinstance(stopping_distance, (int, float))
        or not math.isfinite(stopping_distance)
        or stopping_distance <= 0
    ):
        result['reason'] = 'INVALID_STOPPING_DISTANCE'
        return result

    stop_threshold = (
        stopping_distance + EXTRA_MARGIN_M
    )

    release_threshold = (
        stop_threshold + RELEASE_MARGIN_M
    )

    result['stop_threshold_m'] = stop_threshold
    result['release_threshold_m'] = release_threshold

    zone = data.get('risk_zone')

    if zone == 'NEAR_UNCERTAIN':
        result['reason'] = 'PERSON_TOO_CLOSE'
        return result

    if zone == 'FAR_OR_UNCERTAIN':
        result['reason'] = 'DISTANCE_UNCERTAIN'
        return result

    if zone == 'NO_OBSERVATION':

        result['decision'] = 'NO_OBSERVATION'
        result['reason'] = 'PERSON_NOT_OBSERVED'

        return result

    if zone not in (
        'IN_PATH',
        'BOUNDARY',
        'OUTSIDE_CANDIDATE'
    ):
        result['reason'] = 'INVALID_RISK_ZONE'
        return result

    distance = data.get('filtered_distance_m')
    raw_distance = data.get('decision_candidate_m')

    for value in (distance, raw_distance):

        if (
            not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value <= 0
        ):
            result['reason'] = 'INVALID_PERSON_DISTANCE'
            return result

    distance = min(distance, raw_distance)

    result['evaluation_distance_m'] = distance

    if zone == 'OUTSIDE_CANDIDATE':

        if distance <= stop_threshold:

            result['decision'] = 'HOLD_REQUIRED'
            result['reason'] = 'CLOSE_SIDE_PERSON'

        else:

            result['decision'] = 'SIDE_MONITOR'
            result['reason'] = 'SIDE_PERSON'

        return result

    if distance <= stop_threshold:

        result['decision'] = 'STOP_CANDIDATE'
        result['reason'] = 'PERSON_WITHIN_STOP_RANGE'

    else:

        result['decision'] = 'MONITOR'
        result['reason'] = 'PERSON_BEYOND_STOP_RANGE'

    return result


if __name__ == '__main__':

    print('===== PERSON STOP DECISION TEST =====')

    samples = [
        ('Center 5m', 'IN_PATH', 5.0),
        ('Center 10m', 'IN_PATH', 10.0),
        ('Center 20m', 'IN_PATH', 20.0),
        ('Boundary 5m', 'BOUNDARY', 5.0),
        ('Boundary 10m', 'BOUNDARY', 10.0),
        ('Outside 9m', 'OUTSIDE_CANDIDATE', 9.13),
        ('Outside 4m', 'OUTSIDE_CANDIDATE', 4.0),
        ('Near', 'NEAR_UNCERTAIN', None),
        ('Far', 'FAR_OR_UNCERTAIN', None),
        ('Missing', 'NO_OBSERVATION', None),
        ('Invalid', 'UNCERTAIN', None),
    ]

    expected = [
        'STOP_CANDIDATE',
        'MONITOR',
        'MONITOR',
        'STOP_CANDIDATE',
        'MONITOR',
        'SIDE_MONITOR',
        'HOLD_REQUIRED',
        'HOLD_REQUIRED',
        'HOLD_REQUIRED',
        'NO_OBSERVATION',
        'HOLD_REQUIRED',
    ]

    for sample, expected_decision in zip(
        samples, expected
    ):

        label, zone, distance = sample

        result = evaluate_stop({
            'analysis_status': 'CALCULATED',
            'test_stopping_distance_m': 3.9354575,
            'risk_zone': zone,
            'filtered_distance_m': distance,
            'decision_candidate_m': distance,
        })

        print(
            f"{label:15s} | "
            f"Zone={zone:20s} | "
            f"Decision={result['decision']}"
        )

        assert result['decision'] == expected_decision

    print('\nStop threshold:', 3.9354575 + EXTRA_MARGIN_M)
    print('Release threshold:',
          3.9354575 + EXTRA_MARGIN_M + RELEASE_MARGIN_M)

    print('\nAll stop decision tests passed.')
