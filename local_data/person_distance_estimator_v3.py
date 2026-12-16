import math

from person_distance_estimator import (
    estimate_distance as interpolate_distance
)

NEAR_HEIGHT = 251.54
FAR_HEIGHT = 22.23


def estimate_distance(height):

    result = {
        'status': 'INVALID',
        'old_distance_m': None,
        'interpolated_distance_m': None,
        'decision_candidate_m': None,
    }

    if not isinstance(height, (int, float)):
        return result

    if not math.isfinite(height) or height <= 0:
        return result

    old_distance = 1068.26 / height + 1.85

    result['old_distance_m'] = old_distance

    # 근거리 보정 범위 초과
    if height > NEAR_HEIGHT:

        result['status'] = 'NEAR_RANGE'

        return result

    # 원거리 또는 불확실한 검출
    if height < FAR_HEIGHT:

        result['status'] = 'FAR_OR_UNCERTAIN'

        return result

    # 정상 보정 범위
    new_distance = interpolate_distance(height)

    if new_distance is None:
        result['status'] = 'UNCERTAIN'
        return result

    result['status'] = 'VALID_RANGE'

    result['interpolated_distance_m'] = new_distance

    # 두 추정값 중 작은 값을 위험 판단 참고값으로 사용
    result['decision_candidate_m'] = min(
        old_distance,
        new_distance
    )

    return result


if __name__ == '__main__':

    samples = [
        (268.83, '4.46m'),
        (251.54, '5m'),
        (214.70, '7m'),
        (136.85, '10m'),
        (110.10, '12m'),
        (62.23, '20m'),
        (48.94, '25m'),
        (32.09, '35m'),
        (23.53, '45m'),
        (22.23, '50m'),
        (20.65, '55m'),
        (0, 'INVALID'),
    ]

    print('===== DISTANCE ESTIMATOR V3 =====')

    for height, label in samples:

        result = estimate_distance(height)

        print(
            f'{label:8s} | '
            f'Box={height:7.2f}px | '
            f'{result}'
        )

    assert estimate_distance(268.83)['status'] == 'NEAR_RANGE'
    assert estimate_distance(136.85)['status'] == 'VALID_RANGE'
    assert estimate_distance(20.65)['status'] == 'FAR_OR_UNCERTAIN'
    assert estimate_distance(0)['status'] == 'INVALID'

    print('\nAll basic tests passed.')
