import math

INNER_HALF_WIDTH = 1.5
OUTER_HALF_WIDTH = 2.5


def classify_zone(data):

    status = data.get('status')
    position_status = data.get('position_status')

    if position_status == 'STALE_DATA':
        return 'UNCERTAIN'

    if status == 'NO_DETECTION':
        return 'NO_OBSERVATION'

    if status == 'NEAR_RANGE':
        return 'NEAR_UNCERTAIN'

    if status == 'FAR_OR_UNCERTAIN':
        return 'FAR_OR_UNCERTAIN'

    if status != 'VALID_RANGE':
        return 'UNCERTAIN'

    if position_status != 'ESTIMATED':
        return 'UNCERTAIN'

    lateral = data.get('lateral_distance_m')

    if not isinstance(lateral, (int, float)):
        return 'UNCERTAIN'

    if not math.isfinite(lateral):
        return 'UNCERTAIN'

    lateral_abs = abs(lateral)

    if lateral_abs <= INNER_HALF_WIDTH:
        return 'IN_PATH'

    if lateral_abs <= OUTER_HALF_WIDTH:
        return 'BOUNDARY'

    return 'OUTSIDE_CANDIDATE'


if __name__ == '__main__':

    samples = [
        ('Center', -0.2032),
        ('Small left', -0.5215),
        ('Left', -2.3627),
        ('Right', 2.2739),
        ('Outside', 3.2325),
    ]

    print('===== PERSON RISK ZONE TEST =====')

    for label, lateral in samples:

        result = classify_zone({
            'status': 'VALID_RANGE',
            'position_status': 'ESTIMATED',
            'lateral_distance_m': lateral
        })

        print(
            f'{label:12s} | '
            f'Lateral={lateral:+6.2f}m | '
            f'Zone={result}'
        )

    for status in [
        'NEAR_RANGE',
        'FAR_OR_UNCERTAIN',
        'NO_DETECTION',
        'INVALID_DATA'
    ]:

        result = classify_zone({
            'status': status
        })

        print(f'{status}: {result}')

    assert classify_zone({
        'status': 'VALID_RANGE',
        'position_status': 'ESTIMATED',
        'lateral_distance_m': 0.2
    }) == 'IN_PATH'

    assert classify_zone({
        'status': 'VALID_RANGE',
        'position_status': 'ESTIMATED',
        'lateral_distance_m': -2.0
    }) == 'BOUNDARY'

    assert classify_zone({
        'status': 'VALID_RANGE',
        'position_status': 'ESTIMATED',
        'lateral_distance_m': 3.2
    }) == 'OUTSIDE_CANDIDATE'

    assert classify_zone({
        'status': 'NO_DETECTION'
    }) == 'NO_OBSERVATION'

    assert classify_zone({
        'status': 'NEAR_RANGE'
    }) == 'NEAR_UNCERTAIN'

    assert classify_zone({
        'status': 'VALID_RANGE',
        'position_status': 'STALE_DATA',
        'lateral_distance_m': 3.2
    }) == 'UNCERTAIN'

    print('\nAll risk zone tests passed.')
