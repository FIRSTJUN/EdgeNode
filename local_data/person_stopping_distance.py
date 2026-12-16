import math

REACTION_TIME_S = 1.0
DECELERATION_MPS2 = 3.4
SAFETY_MARGIN_M = 3.0


def calculate_stopping_distance(speed_kmh):

    if not isinstance(speed_kmh, (int, float)):
        return None

    if not math.isfinite(speed_kmh):
        return None

    if speed_kmh < 0:
        return None

    speed_mps = speed_kmh / 3.6

    reaction_distance = (
        speed_mps * REACTION_TIME_S
    )

    braking_distance = (
        speed_mps ** 2
        / (2 * DECELERATION_MPS2)
    )

    stopping_distance = (
        reaction_distance
        + braking_distance
        + SAFETY_MARGIN_M
    )

    return {
        'speed_kmh': speed_kmh,
        'speed_mps': speed_mps,
        'reaction_distance_m': reaction_distance,
        'braking_distance_m': braking_distance,
        'safety_margin_m': SAFETY_MARGIN_M,
        'stopping_distance_m': stopping_distance,
    }


if __name__ == '__main__':

    print('===== STOPPING DISTANCE TEST =====')

    speeds = [0, 3, 5, 10, 20, 30, 40, 50]

    for speed in speeds:

        result = calculate_stopping_distance(speed)

        print(
            f"Speed={speed:3d}km/h | "
            f"Reaction={result['reaction_distance_m']:6.2f}m | "
            f"Braking={result['braking_distance_m']:6.2f}m | "
            f"Margin={result['safety_margin_m']:4.1f}m | "
            f"Stop={result['stopping_distance_m']:6.2f}m"
        )

    assert calculate_stopping_distance(0)[
        'stopping_distance_m'
    ] == 3.0

    assert calculate_stopping_distance(3)[
        'stopping_distance_m'
    ] < calculate_stopping_distance(10)[
        'stopping_distance_m'
    ]

    assert calculate_stopping_distance(-1) is None
    assert calculate_stopping_distance(None) is None
    assert calculate_stopping_distance(float('nan')) is None

    print('\nAll stopping distance tests passed.')
