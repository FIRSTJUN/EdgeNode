import math

IMAGE_WIDTH = 1280
HORIZONTAL_FOV = 90.0
CAMERA_OFFSET_X = 1.85

CX = IMAGE_WIDTH / 2

FX = CX / math.tan(
    math.radians(HORIZONTAL_FOV / 2)
)


def estimate_lateral(distance_m, center_x):

    if not isinstance(distance_m, (int, float)):
        return None

    if not isinstance(center_x, (int, float)):
        return None

    if not math.isfinite(distance_m):
        return None

    if not math.isfinite(center_x):
        return None

    if distance_m <= CAMERA_OFFSET_X:
        return None

    if not 0 <= center_x < IMAGE_WIDTH:
        return None

    forward_distance = distance_m - CAMERA_OFFSET_X

    lateral_distance = (
        forward_distance * (center_x - CX) / FX
    )

    return lateral_distance


if __name__ == '__main__':

    print('===== LATERAL ESTIMATOR TEST =====')
    print('Camera FX:', FX)
    print('Image center:', CX)

    samples = [
        (10.0, 320),
        (10.0, 480),
        (10.0, 640),
        (10.0, 800),
        (10.0, 960),
        (20.0, 800),
        (None, 640),
    ]

    for distance, center_x in samples:

        lateral = estimate_lateral(
            distance,
            center_x
        )

        if lateral is None:
            print('UNCERTAIN')
            continue

        if lateral < 0:
            side = 'LEFT'
        elif lateral > 0:
            side = 'RIGHT'
        else:
            side = 'CENTER'

        print(
            f'Distance={distance:5.1f}m | '
            f'Center={center_x:4d}px | '
            f'Lateral={lateral:+6.2f}m | '
            f'{side}'
        )

    assert estimate_lateral(10, 640) == 0
    assert estimate_lateral(10, 320) < 0
    assert estimate_lateral(10, 960) > 0
    assert estimate_lateral(None, 640) is None

    print('\nAll lateral tests passed.')
