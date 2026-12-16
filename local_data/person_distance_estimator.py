import math

CALIBRATION = [
    (251.54, 5.0048),
    (137.21, 9.96),
    (85.22, 14.99),
    (61.68, 20.03),
    (39.39, 29.98),
    (27.62, 39.81),
    (22.23, 49.77),
]

def estimate_distance(height):
    if not math.isfinite(height) or height <= 0:
        return None

    # 보정 범위를 벗어나는 경우
    if height > CALIBRATION[0][0]:
        return None

    if height < CALIBRATION[-1][0]:
        return None

    for i in range(len(CALIBRATION) - 1):
        h1, d1 = CALIBRATION[i]
        h2, d2 = CALIBRATION[i + 1]

        if h2 <= height <= h1:
            ratio = (
                (1 / height - 1 / h1)
                / (1 / h2 - 1 / h1)
            )

            return d1 + ratio * (d2 - d1)

    return None


if __name__ == '__main__':
    print('===== DISTANCE ESTIMATION TEST =====')

    for h, actual in CALIBRATION:
        old = 1068.26 / h + 1.85
        new = estimate_distance(h)

        print(
            f'Box: {h:7.2f}px | '
            f'Actual: {actual:6.2f}m | '
            f'Old: {old:6.2f}m | '
            f'New: {new:6.2f}m'
        )
