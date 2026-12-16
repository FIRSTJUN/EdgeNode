"""Camera-4 person-height calibration imported from perception@d016199."""

import math


CALIBRATION = (
    (251.54, 5.0048),
    (137.21, 9.96),
    (85.22, 14.99),
    (61.68, 20.03),
    (39.39, 29.98),
    (27.62, 39.81),
    (22.23, 49.77),
)


def estimate_distance(height):
    if (isinstance(height, bool) or not isinstance(height, (int, float))
            or not math.isfinite(height) or height <= 0
            or height > CALIBRATION[0][0]
            or height < CALIBRATION[-1][0]):
        return None
    for (height_near, distance_near), (height_far, distance_far) in zip(
            CALIBRATION, CALIBRATION[1:]):
        if height_far <= height <= height_near:
            ratio = ((1 / height - 1 / height_near)
                     / (1 / height_far - 1 / height_near))
            return distance_near + ratio * (distance_far - distance_near)
    return None
