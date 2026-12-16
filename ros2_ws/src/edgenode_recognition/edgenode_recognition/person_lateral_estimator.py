"""Camera-4 lateral estimate using the reviewed 1280px/90deg calibration."""

import math


IMAGE_WIDTH = 1280
HORIZONTAL_FOV = 90.0
CAMERA_OFFSET_X = 1.85


def estimate_lateral(distance_m, center_x, image_width=IMAGE_WIDTH,
                     horizontal_fov_deg=HORIZONTAL_FOV,
                     camera_offset_x=CAMERA_OFFSET_X):
    values = (distance_m, center_x, image_width,
              horizontal_fov_deg, camera_offset_x)
    if (any(isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) for value in values)
            or distance_m <= camera_offset_x or image_width <= 0
            or not 0 < horizontal_fov_deg < 180
            or not 0 <= center_x < image_width):
        return None
    center = image_width / 2.0
    focal = center / math.tan(math.radians(horizontal_fov_deg / 2.0))
    return (distance_m - camera_offset_x) * (center_x - center) / focal
