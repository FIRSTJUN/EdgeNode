"""Fixed Camera-1 ROI and conversion to the existing full-frame contract."""

ROI = (320, 72, 960, 552)
NATIVE_SIZE = (1280, 960)
LEGACY_SIZE = (640, 480)
MAX_FRAME_AGE_NS = 500_000_000


def camera_box(box):
    """Convert a 640x480 crop box into the original field of view at 640x480."""
    x1, y1, x2, y2 = box
    left, top, right, bottom = ROI
    width, height = right - left, bottom - top
    clipped = (max(0, min(width, x1)), max(0, min(height, y1)),
               max(0, min(width, x2)), max(0, min(height, y2)))
    if clipped[0] >= clipped[2] or clipped[1] >= clipped[3]:
        return None
    return [(v + offset) / 2 for v, offset in zip(clipped, (left, top, left, top))]


def camera_stamp(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec
