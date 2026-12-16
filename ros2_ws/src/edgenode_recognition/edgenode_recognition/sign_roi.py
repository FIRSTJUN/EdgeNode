"""Optional high-resolution ROI helpers for the sign/cone model."""

ROI = (320, 72, 960, 552)
NATIVE_SIZE = (1280, 960)
MODEL_ROI_SIZE = (640, 480)
MAX_FRAME_AGE_NS = 500_000_000


def full_frame_box(box):
    """Map a 640x480 native crop box back into 1280x960 source pixels."""
    x1, y1, x2, y2 = box
    left, top, right, bottom = ROI
    width, height = right - left, bottom - top
    clipped = (max(0.0, min(width, x1)), max(0.0, min(height, y1)),
               max(0.0, min(width, x2)), max(0.0, min(height, y2)))
    if clipped[0] >= clipped[2] or clipped[1] >= clipped[3]:
        return None
    return [clipped[0] + left, clipped[1] + top,
            clipped[2] + left, clipped[3] + top]


def camera_stamp(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec
