"""Unmodified camera mask method extracted from ProgrammingProject; no ROS/LiDAR."""
import cv2
import numpy as np

def make_lane_mask(self, image: np.ndarray) -> np.ndarray:
    self._lane_source_image = image
    h, w = image.shape[:2]

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    enhanced = cv2.createCLAHE(
        clipLimit=max(0.01, float(self.get_parameter('clahe_clip_limit').value)),
        tileGridSize=(8, 8)).apply(gray)
    # Odd, positive kernels are required by OpenCV.
    blur = max(1, int(self.get_parameter('blur_kernel').value)) | 1
    enhanced = cv2.GaussianBlur(enhanced, (blur, blur), 0)
    threshold = float(self.get_parameter('gray_threshold').value)
    bright = enhanced >= threshold
    gradient = np.abs(cv2.Sobel(enhanced, cv2.CV_32F, 1, 0, ksize=3))
    # Edges must be adjacent to a bright candidate: road texture alone is not a lane.
    near_bright = cv2.dilate(bright.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
    edges = (gradient >= float(self.get_parameter('sobel_threshold').value)) & near_bright
    combined = ((bright | edges).astype(np.uint8) * 255)
    size = max(1, int(self.get_parameter('morph_kernel').value)) | 1
    combined = cv2.morphologyEx(combined, cv2.MORPH_CLOSE, np.ones((size, size), np.uint8))

    top_y = int(h * float(self.get_parameter('roi_top_y_ratio').value))
    bot_y = int(h * float(self.get_parameter('roi_bottom_y_ratio').value))
    tl = int(w * float(self.get_parameter('roi_top_left_x_ratio').value))
    tr = int(w * float(self.get_parameter('roi_top_right_x_ratio').value))
    bl = int(w * float(self.get_parameter('roi_bottom_left_x_ratio').value))
    br = int(w * float(self.get_parameter('roi_bottom_right_x_ratio').value))

    roi = np.zeros_like(combined)
    polygon = np.array([[(bl, bot_y), (tl, top_y), (tr, top_y), (br, bot_y)]],
                       dtype=np.int32)
    self.roi_polygon = polygon
    cv2.fillPoly(roi, polygon, 255)
    return cv2.bitwise_and(combined, roi)
