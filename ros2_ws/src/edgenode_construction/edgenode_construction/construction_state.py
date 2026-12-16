"""ROS-independent construction-site recognition and state machine."""

from dataclasses import dataclass
import json
import math


def _finite(value):
    return (not isinstance(value, bool)
            and isinstance(value, (int, float))
            and math.isfinite(value))


def _iou(first, second):
    left = max(first[0], second[0])
    top = max(first[1], second[1])
    right = min(first[2], second[2])
    bottom = min(first[3], second[3])
    overlap = max(0.0, right - left) * max(0.0, bottom - top)
    area_a = (first[2] - first[0]) * (first[3] - first[1])
    area_b = (second[2] - second[0]) * (second[3] - second[1])
    union = area_a + area_b - overlap
    return overlap / union if union > 0.0 else 0.0


@dataclass(frozen=True)
class ConstructionConfig:
    expected_frame_id: str = 'Camera-4'
    site_x: float = 202.595
    site_y: float = 1344.610
    sign_x: float = 200.035
    sign_y: float = 1356.328
    recognition_radius_m: float = 100.0
    core_radius_m: float = 30.0
    release_radius_m: float = 60.0
    speed_cap_kmh: float = 30.0
    sign_confidence: float = 0.70
    cone_confidence: float = 0.25
    sign_confirmation_frames: int = 2
    confirmation_window_sec: float = 1.0
    approach_timeout_sec: float = 4.0
    exit_clear_frames: int = 3
    release_clear_frames: int = 5
    max_frame_age_sec: float = 0.5
    sign_roi: tuple = (0.0, 0.0, 1.0, 1.0)

    def __post_init__(self):
        scalars = (
            self.site_x, self.site_y, self.sign_x, self.sign_y,
            self.recognition_radius_m, self.core_radius_m,
            self.release_radius_m, self.speed_cap_kmh,
            self.sign_confidence, self.cone_confidence,
            self.confirmation_window_sec, self.approach_timeout_sec,
            self.max_frame_age_sec,
        )
        if not all(_finite(value) for value in scalars):
            raise ValueError('construction configuration must be finite')
        if not (0.0 < self.core_radius_m < self.release_radius_m
                < self.recognition_radius_m):
            raise ValueError('construction radii must be strictly increasing')
        if not (0.0 < self.speed_cap_kmh <= 30.0
                and 0.0 <= self.sign_confidence <= 1.0
                and 0.0 <= self.cone_confidence <= 1.0):
            raise ValueError('invalid construction speed or confidence')
        if (type(self.sign_confirmation_frames) is not int
                or self.sign_confirmation_frames < 2
                or type(self.exit_clear_frames) is not int
                or type(self.release_clear_frames) is not int
                or not 1 <= self.exit_clear_frames < self.release_clear_frames):
            raise ValueError('invalid construction confirmation counts')
        if (len(self.sign_roi) != 4 or not all(_finite(v) for v in self.sign_roi)
                or not (0.0 <= self.sign_roi[0] < self.sign_roi[2] <= 1.0)
                or not (0.0 <= self.sign_roi[1] < self.sign_roi[3] <= 1.0)):
            raise ValueError('invalid normalized sign ROI')


class ConstructionState:
    """Require camera evidence, then use reviewed site geometry only to release."""

    def __init__(self, config=None):
        self.config = config or ConstructionConfig()
        self.state = 'CLEAR'
        self.reason = 'NO_CAMERA_CONFIRMATION'
        self.active = False
        self.camera_confirmed = False
        self.pose = None
        self.last_stamp_ns = -1
        self.last_sign_stamp_ns = None
        self.last_cone_stamp_ns = None
        self.sign_candidate_box = None
        self.sign_candidate_stamp_ns = None
        self.sign_confirmation_count = 0
        self.clear_frames = 0
        self.closest_site_distance_m = None
        self.latest_sign_count = 0
        self.latest_cone_count = 0
        self.rejected_frames = 0

    @property
    def cap_kmh(self):
        return self.config.speed_cap_kmh if self.active else None

    def observe_pose(self, x, y, now_ns=None):
        if not _finite(x) or not _finite(y):
            return False
        self.pose = (float(x), float(y))
        if self.active:
            distance = self._site_distance()
            if distance is not None:
                self.closest_site_distance_m = (
                    distance if self.closest_site_distance_m is None
                    else min(self.closest_site_distance_m, distance))
        if now_ns is not None:
            self._advance(int(now_ns))
        return True

    def _site_distance(self):
        if self.pose is None:
            return None
        return math.dist(self.pose, (self.config.site_x, self.config.site_y))

    def _sign_distance(self):
        if self.pose is None:
            return None
        return math.dist(self.pose, (self.config.sign_x, self.config.sign_y))

    @staticmethod
    def _normalized_box(row, width, height):
        box = row.get('bbox_xyxy_px')
        if (not isinstance(box, list) or len(box) != 4
                or not all(_finite(value) for value in box)
                or not 0.0 <= box[0] < box[2] <= width
                or not 0.0 <= box[1] < box[3] <= height):
            raise ValueError
        return (box[0] / width, box[1] / height,
                box[2] / width, box[3] / height)

    def observe(self, raw, now_ns):
        try:
            frame = json.loads(raw)
            sec = frame['timestamp_sec']
            nanosec = frame['timestamp_nanosec']
            if (type(sec) is not int or type(nanosec) is not int
                    or sec < 0 or not 0 <= nanosec < 1_000_000_000):
                raise ValueError
            stamp_ns = sec * 1_000_000_000 + nanosec
            max_age_ns = int(self.config.max_frame_age_sec * 1e9)
            if (stamp_ns <= self.last_stamp_ns
                    or not 0 <= now_ns - stamp_ns <= max_age_ns):
                self.reason = 'DETECTION_STALE_OR_REPLAYED'
                self.rejected_frames += 1
                return False
            if (self.config.expected_frame_id
                    and frame.get('frame_id') != self.config.expected_frame_id):
                raise ValueError
            width = frame['image_width']
            height = frame['image_height']
            rows = frame['detections']
            if (type(width) is not int or type(height) is not int
                    or width <= 0 or height <= 0 or not isinstance(rows, list)):
                raise ValueError

            signs_30 = []
            signs_50 = []
            cones = []
            for row in rows:
                name = row.get('class_name')
                if name not in ('sign_30', 'sign_50', 'traffic_cone'):
                    continue
                confidence = row.get('confidence')
                if not _finite(confidence) or not 0.0 <= confidence <= 1.0:
                    raise ValueError
                box = self._normalized_box(row, width, height)
                if name == 'sign_30' and confidence >= self.config.sign_confidence:
                    signs_30.append((float(confidence), box))
                elif name == 'sign_50' and confidence >= 0.65:
                    signs_50.append((float(confidence), box))
                elif name == 'traffic_cone' and confidence >= self.config.cone_confidence:
                    cones.append((float(confidence), box))
        except (TypeError, ValueError, KeyError, json.JSONDecodeError):
            self.reason = 'DETECTION_INVALID'
            self.rejected_frames += 1
            return False

        self.last_stamp_ns = stamp_ns
        self.latest_sign_count = len(signs_30)
        self.latest_cone_count = len(cones)
        conflict = any(
            _iou(sign_box, other_box) >= 0.5
            for _, sign_box in signs_30 for _, other_box in signs_50)
        if conflict:
            signs_30 = []
            self.sign_confirmation_count = 0
            self.sign_candidate_box = None
            self.reason = 'SIGN_CLASS_CONFLICT'

        roi = self.config.sign_roi
        signs_30 = [
            item for item in signs_30
            if (roi[0] <= (item[1][0] + item[1][2]) * 0.5 <= roi[2]
                and roi[1] <= (item[1][1] + item[1][3]) * 0.5 <= roi[3])]
        if signs_30:
            _, best_box = max(signs_30, key=lambda item: item[0])
            window_ns = int(self.config.confirmation_window_sec * 1e9)
            continuous = (
                self.sign_candidate_box is not None
                and self.sign_candidate_stamp_ns is not None
                and stamp_ns - self.sign_candidate_stamp_ns <= window_ns
                and _iou(best_box, self.sign_candidate_box) >= 0.20)
            self.sign_confirmation_count = (
                self.sign_confirmation_count + 1 if continuous else 1)
            self.sign_candidate_box = best_box
            self.sign_candidate_stamp_ns = stamp_ns
            self.last_sign_stamp_ns = stamp_ns
        elif (self.sign_candidate_stamp_ns is not None
                and stamp_ns - self.sign_candidate_stamp_ns
                > int(self.config.confirmation_window_sec * 1e9)):
            self.sign_confirmation_count = 0
            self.sign_candidate_box = None

        if cones:
            self.last_cone_stamp_ns = stamp_ns

        sign_distance = self._sign_distance()
        spatially_reviewed = (
            sign_distance is not None
            and sign_distance <= self.config.recognition_radius_m)
        if (not self.active and spatially_reviewed
                and self.sign_confirmation_count
                >= self.config.sign_confirmation_frames):
            self.active = True
            self.camera_confirmed = True
            self.state = 'APPROACH'
            self.reason = 'SIGN_30_CONFIRMED'
            self.closest_site_distance_m = self._site_distance()

        if self.active and cones:
            self.state = 'INSIDE'
            self.reason = 'TRAFFIC_CONE_OBSERVED'

        relevant = bool(signs_30 or signs_50 or cones or conflict)
        if self.active:
            self.clear_frames = 0 if relevant else self.clear_frames + 1
        else:
            self.clear_frames = 0
            if self.sign_confirmation_count and not spatially_reviewed:
                self.reason = 'SIGN_OUTSIDE_REVIEWED_SITE'
        self._advance(now_ns)
        return True

    def _advance(self, now_ns):
        if not self.active:
            return
        distance = self._site_distance()
        if distance is not None:
            self.closest_site_distance_m = (
                distance if self.closest_site_distance_m is None
                else min(self.closest_site_distance_m, distance))
            if distance <= self.config.core_radius_m and self.camera_confirmed:
                if self.state == 'APPROACH':
                    self.state = 'INSIDE'
                    self.reason = 'CAMERA_CONFIRMED_SITE_CORE'

        if (self.state == 'APPROACH' and self.last_sign_stamp_ns is not None
                and now_ns - self.last_sign_stamp_ns
                > int(self.config.approach_timeout_sec * 1e9)
                and self.clear_frames >= self.config.release_clear_frames
                and (distance is None or distance > self.config.core_radius_m)):
            self._clear('APPROACH_FALSE_POSITIVE_CLEARED')
            return

        passed_site = (
            distance is not None
            and self.closest_site_distance_m is not None
            and self.closest_site_distance_m <= self.config.core_radius_m
            and distance >= self.config.release_radius_m)
        if (self.state == 'INSIDE' and passed_site
                and self.clear_frames >= self.config.exit_clear_frames):
            self.state = 'EXITING'
            self.reason = 'SITE_PASSED_CAMERA_CLEAR'
        if (self.state == 'EXITING' and passed_site
                and self.clear_frames >= self.config.release_clear_frames):
            self._clear('CONSTRUCTION_EXIT_CONFIRMED')

    def _clear(self, reason):
        self.state = 'CLEAR'
        self.reason = reason
        self.active = False
        self.camera_confirmed = False
        self.sign_confirmation_count = 0
        self.sign_candidate_box = None
        self.sign_candidate_stamp_ns = None
        self.clear_frames = 0
        self.closest_site_distance_m = None

    def snapshot(self, now_ns):
        camera_age = None if self.last_stamp_ns < 0 else max(
            0.0, (now_ns - self.last_stamp_ns) / 1e9)
        return {
            'state': self.state,
            'reason': self.reason,
            'active': self.active,
            'cap_kmh': self.cap_kmh,
            'camera_confirmed': self.camera_confirmed,
            'sign_confirmation_count': self.sign_confirmation_count,
            'visible_sign_30_count': self.latest_sign_count,
            'visible_cone_count': self.latest_cone_count,
            'clear_frame_count': self.clear_frames,
            'site_distance_m': self._site_distance(),
            'closest_site_distance_m': self.closest_site_distance_m,
            'camera_age_sec': camera_age,
            'rejected_frame_count': self.rejected_frames,
        }
