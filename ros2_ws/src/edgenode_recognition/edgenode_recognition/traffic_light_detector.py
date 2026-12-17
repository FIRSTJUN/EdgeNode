"""Native YOLO and lamp inspection from planning 347b846, fed decoded frames."""
import math
from pathlib import Path
import time

import cv2
import numpy as np
import yaml

from .signal_lamps import HORIZONTAL_RYLG, inspect_lamps, native_round_green


def intersection_view(frame):
    """Independent view-quality and lamp veto, never a green indication."""
    if frame.shape != (480, 640, 3):
        return {}
    horizon = frame[65:206, 144:496]
    gray = cv2.cvtColor(horizon, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(horizon, cv2.COLOR_BGR2HSV)
    hue, sat, val = cv2.split(hsv)
    lit = ((hue < 38) | (hue > 170) | ((hue > 43) & (hue < 96)))
    mask = (lit & (sat > 120) & (val > 160)).astype(np.uint8)
    stats = cv2.connectedComponentsWithStats(mask)[2][1:]
    lamp_components = [
        [int(x+144), int(y+65),
         int(x+w+144), int(y+h+65)]
        for x, y, w, h, area in stats
        if 2 <= w <= 40 and 2 <= h <= 40 and area >= 4
    ]
    lamp = bool(lamp_components)
    road = cv2.cvtColor(frame[198:355, 275:365], cv2.COLOR_BGR2GRAY)
    # A bright transverse stripe with darker pavement on both sides.
    rows = road.astype(np.float32)
    stripe = any(np.max(np.mean((rows[d:-d] - np.maximum(rows[:-2*d], rows[2*d:])) > 15,
                                axis=1)) > .55 for d in (3, 6, 10, 16))
    return dict(visible=bool(35 < gray.mean() < 235 and gray.std() > 12
                             and cv2.Laplacian(gray, cv2.CV_32F).var() > 12
                             and 40 < road.mean() < 220 and road.std() > 6),
                stripe=stripe, lamp_veto=lamp,
                lamp_components=lamp_components)


def parse_predictions(response, threshold):
    """Reject invalid detections; x/y are bbox centers in input image pixels."""
    if not isinstance(response, dict) or not isinstance(response.get('predictions'), list):
        raise ValueError('Invalid detection response')
    detections = []
    for item in response['predictions']:
        try:
            label = str(item['class']).strip().lower()
            values = [float(item[k]) for k in ('confidence', 'x', 'y', 'width', 'height')]
            confidence, x, y, width, height = values
            if (label not in ('red', 'yellow', 'green', 'left_red', 'left_green') or
                    not all(math.isfinite(v) for v in values) or
                    not threshold <= confidence <= 1.0 or width <= 0 or height <= 0):
                continue
            detections.append(dict(label=label, confidence=confidence,
                                   x=x, y=y, w=width, h=height))
        except (KeyError, TypeError, ValueError):
            continue
    return sorted(detections, key=lambda d: d['confidence'], reverse=True)


def inspect_frame(frame, detections, layout, *, native=False):
    """Inspect original pixels, then publish boxes in the calibrated 640x480 space."""
    for detection in detections:
        if layout:
            start = time.perf_counter()
            detection['lamp_evidence'] = inspect_lamps(frame, detection, layout)
            if native and detection['lamp_evidence']['reason'] == 'INSUFFICIENT_RESOLUTION_OR_ASPECT':
                extra = native_round_green(frame, detection)
                if extra:
                    detection['lamp_evidence']['native_round_green'] = extra
            detection['lamp_evidence']['processing_ms'] = (time.perf_counter()-start)*1000
        if native:
            for field in ('x', 'y', 'w', 'h'):
                detection[field] *= .5
    return cv2.resize(frame, (640, 480), interpolation=cv2.INTER_AREA) if native else frame


class NativeSignalDetector:
    """One detector in the existing GPU process, no second image subscription."""

    def __init__(self, config_file, camera_topic, frame_id):
        cfg = yaml.safe_load(Path(config_file).read_text())[
            '/s4b_traffic_light_detector']['ros__parameters']
        if (cfg['backend'] != 'yolo' or cfg['camera_topic'] != camera_topic
                or frame_id != 'Camera-4'):
            raise ValueError('Native signal camera binding mismatch')
        self.threshold = cfg['confidence_threshold']
        self.period = 1. / cfg['inference_fps']
        self.detections_topic = cfg['detections_topic']
        self.state_topic = cfg['state_topic']
        import torch
        from ultralytics import YOLO
        if not torch.cuda.is_available():
            raise RuntimeError('YOLO requires CUDA device cuda:0')
        self.yolo_model = YOLO(cfg['yolo_model_path'])
        self.yolo_model.to('cuda:0')
        if str(self.yolo_model.device) != 'cuda:0':
            raise RuntimeError('YOLO model did not activate cuda:0')
        if {label.lower() for label in self.yolo_model.names.values()} != {
                'red', 'green', 'yellow', 'left_green', 'left_red'}:
            raise ValueError('Unexpected signal class set')

    def evaluate(self, frame, header, received):
        if header.frame_id != 'Camera-4' or frame.shape != (960, 1280, 3):
            raise ValueError('Unexpected native camera geometry')
        threshold = self.threshold
        result = self.yolo_model.predict(
            source=frame, device='cuda:0', imgsz=1280, conf=threshold,
            half=False, verbose=False, save=False)[0]
        payload = {'predictions': [
            {'class': self.yolo_model.names[int(class_id)],
             'confidence': float(confidence),
             'x': (box[0] + box[2]) / 2, 'y': (box[1] + box[3]) / 2,
             'width': box[2] - box[0], 'height': box[3] - box[1]}
            for box, class_id, confidence in zip(
                result.boxes.xyxy.cpu().tolist(), result.boxes.cls.cpu().tolist(),
                result.boxes.conf.cpu().tolist())]}
        detections = parse_predictions(payload, threshold)
        calibrated = inspect_frame(frame, detections, HORIZONTAL_RYLG, native=True)
        return {
            'state': detections[0]['label'].upper() if detections else 'UNKNOWN',
            'stamp': {'sec': header.stamp.sec, 'nanosec': header.stamp.nanosec},
            'frame_id': header.frame_id,
            'image_width': calibrated.shape[1], 'image_height': calibrated.shape[0],
            'intersection_view': intersection_view(calibrated),
            'prediction_age_sec': time.perf_counter() - received,
            'valid': bool(detections), 'position_frame': 'image_pixels',
            'world_position': None, 'predictions': detections,
        }, calibrated
