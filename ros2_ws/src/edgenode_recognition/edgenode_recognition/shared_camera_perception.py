#!/usr/bin/env python3
"""One latest-frame Camera-4 worker for optional independent YOLO models."""

import hashlib
import json
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import torch
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool, Float32, Int64, String
from ultralytics import YOLO

from .school_zone_road_node import SchoolZoneRoadDetector, annotated_road
from .school_zone_yolo_node import SchoolZoneYoloDetector
from .signal_lamps import HORIZONTAL_RYLG
from .traffic_light_detector import inspect_frame, intersection_view
from .person_postprocess import box_iou, needs_ground_check, suppress_duplicates
from .sign_roi import MAX_FRAME_AGE_NS, NATIVE_SIZE, ROI, camera_stamp, full_frame_box
from .single_instance import SingleInstanceLock


EXPECTED_CONSTRUCTION_CLASSES = ('sign_30', 'sign_50', 'traffic_cone')


def model_classes(model):
    names = model.names
    return (tuple(names[index] for index in sorted(names))
            if isinstance(names, dict) else tuple(names))


class SharedCameraPerception(Node):
    def __init__(self):
        super().__init__('shared_camera_perception')
        for name, value in (
                ('enable_construction_model', True),
                ('enable_school_zone_model', False),
                ('enable_person_model', False),
                ('model_path', '/workspace/models/sign_cone_v3/best.pt'),
                ('school_zone_model_path',
                 '/workspace/runs/school_zone/school_zone_v1/weights/best.pt'),
                ('person_model_path', '/workspace/yolo26n.pt'),
                ('traffic_light_model_path',
                 '/workspace/models/traffic_light_left_turn/train_v1/weights/best.pt'),
                ('camera_topic', '/camera/image/compressed'),
                ('expected_frame_id', 'Camera-4'),
                ('device', '0'), ('confidence', .25),
                ('image_size', 640), ('max_fps', 5.0),
                ('school_zone_max_fps', 5.0),
                ('person_max_fps', 8.0),
                ('traffic_light_max_fps', 5.0),
                ('traffic_light_confidence', 0.5),
                ('person_confidence', 0.35),
                ('person_post_nms_iou', 0.5),
                ('high_resolution_roi', False),
                ('visualization_enabled', False),
                ('school_zone_visualization_enabled', False),
                ('person_visualization_enabled', False),
                ('traffic_light_visualization_enabled', False),
                ('enable_traffic_light_model', False),
                ('morai_pavement_exit', True),
                ('half_precision', True),
                ('instance_lock_file', '/tmp/edgenode_sign_cone_yolo.lock')):
            self.declare_parameter(name, value)

        self.construction_enabled = bool(
            self.get_parameter('enable_construction_model').value)
        self.school_enabled = bool(
            self.get_parameter('enable_school_zone_model').value)
        self.person_enabled = bool(
            self.get_parameter('enable_person_model').value)
        self.traffic_light_enabled = bool(
            self.get_parameter('enable_traffic_light_model').value)
        if not any((self.construction_enabled, self.school_enabled,
                    self.person_enabled, self.traffic_light_enabled)):
            raise ValueError('at least one camera behavior must be enabled')
        self.instance_lock = SingleInstanceLock(str(
            self.get_parameter('instance_lock_file').value))
        self.camera_topic = str(self.get_parameter('camera_topic').value)
        self.expected_frame_id = str(self.get_parameter('expected_frame_id').value)
        self.device = str(self.get_parameter('device').value)
        self.confidence = float(self.get_parameter('confidence').value)
        self.image_size = int(self.get_parameter('image_size').value)
        self.max_fps = float(self.get_parameter('max_fps').value)
        self.school_max_fps = float(
            self.get_parameter('school_zone_max_fps').value)
        self.person_max_fps = float(
            self.get_parameter('person_max_fps').value)
        self.traffic_light_max_fps = float(
            self.get_parameter('traffic_light_max_fps').value)
        self.traffic_light_confidence = float(
            self.get_parameter('traffic_light_confidence').value)
        self.person_confidence = float(
            self.get_parameter('person_confidence').value)
        self.person_post_nms_iou = float(
            self.get_parameter('person_post_nms_iou').value)
        self.high_resolution = bool(
            self.get_parameter('high_resolution_roi').value)
        self.visualization = bool(
            self.get_parameter('visualization_enabled').value)
        self.school_visualization = bool(
            self.get_parameter('school_zone_visualization_enabled').value)
        self.person_visualization = bool(
            self.get_parameter('person_visualization_enabled').value)
        self.traffic_light_visualization = bool(
            self.get_parameter('traffic_light_visualization_enabled').value)
        if (not 0. < self.max_fps <= 5.
                or not 0. < self.school_max_fps <= 5.
                or not 0. < self.person_max_fps <= 8.
                or not 0. < self.traffic_light_max_fps <= 5.):
            raise ValueError(
                'construction/school FPS must be in (0, 5] and person in (0, 8]')
        if not 0. < self.person_confidence <= 1.:
            raise ValueError('person confidence must be in (0, 1]')
        if not 0. < self.traffic_light_confidence <= 1.:
            raise ValueError('traffic-light confidence must be in (0, 1]')
        if self.high_resolution and self.image_size != 640:
            raise ValueError('native Camera ROI requires image_size=640')
        requested_half = bool(self.get_parameter('half_precision').value)
        self.half = bool(requested_half and self.device.lower() != 'cpu'
                         and torch.cuda.is_available())
        cv2.setNumThreads(1)

        self.construction_model = None
        self.school_model = None
        self.person_model = None
        self.traffic_light_model = None
        self.traffic_light_model_sha256 = None
        self.person_model_sha256 = None
        self.school_yolo = None
        self.school_road = None
        if self.construction_enabled:
            model_path = Path(str(self.get_parameter('model_path').value))
            if not model_path.is_file():
                raise FileNotFoundError(f'construction YOLO model not found: {model_path}')
            self.construction_model = YOLO(str(model_path))
            classes = model_classes(self.construction_model)
            if classes != EXPECTED_CONSTRUCTION_CLASSES:
                raise ValueError(
                    f'incorrect construction classes {classes}; '
                    f'expected {EXPECTED_CONSTRUCTION_CLASSES}')
        if self.school_enabled:
            school_path = Path(str(
                self.get_parameter('school_zone_model_path').value))
            if not school_path.is_file():
                raise FileNotFoundError(f'school-zone YOLO model not found: {school_path}')
            self.school_model = YOLO(str(school_path))
            pavement_exit = bool(
                self.get_parameter('morai_pavement_exit').value)
            self.school_yolo = SchoolZoneYoloDetector(
                self.school_model, self.device, self.half, pavement_exit)
            self.school_road = SchoolZoneRoadDetector(pavement_exit)
        if self.person_enabled:
            person_path = Path(str(
                self.get_parameter('person_model_path').value))
            if not person_path.is_file():
                raise FileNotFoundError(
                    f'person YOLO model not found: {person_path}')
            self.person_model_sha256 = hashlib.sha256(
                person_path.read_bytes()).hexdigest()
            self.person_model = YOLO(str(person_path))
            names = self.person_model.names
            person_name = names.get(0) if isinstance(names, dict) else names[0]
            if person_name != 'person':
                raise ValueError(
                    f'incorrect person class 0: {person_name!r}')
            # Allocate both inference shapes before advertising readiness.
            # The first cropped inference otherwise stalls the live stream.
            self._verify_person(np.zeros((256, 256, 3), np.uint8),
                                (0., 0., 256., 256.))
        if self.traffic_light_enabled:
            traffic_path = Path(str(
                self.get_parameter('traffic_light_model_path').value))
            if not traffic_path.is_file():
                raise FileNotFoundError(
                    f'traffic-light YOLO model not found: {traffic_path}')
            self.traffic_light_model_sha256 = hashlib.sha256(
                traffic_path.read_bytes()).hexdigest()
            self.traffic_light_model = YOLO(str(traffic_path))
            labels = tuple(str(name).strip().lower()
                           for name in model_classes(self.traffic_light_model))
            if set(labels) != {
                    'left_red', 'green', 'left_green', 'red', 'yellow'}:
                raise ValueError(f'incorrect traffic-light classes {labels}')

        self.latest = None
        self.latest_lock = threading.Lock()
        self.school_yolo_lock = threading.Lock()
        self.school_road_lock = threading.Lock()
        self.last_received_stamp = -1
        self.skipped_pending = 0
        self.skipped_decode_not_due = 0
        self.inference_turn = 0
        now = time.perf_counter()
        self.model_period = {
            'construction': 1.0 / self.max_fps,
            'school': 1.0 / self.school_max_fps,
            'person': 1.0 / self.person_max_fps,
            'traffic_light': 1.0 / self.traffic_light_max_fps,
        }
        self.model_next_due = {
            'construction': now,
            'school': now + (0.5 / self.school_max_fps
                             if self.construction_enabled else 0.0),
            'person': now + (0.5 / self.person_max_fps
                             if (self.construction_enabled
                                 or self.school_enabled) else 0.0),
            'traffic_light': now + (0.5 / self.traffic_light_max_fps
                                    if any((self.construction_enabled,
                                            self.school_enabled,
                                            self.person_enabled)) else 0.0),
        }
        self.model_last_started = {
            'construction': None, 'school': None, 'person': None,
            'traffic_light': None}
        self.model_last_stamp = {
            'construction': -1, 'school': -1, 'person': -1,
            'traffic_light': -1}
        self.camera_group = MutuallyExclusiveCallbackGroup()
        self.inference_group = MutuallyExclusiveCallbackGroup()
        camera_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.camera_sub = self.create_subscription(
            CompressedImage, self.camera_topic, self.on_image, camera_qos,
            callback_group=self.camera_group)

        self.detection_pub = self.timing_pub = self.debug_pub = None
        if self.construction_enabled:
            self.detection_pub = self.create_publisher(
                String, '/perception/sign_cone/detections', 10)
            self.timing_pub = self.create_publisher(
                String, '/diagnostics/sign_cone_timing', 10)
            if self.visualization:
                self.debug_pub = self.create_publisher(
                    Image, '/perception/sign_cone/debug', 1)

        if self.school_enabled:
            self.school_sign_pub = self.create_publisher(
                Bool, '/perception/school_zone/sign_detected', 10)
            self.school_clear_pub = self.create_publisher(
                Int64, '/perception/school_zone/sign_clear_stamp', 10)
            self.school_timing_pub = self.create_publisher(
                String, '/diagnostics/school_zone_timing', 10)
            self.road_state_pub = self.create_publisher(
                String, '/perception/road_color/state', 10)
            self.road_dark_pub = self.create_publisher(
                Int64, '/perception/road_color/dark_stamp', 10)
            self.road_gray_pub = self.create_publisher(
                Float32, '/perception/road_color/gray_ratio', 10)
            self.road_red_pub = self.create_publisher(
                Float32, '/perception/road_color/red_ratio', 10)
            self.school_debug_pub = self.road_debug_pub = None
            if self.school_visualization:
                self.school_debug_pub = self.create_publisher(
                    Image, '/perception/school_zone/yolo_debug', 1)
                self.road_debug_pub = self.create_publisher(
                    Image, '/perception/road_color/debug', 1)
            self.create_subscription(
                Int64, '/school_zone/relocated', self.on_relocation, 10)

        if self.person_enabled:
            self.person_detection_pub = self.create_publisher(
                String, '/perception/person/detections', 10)
            self.person_timing_pub = self.create_publisher(
                String, '/diagnostics/person_timing', 10)
            self.person_debug_pub = None
            if self.person_visualization:
                self.person_debug_pub = self.create_publisher(
                    Image, '/perception/person/debug', 1)

        if self.traffic_light_enabled:
            self.traffic_detection_pub = self.create_publisher(
                String, '/recognition/traffic_light/detections', 10)
            self.traffic_state_pub = self.create_publisher(
                String, '/recognition/traffic_light/state', 10)
            self.traffic_timing_pub = self.create_publisher(
                String, '/diagnostics/traffic_light_timing', 10)
            self.traffic_debug_pub = None
            if self.traffic_light_visualization:
                self.traffic_debug_pub = self.create_publisher(
                    Image, '/recognition/traffic_light/debug', 1)

        self.create_timer(.02, self.infer_latest,
                          callback_group=self.inference_group)
        self.get_logger().info(
            'shared Camera-4 worker ready '
            f'construction={self.construction_enabled} '
            f'school_zone={self.school_enabled} '
            f'pedestrian={self.person_enabled} '
            f'traffic_light={self.traffic_light_enabled} fp16={self.half}')

    def fresh(self, stamp_ns):
        return 0 <= self.get_clock().now().nanoseconds - stamp_ns <= MAX_FRAME_AGE_NS

    def on_image(self, message):
        stamp_ns = camera_stamp(message.header)
        if (stamp_ns <= self.last_received_stamp or not self.fresh(stamp_ns)
                or (self.expected_frame_id
                    and message.header.frame_id != self.expected_frame_id)):
            return
        received_at = time.perf_counter()
        # Road colour deliberately consumes consecutive source frames.  With
        # that module off, compressed Camera-4 frames between every enabled
        # model's due times cannot produce an inference result, so avoid the
        # JPEG decode while still advancing the received timestamp guard.
        if not self._decode_required(received_at):
            self.last_received_stamp = stamp_ns
            self.skipped_decode_not_due += 1
            return
        frame = self.decode(message)
        if frame is None or not self.fresh(stamp_ns):
            return
        if self.construction_enabled and self.high_resolution:
            if frame.shape[:2] != NATIVE_SIZE[::-1]:
                self.get_logger().error(
                    f'expected {NATIVE_SIZE} frame, got '
                    f'{frame.shape[1]}x{frame.shape[0]}')
                return
        if ((self.person_enabled or self.traffic_light_enabled)
                and frame.shape[:2] != NATIVE_SIZE[::-1]):
            self.get_logger().error(
                f'native camera calibration requires {NATIVE_SIZE}, got '
                f'{frame.shape[1]}x{frame.shape[0]}')
            return
        self.last_received_stamp = stamp_ns
        if self.school_enabled:
            # Preserve the original consecutive-source-frame road decision;
            # it is deliberately independent of alternating YOLO inference.
            self.publish_road(frame, message, stamp_ns)
        with self.latest_lock:
            if self.latest is not None:
                previous_stamp = self.latest[2]
                if any(previous_stamp > self.model_last_stamp[name]
                       for name in self._enabled_models()):
                    self.skipped_pending += 1
            self.latest = frame, message, stamp_ns, received_at

    def on_relocation(self, message):
        with self.school_yolo_lock:
            self.school_yolo.relocate(message.data)
        with self.school_road_lock:
            self.school_road.relocate(message.data)

    @staticmethod
    def decode(message):
        return cv2.imdecode(
            np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_COLOR)

    @staticmethod
    def publish_image(publisher, header, frame):
        image = Image()
        image.header = header
        image.height, image.width = frame.shape[:2]
        image.encoding = 'bgr8'
        image.is_bigendian = 0
        image.step = image.width * 3
        image.data = np.ascontiguousarray(frame).tobytes()
        publisher.publish(image)

    def _enabled_models(self):
        return tuple(name for name, enabled in (
            ('construction', self.construction_enabled),
            ('school', self.school_enabled),
            ('person', self.person_enabled),
            ('traffic_light', self.traffic_light_enabled)) if enabled)

    def _scheduled_model(self, now):
        enabled = self._enabled_models()
        for offset in range(len(enabled)):
            selected = enabled[(self.inference_turn + offset) % len(enabled)]
            if now >= self.model_next_due[selected]:
                return selected
        return None

    def _decode_required(self, now):
        if self.school_enabled:
            return True
        return any(now >= self.model_next_due[name]
                   for name in self._enabled_models())

    def infer_latest(self):
        started = time.perf_counter()
        selected = self._scheduled_model(started)
        if selected is None:
            return
        with self.latest_lock:
            latest = self.latest
        if latest is None:
            return
        frame, message, stamp_ns, received_at = latest
        if (stamp_ns <= self.model_last_stamp[selected]
                or not self.fresh(stamp_ns)):
            return
        previous_started = self.model_last_started[selected]
        actual_period_ms = ((started - previous_started) * 1000.0
                            if previous_started is not None else None)
        self.model_last_started[selected] = started
        self.model_last_stamp[selected] = stamp_ns
        self.model_next_due[selected] = started + self.model_period[selected]
        enabled = self._enabled_models()
        if len(enabled) > 1:
            self.inference_turn = (enabled.index(selected) + 1) % len(enabled)
        if selected == 'construction':
            self.infer_construction(
                frame, message, stamp_ns, received_at, started,
                actual_period_ms)
        elif selected == 'school':
            self.infer_school(
                frame, message, stamp_ns, received_at, started,
                actual_period_ms)
        elif selected == 'person':
            self.infer_person(
                frame, message, stamp_ns, received_at, started,
                actual_period_ms)
        else:
            self.infer_traffic_light(
                frame, message, stamp_ns, received_at, started,
                actual_period_ms)

    def infer_construction(self, frame, message, stamp_ns, received_at,
                           started, actual_period_ms):
        source = frame
        if self.high_resolution:
            left, top, right, bottom = ROI
            source = frame[top:bottom, left:right]
        result = self.construction_model.predict(
            source=source, conf=self.confidence, imgsz=self.image_size,
            device=self.device, half=self.half, verbose=False)[0]
        inferred = time.perf_counter()
        detections = []
        for *box, confidence, class_id in result.boxes.data.detach().cpu().tolist():
            class_id = int(class_id)
            mapped = full_frame_box(box) if self.high_resolution else list(box)
            if mapped is not None:
                detections.append({
                    'class_id': class_id,
                    'class_name': result.names[class_id],
                    'confidence': float(confidence),
                    'bbox_xyxy_px': [float(value) for value in mapped],
                })
        height, width = frame.shape[:2]
        payload = {
            'frame_id': message.header.frame_id,
            'timestamp_sec': message.header.stamp.sec,
            'timestamp_nanosec': message.header.stamp.nanosec,
            'image_width': width,
            'image_height': height,
            'detections': detections,
        }
        if not self.fresh(stamp_ns):
            return
        self.detection_pub.publish(String(
            data=json.dumps(payload, separators=(',', ':'))))
        published = time.perf_counter()
        self.timing_pub.publish(String(data=json.dumps({
            'source_stamp_ns': stamp_ns,
            'queue_ms': (started-received_at)*1000.,
            'actual_model_period_ms': actual_period_ms,
            'configured_model_period_ms': self.model_period['construction']*1000.,
            'inference_and_postprocess_ms': (inferred-started)*1000.,
            'serialization_publish_ms': (published-inferred)*1000.,
            'source_age_ms': (self.get_clock().now().nanoseconds-stamp_ns)/1e6,
            'skipped_pending_total': self.skipped_pending,
            'fp16': self.half,
        }, separators=(',', ':'))))
        if self.debug_pub is not None and self.debug_pub.get_subscription_count():
            self.publish_image(self.debug_pub, message.header, result.plot())

    def infer_school(self, frame, message, stamp_ns, received_at,
                     started, actual_period_ms):
        with self.school_yolo_lock:
            observation = self.school_yolo.process(frame, stamp_ns)
        if observation is None or not self.fresh(stamp_ns):
            return
        if observation['sign_event']:
            self.school_sign_pub.publish(Bool(data=True))
        self.school_clear_pub.publish(Int64(data=observation['clear_stamp']))
        completed = time.perf_counter()
        self.school_timing_pub.publish(String(data=json.dumps({
            'source_stamp_ns': stamp_ns,
            'score': observation['score'],
            'stable': observation['stable'],
            'queue_ms': (started-received_at)*1000.,
            'actual_model_period_ms': actual_period_ms,
            'configured_model_period_ms': self.model_period['school']*1000.,
            'inference_and_postprocess_ms': (completed-started)*1000.,
            'source_age_ms': (self.get_clock().now().nanoseconds-stamp_ns)/1e6,
            'fp16': self.half,
        }, separators=(',', ':'))))
        if (self.school_debug_pub is not None
                and self.school_debug_pub.get_subscription_count()):
            self.publish_image(
                self.school_debug_pub, message.header,
                observation['result'].plot())

    def _verify_person(self, frame, box):
        # Same source frame, weights and confidence. Keep context around
        # the proposal and match the cropped result in full-frame pixels.
        h, w = frame.shape[:2]
        x = max(0, min(w-256, int((box[0]+box[2])/2)-128))
        y = max(0, min(h-256, int((box[1]+box[3])/2)-128))
        result = self.person_model.predict(
            source=frame[y:y+256, x:x+256], classes=[0],
            conf=self.person_confidence, imgsz=640, device=self.device,
            half=self.half, verbose=False, save=False)[0]
        return any(box_iou(box, (x+a, y+b, x+c, y+d)) > 0
                   for a, b, c, d in result.boxes.xyxy.detach().cpu().tolist())

    def infer_person(self, frame, message, stamp_ns, received_at,
                     started, actual_period_ms):
        result = self.person_model.predict(
            source=frame, classes=[0], conf=self.person_confidence,
            imgsz=max(self.image_size, frame.shape[1]), device=self.device, half=self.half,
            verbose=False, save=False)[0]
        raw = []
        # One device-to-host transfer carries boxes, confidence and class.
        for *rectangle, confidence, class_id in (
                result.boxes.data.detach().cpu().tolist()):
            raw.append({
                'class_id': int(class_id),
                'class_name': result.names[int(class_id)],
                'confidence': float(confidence),
                'box_xyxy': [float(value) for value in rectangle],
            })
        detections, suppressed = suppress_duplicates(
            raw, self.person_post_nms_iou)
        for item in detections:
            box = item['box_xyxy']
            if needs_ground_check(box, item['confidence'], *frame.shape[1::-1]):
                item['crop_confirmed'] = self._verify_person(frame, box)
        inferred = time.perf_counter()
        if not self.fresh(stamp_ns):
            return
        height, width = frame.shape[:2]
        payload = {
            'schema': 1,
            'source_stamp_ns': stamp_ns,
            'frame_id': message.header.frame_id,
            'image_width': width,
            'image_height': height,
            'full_frame_status': 'EVALUATED',
            'model_connected': True,
            'model_sha256': self.person_model_sha256,
            'status': 'OK' if detections else 'NO_DETECTIONS',
            'detections': detections,
            'suppressed_duplicates': suppressed,
        }
        self.person_detection_pub.publish(String(data=json.dumps(
            payload, separators=(',', ':'), allow_nan=False)))
        published = time.perf_counter()
        self.person_timing_pub.publish(String(data=json.dumps({
            'source_stamp_ns': stamp_ns,
            'queue_ms': (started-received_at)*1000.,
            'actual_model_period_ms': actual_period_ms,
            'configured_model_period_ms': self.model_period['person']*1000.,
            'inference_and_postprocess_ms': (inferred-started)*1000.,
            'serialization_publish_ms': (published-inferred)*1000.,
            'source_age_ms': (
                self.get_clock().now().nanoseconds-stamp_ns)/1e6,
            'skipped_pending_total': self.skipped_pending,
            'skipped_decode_not_due_total': self.skipped_decode_not_due,
            'fp16': self.half,
        }, separators=(',', ':'), allow_nan=False)))
        if (self.person_debug_pub is not None
                and self.person_debug_pub.get_subscription_count()):
            self.publish_image(
                self.person_debug_pub, message.header, result.plot())

    def infer_traffic_light(self, frame, message, stamp_ns, received_at,
                            started, actual_period_ms):
        result = self.traffic_light_model.predict(
            source=frame, conf=self.traffic_light_confidence, imgsz=1280,
            device=self.device, half=self.half, verbose=False, save=False)[0]
        inferred = time.perf_counter()
        detections = []
        # One device-to-host transfer carries boxes, confidence and class.
        for *rectangle, confidence, class_id in (
                result.boxes.data.detach().cpu().tolist()):
            left, top, right, bottom = map(float, rectangle)
            index = int(class_id)
            detections.append({
                'label': str(result.names[index]).strip().lower(),
                'confidence': float(confidence),
                'x': (left + right) / 2.0,
                'y': (top + bottom) / 2.0,
                'w': right - left,
                'h': bottom - top,
            })
        detections.sort(key=lambda row: row['confidence'], reverse=True)
        calibrated = inspect_frame(
            frame, detections, HORIZONTAL_RYLG, native=True)
        if not self.fresh(stamp_ns):
            return
        state = detections[0]['label'].upper() if detections else 'UNKNOWN'
        payload = {
            'state': state,
            'stamp': {
                'sec': int(message.header.stamp.sec),
                'nanosec': int(message.header.stamp.nanosec),
            },
            'frame_id': message.header.frame_id,
            'image_width': 640,
            'image_height': 480,
            'intersection_view': intersection_view(calibrated),
            'prediction_age_sec': (
                self.get_clock().now().nanoseconds - stamp_ns) / 1e9,
            'valid': bool(detections),
            'position_frame': 'image_pixels',
            'model_sha256': self.traffic_light_model_sha256,
            'predictions': detections,
        }
        self.traffic_detection_pub.publish(String(data=json.dumps(
            payload, separators=(',', ':'), allow_nan=False)))
        self.traffic_state_pub.publish(String(data=state))
        published = time.perf_counter()
        self.traffic_timing_pub.publish(String(data=json.dumps({
            'source_stamp_ns': stamp_ns,
            'queue_ms': (started - received_at) * 1000.0,
            'actual_model_period_ms': actual_period_ms,
            'configured_model_period_ms': (
                self.model_period['traffic_light'] * 1000.0),
            'inference_and_postprocess_ms': (inferred - started) * 1000.0,
            'lamp_inspection_and_publish_ms': (published - inferred) * 1000.0,
            'source_age_ms': (
                self.get_clock().now().nanoseconds - stamp_ns) / 1e6,
            'skipped_pending_total': self.skipped_pending,
            'skipped_decode_not_due_total': self.skipped_decode_not_due,
            'fp16': self.half,
        }, separators=(',', ':'), allow_nan=False)))
        if (self.traffic_debug_pub is not None
                and self.traffic_debug_pub.get_subscription_count()):
            self.publish_image(
                self.traffic_debug_pub, message.header, calibrated)

    def publish_road(self, frame, message, stamp_ns):
        with self.school_road_lock:
            observation = self.school_road.process(
                frame, stamp_ns, self.get_clock().now().nanoseconds)
        if observation is None:
            return
        self.road_state_pub.publish(String(data=observation['state']))
        self.road_dark_pub.publish(Int64(data=observation['dark_stamp']))
        self.road_gray_pub.publish(Float32(data=observation['gray_ratio']))
        self.road_red_pub.publish(Float32(data=observation['red_ratio']))
        if (observation['visualization_frame'] and self.road_debug_pub is not None
                and self.road_debug_pub.get_subscription_count()):
            self.publish_image(
                self.road_debug_pub, message.header,
                annotated_road(frame, observation))

    def destroy_node(self):
        self.instance_lock.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SharedCameraPerception()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
