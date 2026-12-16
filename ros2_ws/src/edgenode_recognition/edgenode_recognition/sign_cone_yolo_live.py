#!/usr/bin/env python3
"""Latest-frame-only sign/cone YOLO inference, bounded to at most 5 FPS."""

import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import torch
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from ultralytics import YOLO

from .sign_roi import MAX_FRAME_AGE_NS, NATIVE_SIZE, ROI, camera_stamp, full_frame_box
from .single_instance import SingleInstanceLock


EXPECTED_CLASSES = ('sign_30', 'sign_50', 'traffic_cone')


class SignConeYoloLive(Node):
    def __init__(self):
        super().__init__('sign_cone_yolo_live')
        for name, value in (
                ('model_path', '/workspace/models/sign_cone_v3/best.pt'),
                ('camera_topic', '/camera/image/compressed'),
                ('expected_frame_id', 'Camera-4'),
                ('device', '0'), ('confidence', 0.25),
                ('image_size', 640), ('max_fps', 5.0),
                ('high_resolution_roi', False),
                ('visualization_enabled', False), ('half_precision', True),
                ('instance_lock_file', '/tmp/edgenode_sign_cone_yolo.lock')):
            self.declare_parameter(name, value)

        self.instance_lock = SingleInstanceLock(str(
            self.get_parameter('instance_lock_file').value))
        model_path = Path(str(self.get_parameter('model_path').value))
        if not model_path.is_file():
            raise FileNotFoundError(f'YOLO model not found: {model_path}')
        self.camera_topic = str(self.get_parameter('camera_topic').value)
        self.expected_frame_id = str(self.get_parameter('expected_frame_id').value)
        self.device = str(self.get_parameter('device').value)
        self.confidence = float(self.get_parameter('confidence').value)
        self.image_size = int(self.get_parameter('image_size').value)
        self.max_fps = float(self.get_parameter('max_fps').value)
        self.high_resolution = bool(self.get_parameter('high_resolution_roi').value)
        self.visualization = bool(self.get_parameter('visualization_enabled').value)
        requested_half = bool(self.get_parameter('half_precision').value)
        if not 0.0 < self.max_fps <= 5.0:
            raise ValueError('max_fps must be in (0, 5]')
        if self.high_resolution and self.image_size != 640:
            raise ValueError('native Camera ROI requires image_size=640')
        self.half = bool(
            requested_half and self.device.lower() != 'cpu'
            and torch.cuda.is_available())

        cv2.setNumThreads(1)
        self.model = YOLO(str(model_path))
        names = self.model.names
        actual_classes = tuple(
            names[index] for index in sorted(names)
        ) if isinstance(names, dict) else tuple(names)
        if actual_classes != EXPECTED_CLASSES:
            raise ValueError(
                f'incorrect YOLO classes {actual_classes}; expected {EXPECTED_CLASSES}')

        self.pending = None
        self.last_received_stamp = -1
        self.last_inferred_stamp = -1
        self.skipped_pending = 0
        self.processed_frames = 0
        camera_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.detection_pub = self.create_publisher(
            String, '/perception/sign_cone/detections', 10)
        self.timing_pub = self.create_publisher(
            String, '/diagnostics/sign_cone_timing', 10)
        self.debug_pub = (
            self.create_publisher(Image, '/perception/sign_cone/debug', 1)
            if self.visualization else None)
        self.camera_sub = self.create_subscription(
            CompressedImage, self.camera_topic, self.on_image, camera_qos)
        self.create_timer(1.0 / self.max_fps, self.infer_latest)
        self.get_logger().info(
            f'sign/cone YOLO ready input={self.camera_topic} '
            f'frame={self.expected_frame_id or "any"} device={self.device} '
            f'fp16={self.half} max_fps={self.max_fps} '
            f'visualization={self.visualization}')

    def fresh(self, stamp_ns):
        return 0 <= self.get_clock().now().nanoseconds - stamp_ns <= MAX_FRAME_AGE_NS

    def on_image(self, message):
        stamp_ns = camera_stamp(message.header)
        if (stamp_ns <= self.last_received_stamp or not self.fresh(stamp_ns)
                or (self.expected_frame_id
                    and message.header.frame_id != self.expected_frame_id)):
            return
        self.last_received_stamp = stamp_ns
        if self.pending is not None:
            self.skipped_pending += 1
        self.pending = message, time.perf_counter()

    @staticmethod
    def decode(message):
        return cv2.imdecode(
            np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_COLOR)

    def infer_latest(self):
        pending, self.pending = self.pending, None
        if pending is None:
            return
        message, received_at = pending
        stamp_ns = camera_stamp(message.header)
        if stamp_ns <= self.last_inferred_stamp or not self.fresh(stamp_ns):
            return
        started = time.perf_counter()
        frame = self.decode(message)
        decoded = time.perf_counter()
        if frame is None:
            return
        source = frame
        if self.high_resolution:
            if frame.shape[:2] != NATIVE_SIZE[::-1]:
                self.get_logger().error(
                    f'expected {NATIVE_SIZE} native frame, got {frame.shape[1]}x{frame.shape[0]}')
                return
            left, top, right, bottom = ROI
            source = frame[top:bottom, left:right]

        result = self.model.predict(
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
        self.last_inferred_stamp = stamp_ns
        published = time.perf_counter()
        self.timing_pub.publish(String(data=json.dumps({
            'source_stamp_ns': stamp_ns,
            'queue_ms': (started - received_at) * 1000.0,
            'decode_ms': (decoded - started) * 1000.0,
            'inference_and_postprocess_ms': (inferred - decoded) * 1000.0,
            'serialization_publish_ms': (published - inferred) * 1000.0,
            'source_age_ms': (self.get_clock().now().nanoseconds - stamp_ns) / 1e6,
            'skipped_pending_total': self.skipped_pending,
            'fp16': self.half,
        }, separators=(',', ':'))))

        if self.debug_pub is not None and self.debug_pub.get_subscription_count():
            annotated = np.ascontiguousarray(result.plot())
            debug = Image()
            debug.header = message.header
            debug.height, debug.width = annotated.shape[:2]
            debug.encoding = 'bgr8'
            debug.is_bigendian = 0
            debug.step = debug.width * 3
            debug.data = annotated.tobytes()
            self.debug_pub.publish(debug)
        self.processed_frames += 1

    def destroy_node(self):
        self.instance_lock.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SignConeYoloLive()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
