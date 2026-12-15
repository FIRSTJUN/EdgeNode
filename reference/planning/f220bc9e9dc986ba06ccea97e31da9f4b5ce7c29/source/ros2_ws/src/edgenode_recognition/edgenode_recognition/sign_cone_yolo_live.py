#!/usr/bin/env python3
"""Publish source-stamped traffic-sign detections from the MORAI camera."""

import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from ultralytics import YOLO


from .sign_roi import LEGACY_SIZE, MAX_FRAME_AGE_NS, NATIVE_SIZE, ROI, camera_box, camera_stamp


EXPECTED_CLASSES = ("sign_30", "sign_50", "traffic_cone")


class SignConeYoloLive(Node):
    def __init__(self):
        super().__init__("sign_cone_yolo_live")
        self.declare_parameter(
            "model_path", "/workspace/models/traffic_sign_yolo/weights.pt"
        )
        self.declare_parameter("camera_topic", "/camera/image/compressed")
        self.declare_parameter("device", "0")
        self.declare_parameter("confidence", 0.25)
        self.declare_parameter("image_size", 640)
        self.declare_parameter("max_fps", 5.0)

        self.declare_parameter("high_resolution_roi", False)
        self.declare_parameter("publish_legacy_camera", False)
        self.declare_parameter("diagnostic_only", False)
        self.high_resolution = self.get_parameter("high_resolution_roi").value
        legacy_camera = self.get_parameter("publish_legacy_camera").value
        diagnostic = self.get_parameter("diagnostic_only").value

        model_path = Path(str(self.get_parameter("model_path").value))
        camera_topic = str(self.get_parameter("camera_topic").value)
        self.device = str(self.get_parameter("device").value)
        self.confidence = float(self.get_parameter("confidence").value)
        self.image_size = int(self.get_parameter("image_size").value)
        max_fps = float(self.get_parameter("max_fps").value)

        if not model_path.is_file():
            raise FileNotFoundError(f"YOLO model not found: {model_path}")
        if max_fps <= 0:
            raise ValueError("max_fps must be greater than zero")

        self.model = YOLO(str(model_path))
        names = self.model.names
        actual_classes = tuple(names[index] for index in range(len(names)))
        if actual_classes not in (EXPECTED_CLASSES[:2], EXPECTED_CLASSES):
            raise ValueError(
                f"Incorrect YOLO classes {actual_classes}; expected {EXPECTED_CLASSES}"
            )

        if legacy_camera and (not self.high_resolution or camera_topic == "/camera/image/compressed"):
            raise ValueError("Legacy camera forwarding requires a separate native input")
        if self.high_resolution and self.image_size != 640:
            raise ValueError("The native ROI uses imgsz=640")
        if self.high_resolution:
            cv2.setNumThreads(1)
        self.pending = None
        self.last_received_stamp = -1
        self.skipped = 0
        camera_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.legacy_pub = self.create_publisher(
            CompressedImage, "/camera/image/compressed", camera_qos
        ) if legacy_camera else None
        self.processed_frames = 0
        self.detection_pub = self.create_publisher(
            String, "/diagnostics/highres_sign_shadow" if diagnostic
            else "/perception/sign_cone/detections", 10
        )
        self.debug_pub = self.create_publisher(
            Image, "/perception/sign_cone/debug", 10
        )
        self.camera_sub = self.create_subscription(
            CompressedImage, camera_topic, self.on_image, camera_qos
        )
        self.timing_pub = self.create_publisher(String, "/diagnostics/sign_roi_timing", 10)
        self.create_timer(1.0 / max_fps, self.infer_latest)
        self.get_logger().info(
            f"Sign/cone YOLO live preview ready | input={camera_topic} "
            f"| device={self.device} | classes={actual_classes} | max_fps={max_fps}"
        )

    def fresh(self, stamp):
        return 0 <= self.get_clock().now().nanoseconds - stamp <= MAX_FRAME_AGE_NS

    def on_image(self, msg):
        started = time.perf_counter()
        stamp = camera_stamp(msg.header)
        if stamp <= self.last_received_stamp or not self.fresh(stamp):
            return
        if self.high_resolution and msg.header.frame_id != "Camera-1":
            return
        self.last_received_stamp = stamp
        if self.pending is not None:
            self.skipped += 1
        frame = None
        decode_ms = 0.
        if self.legacy_pub:
            frame = self.decode(msg)
            decode_ms = (time.perf_counter() - started) * 1000
            if frame is None or frame.shape[:2] != NATIVE_SIZE[::-1]:
                self.pending = None
                return
            reduced = cv2.resize(frame, LEGACY_SIZE, interpolation=cv2.INTER_AREA)
            ok, jpeg = cv2.imencode(".jpg", reduced, [cv2.IMWRITE_JPEG_QUALITY, 90])
            if ok:
                self.legacy_pub.publish(CompressedImage(
                    header=msg.header, format="jpeg", data=jpeg.tobytes()
                ))
        self.pending = msg, frame, decode_ms, started, time.perf_counter()

    @staticmethod
    def decode(msg):
        return cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR)

    def infer_latest(self):
        pending, self.pending = self.pending, None
        if pending is None:
            return
        msg, frame, decode_ms, received, callback_end = pending
        stamp = camera_stamp(msg.header)
        started = time.perf_counter()
        if not self.fresh(stamp):
            return
        if frame is None:
            frame = self.decode(msg)
            decode_ms = (time.perf_counter() - started) * 1000
        if frame is None:
            return
        roi_start = time.perf_counter()
        source = frame
        if self.high_resolution:
            if frame.shape[:2] != NATIVE_SIZE[::-1]:
                return
            left, top, right, bottom = ROI
            source = frame[top:bottom, left:right]
        roi_ms = (time.perf_counter() - roi_start) * 1000
        result = self.model.predict(source=source, conf=self.confidence, imgsz=self.image_size,
                                    device=self.device, verbose=False)[0]
        completed = time.perf_counter()
        detections = []
        for *box, confidence, cls in result.boxes.data.detach().cpu().tolist():
            cls = int(cls)
            if self.high_resolution:
                box = camera_box(box)
            if box is not None:
                detections.append({
                    "class_id": cls,
                    "class_name": result.names[cls],
                    "confidence": confidence,
                    "bbox_xyxy_px": box,
                })

        width, height = LEGACY_SIZE if self.high_resolution else frame.shape[:2][::-1]
        payload = {
            "frame_id": msg.header.frame_id,
            "timestamp_sec": msg.header.stamp.sec,
            "timestamp_nanosec": msg.header.stamp.nanosec,
            "image_width": width,
            "image_height": height,
            "detections": detections,
        }
        packed = String(data=json.dumps(payload))
        if not self.fresh(stamp):
            return
        publish_start = time.perf_counter()
        self.detection_pub.publish(packed)
        published = time.perf_counter()
        self.timing_pub.publish(String(data=json.dumps({
            "stamp_ns": stamp, "callback_ms": (callback_end - received) * 1000,
            "queue_ms": (started - callback_end) * 1000, "decode_ms": decode_ms,
            "roi_ms": roi_ms, "preprocess_ms": result.speed["preprocess"],
            "inference_ms": result.speed["inference"], "yolo_postprocess_ms": result.speed["postprocess"],
            "mapping_serialization_ms": (publish_start - completed) * 1000,
            "publish_ms": (published - publish_start) * 1000,
            "e2e_ms": (self.get_clock().now().nanoseconds - stamp) / 1e6,
            "skipped_pending_total": self.skipped,
        })))

        if self.debug_pub.get_subscription_count():
            annotated = np.ascontiguousarray(result.plot())
            debug = Image()
            debug.header = msg.header
            debug.height, debug.width = annotated.shape[:2]
            debug.encoding = "bgr8"
            debug.is_bigendian = 0
            debug.step = debug.width * 3
            debug.data = annotated.tobytes()
            self.debug_pub.publish(debug)

        self.processed_frames += 1
        if self.processed_frames % 50 == 0:
            self.get_logger().info(
                f"Processed {self.processed_frames} frames; "
                f"current frame detections={len(detections)}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SignConeYoloLive()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
