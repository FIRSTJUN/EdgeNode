#!/usr/bin/env python3
"""Preview the original sign-only YOLO model in MORAI via ROS 2/rqt_image_view."""

import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from ultralytics import YOLO


DEFAULT_MODEL = (
    "/workspace/local_data/datasets/edgenode_sign_cone_v1/"
    "pretrained/sign_30_50_original.pt"
)


class SignOnlyPreview(Node):
    def __init__(self):
        super().__init__("sign_only_yolo_preview")
        self.declare_parameter("model_path", DEFAULT_MODEL)
        self.declare_parameter("camera_topic", "/camera/image/compressed")
        self.declare_parameter("confidence", 0.25)
        self.declare_parameter("max_fps", 5.0)
        self.declare_parameter("device", "0")

        model_path = self.get_parameter("model_path").value
        if not os.path.isfile(model_path):
            raise FileNotFoundError(f"Original sign-only model not found: {model_path}")

        self.model = YOLO(model_path)
        self.confidence = float(self.get_parameter("confidence").value)
        self.period_sec = 1.0 / max(0.1, float(self.get_parameter("max_fps").value))
        self.device = str(self.get_parameter("device").value)
        self.last_processed = 0.0
        self.last_logged = 0.0
        self.processing = False

        # Reliable publishing lets default rqt_image_view subscribers receive the topic.
        pub_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.publisher = self.create_publisher(
            Image, "/perception/sign_only/debug", pub_qos
        )
        self.subscription = self.create_subscription(
            CompressedImage,
            str(self.get_parameter("camera_topic").value),
            self.on_image,
            qos_profile_sensor_data,
        )
        self.get_logger().info(f"ORIGINAL sign-only YOLO model: {model_path}")
        self.get_logger().info(f"Classes: {self.model.names}")
        self.get_logger().info("RQt topic: /perception/sign_only/debug")
        self.get_logger().info("Detection only: NO vehicle control commands")

    def on_image(self, msg):
        now = time.monotonic()
        if self.processing or now - self.last_processed < self.period_sec:
            return
        self.processing = True
        self.last_processed = now
        try:
            raw = np.frombuffer(msg.data, dtype=np.uint8)
            frame = cv2.imdecode(raw, cv2.IMREAD_COLOR)
            if frame is None:
                self.get_logger().warn("Could not decode camera frame")
                return
            result = self.model.predict(
                source=frame,
                conf=self.confidence,
                imgsz=640,
                device=self.device,
                verbose=False,
            )[0]
            annotated = np.ascontiguousarray(result.plot())  # BGR image
            h, w = annotated.shape[:2]
            output = Image()
            output.header = msg.header
            output.height = h
            output.width = w
            output.encoding = "bgr8"
            output.is_bigendian = 0
            output.step = w * 3
            output.data = annotated.tobytes()
            self.publisher.publish(output)

            if now - self.last_logged >= 2.0:
                detected = [
                    f"{self.model.names[int(box.cls.item())]} "
                    f"{float(box.conf.item()):.2f}"
                    for box in result.boxes
                ]
                self.get_logger().info(
                    "ORIGINAL: " + (", ".join(detected) if detected else "no detections")
                )
                self.last_logged = now
        except Exception as exc:
            self.get_logger().error(f"Inference error: {exc}")
        finally:
            self.processing = False


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SignOnlyPreview()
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
