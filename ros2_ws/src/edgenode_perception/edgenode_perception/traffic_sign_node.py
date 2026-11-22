"""Independent local YOLO traffic-sign inference using preserved model assets."""
import json
import re
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String


class TrafficSignNode(Node):
    def __init__(self):
        super().__init__('traffic_sign_node')
        self.declare_parameter('model_path', '/workspace/models/traffic_sign_yolo/weights.pt')
        self.declare_parameter('camera_topic', '/camera/image/compressed')
        self.declare_parameter('confidence', .5)
        self.frame = None
        self.model = None
        self.model_error = None
        try:
            from ultralytics import YOLO
            self.model = YOLO(self.get_parameter('model_path').value)
        except (ImportError, OSError, ValueError, RuntimeError) as exc:
            self.model_error = str(exc)
        self.pub = self.create_publisher(String, '/perception/traffic_signs', 5)
        self.create_subscription(CompressedImage, self.get_parameter('camera_topic').value, self.receive,
                                 qos_profile_sensor_data)
        self.create_timer(.2, self.tick)

    def receive(self, message):
        self.frame = (message, time.monotonic())

    def tick(self):
        result = dict(detections=[], status='MODEL_UNAVAILABLE' if self.model is None else 'CAMERA_STALE',
                      reason=self.model_error)
        sample, self.frame = self.frame, None
        if sample is not None and self.model is not None:
            msg, received = sample
            stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            now = self.get_clock().now().nanoseconds/1e9
            if 0 < stamp <= now <= stamp+.5 and 0 <= time.monotonic()-received <= .5:
                try:
                    frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
                    if frame is None:
                        raise ValueError('IMAGE_DECODE_FAILED')
                    predictions = self.model.predict(frame, conf=self.get_parameter('confidence').value, verbose=False)[0]
                    for box in predictions.boxes:
                        label = predictions.names[int(box.cls.item())]
                        digits = re.search(r'(?:speed[_ -]?(?:limit[_ -]?)?)?(\d{1,3})', label.lower())
                        result['detections'].append(dict(label=label, confidence=float(box.conf.item()),
                            xyxy=box.xyxy[0].tolist(), speed_limit_candidate_kmh=int(digits[1]) if digits else None))
                    result.update(status='DETECTED' if result['detections'] else 'NO_DETECTION',
                                  stamp_s=stamp, valid_until_s=stamp+.5, frame_id=msg.header.frame_id)
                    if self.get_clock().now().nanoseconds/1e9 > stamp+.5:
                        result.update(status='INFERENCE_EXPIRED', detections=[])
                except (ValueError, RuntimeError, TypeError) as exc:
                    result.update(status='INFERENCE_ERROR', reason=str(exc))
        self.pub.publish(String(data=json.dumps(result, allow_nan=False)))


def main(args=None):
    rclpy.init(args=args)
    node = TrafficSignNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
