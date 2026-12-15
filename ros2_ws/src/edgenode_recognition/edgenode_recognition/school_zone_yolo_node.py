import time
from pathlib import Path
from collections import deque

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Int64, Bool
from ultralytics import YOLO


def sign_score(frame, boxes):
    """Exclude paired overhead dark panels with blue-green illumination only."""
    h, w = frame.shape[:2]
    panels = {}
    for i, (x, y, right, bottom, score) in enumerate(boxes):
        dx, dy = right-x, bottom-y
        if not (0 < dy < .12*h and .55*dy <= dx <= 1.4*dy and bottom < .20*h):
            continue
        roi = frame[max(0,int(y)):int(bottom), max(0,int(x)):int(right)]
        if not roi.size:
            continue
        hue, sat, value = cv2.split(cv2.cvtColor(roi, cv2.COLOR_BGR2HSV))
        red = ((hue < 15) | (hue > 165)) & (sat > 90) & (value > 95)
        lit = (hue >= 35) & (hue <= 115) & (sat > 60) & (value > 100)
        if (value < 100).mean() > .75 and red.mean() < .02 and lit.mean() > .01:
            panels[i] = (x, bottom, dx)
    excluded = {i for i, (x, y, width) in panels.items()
                for j, (u, v, size) in panels.items()
                if i != j and 2*width < abs(x-u) < 7*width
                and abs(y-v) < width and .65 < size/width < 1.5}
    return max((box[4] for i, box in enumerate(boxes) if i not in excluded), default=0.0)


class SchoolZoneYOLONode(Node):

    def __init__(self):
        super().__init__('school_zone_yolo_node')

        self.declare_parameter('model_path', '/workspace/runs/school_zone/school_zone_v1/weights/best.pt')
        self.declare_parameter('device', '0')
        model_path = Path(str(self.get_parameter('model_path').value)).expanduser()
        if not model_path.is_file():
            raise FileNotFoundError(f'YOLO weights not found: {model_path}')
        self.model = YOLO(str(model_path))
        self.device = str(self.get_parameter('device').value)

        self.camera_sub = self.create_subscription(
            CompressedImage,
            '/camera/image/compressed',
            self.callback,
            qos_profile_sensor_data
        )

        self.pavement_exit = self.declare_parameter('morai_pavement_exit', False).value
        self.clear_pub = self.create_publisher(Int64, '/perception/school_zone/sign_clear_stamp', 10)
        self.sign_pub = self.create_publisher(
            Bool,
            '/perception/school_zone/sign_detected',
            10
        )

        self.debug_pub = self.create_publisher(
            Image,
            '/perception/school_zone/yolo_debug',
            qos_profile_sensor_data
        )

        self.history = deque(maxlen=5)
        self.event_sent = False
        self.missing_frames = 0
        self.last_run = 0.0
        self.last_source_stamp = None
        self.create_subscription(Int64, '/school_zone/relocated', self.on_relocation, 10)

        self.get_logger().info(
            'School Zone YOLO Bridge Ready!'
        )

    def on_relocation(self, msg):
        self.history.clear()
        self.event_sent = False
        self.missing_frames = 0
        self.last_run = 0.0
        self.last_source_stamp = msg.data

    def callback(self, msg):

        # 최대 5FPS로 추론
        now = time.monotonic()

        if now - self.last_run < 0.2:
            return

        source = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        age = self.get_clock().now().nanoseconds - source
        if source <= 0 or not 0 <= age <= 500_000_000:
            self.history.clear()
            return
        if self.last_source_stamp is not None:
            if source <= self.last_source_stamp:
                return
            if source - self.last_source_stamp > 700_000_000:
                self.history.clear()
                self.missing_frames = 0
        self.last_source_stamp = source
        self.last_run = now

        frame = cv2.imdecode(
            np.frombuffer(msg.data, dtype=np.uint8),
            cv2.IMREAD_COLOR
        )

        if frame is None:
            self.history.clear()
            return

        # YOLO 추론
        result = self.model.predict(
            frame,
            conf=0.5,
            imgsz=640,
            device=self.device,
            verbose=False
        )[0]

        score = float(result.boxes.conf.max()) if len(result.boxes) else 0.0
        if self.pavement_exit:
            boxes = [row[:5] for row in result.boxes.data.tolist()]
            score = sign_score(frame, boxes)
            if self.get_clock().now().nanoseconds - source > 500_000_000:
                self.history.clear()
                return
            self.clear_pub.publish(Int64(data=0 if score else source))
        detected = score > 0

        # 최근 5프레임 인식 결과 저장
        self.history.append(score)

        if detected:
            self.missing_frames = 0
        else:
            self.missing_frames += 1

        # 최근 5프레임 중 3회 이상 탐지 + 최소 1회 confidence >= 0.80
        stable = (
            len(self.history) == 5
            and sum(conf >= 0.5 for conf in self.history) >= 3
            and max(self.history) >= 0.80
        )

        if stable and not self.event_sent:

            self.sign_pub.publish(Bool(data=True))

            self.get_logger().info(
                'SCHOOL ZONE CONFIRMED -> True published!'
            )

            self.event_sent = True

        # 표지판이 충분히 오래 사라지면 재탐지 허용
        if self.missing_frames >= 10:
            self.event_sent = False
            self.history.clear()

        # YOLO 결과 이미지 발행
        annotated = result.plot()

        out = Image()
        out.header = msg.header
        out.height, out.width = annotated.shape[:2]
        out.encoding = 'bgr8'
        out.is_bigendian = 0
        out.step = out.width * 3
        out.data = annotated.tobytes()

        self.debug_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SchoolZoneYOLONode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
