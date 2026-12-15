import cv2
import numpy as np
import rclpy
import torch

from pathlib import Path
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from ultralytics import YOLO


class CombinedVisualizer(Node):

    def __init__(self):
        super().__init__('combined_object_visualizer')

        torch.set_num_threads(1)

        person_model = Path('/workspace/yolo26n.pt')

        candidates = [
            Path('/workspace/experiments/sign_cone_v3/best.pt'),
            Path('/workspace/local_data/runs/sign_cone_v3_full_labels-2/weights/best.pt')
        ]

        sign_model = next((p for p in candidates if p.is_file()), None)

        if sign_model is None:
            raise FileNotFoundError('Sign & Cone V3 model not found')

        self.object_model = YOLO(str(person_model))
        self.sign_model = YOLO(str(sign_model))

        self.device = 'cuda:0'

        self.colors = {
            'person': (0, 255, 0),
            'car': (255, 100, 0),
            'traffic_cone': (0, 165, 255),
            'sign_30': (0, 0, 255),
            'sign_50': (255, 0, 180)
        }

        self.latest = None

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        self.sub = self.create_subscription(
            CompressedImage,
            '/camera/image/compressed',
            self.camera_callback,
            qos
        )

        self.pub = self.create_publisher(
            CompressedImage,
            '/visualization/combined/compressed',
            1
        )

        self.timer = self.create_timer(0.33, self.process)

        self.get_logger().info('Combined Object Visualizer READY')
        self.get_logger().info(f'Sign model: {sign_model}')
        self.get_logger().info(
            'RQT: /visualization/combined/compressed'
        )

    def camera_callback(self, msg):
        self.latest = msg

    def draw(self, frame, result, names):

        for box in result.boxes:

            cls = int(box.cls.item())
            name = names[cls]

            if name not in self.colors:
                continue

            conf = float(box.conf.item())

            x1, y1, x2, y2 = map(
                int, box.xyxy[0].tolist()
            )

            color = self.colors[name]

            cv2.rectangle(
                frame, (x1, y1), (x2, y2),
                color, 2
            )

            cv2.putText(
                frame,
                f'{name} {conf:.2f}',
                (x1, max(25, y1 - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65, color, 2
            )

    def process(self):

        if self.latest is None:
            return

        msg = self.latest
        self.latest = None

        frame = cv2.imdecode(
            np.frombuffer(msg.data, np.uint8),
            cv2.IMREAD_COLOR
        )

        if frame is None:
            return

        try:

            objects = self.object_model.predict(
                frame,
                classes=[0, 2],
                imgsz=1280,
                conf=0.35,
                device=self.device,
                verbose=False
            )[0]

            signs = self.sign_model.predict(
                frame,
                imgsz=1280,
                conf=0.35,
                device=self.device,
                verbose=False
            )[0]

            output = frame.copy()

            self.draw(
                output,
                objects,
                self.object_model.names
            )

            self.draw(
                output,
                signs,
                self.sign_model.names
            )

            cv2.putText(
                output,
                'EdgeNode | Combined Perception',
                (20, 35),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (255, 255, 255),
                2
            )

            ok, encoded = cv2.imencode('.jpg', output)

            if ok:
                out = CompressedImage()
                out.header = msg.header
                out.format = 'jpeg'
                out.data = encoded.tobytes()
                self.pub.publish(out)

        except Exception as e:
            self.get_logger().error(str(e))


def main():
    rclpy.init()
    node = CombinedVisualizer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

