"""Display the existing obstacle debug image and timestamp-matched metadata."""
from collections import OrderedDict
import json
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

TITLE = 'EdgeNode | MORAI Obstacle Fusion (LIVE)'
BASE = '/perception/obstacle_fusion'


def main():
    rclpy.init()
    node = rclpy.create_node('obstacle_live_viewer')
    packets = OrderedDict()
    frame = None
    received = 0.0
    count = 0
    logged = 0

    def metadata(msg):
        try:
            packet = json.loads(msg.data)
        except ValueError:
            return
        source = packet.get('camera_stamp_s')
        if source is None:
            return
        packets[round(source * 1000)] = packet
        while len(packets) > 30:
            packets.popitem(last=False)

    def image(msg):
        nonlocal frame, received, count
        frame = msg
        received = time.monotonic()
        count += 1

    node.create_subscription(String, BASE, metadata, qos_profile_sensor_data)
    node.create_subscription(CompressedImage, BASE + '/debug/compressed', image,
                             qos_profile_sensor_data)
    cv2.namedWindow(TITLE, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(TITLE, 1050, 520)
    print('viewer initialized', flush=True)
    if frame is None:
        cv2.imshow(TITLE, np.zeros((480, 1000, 3), np.uint8))
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.03)
            if frame is not None:
                picture = cv2.imdecode(np.frombuffer(frame.data, np.uint8), cv2.IMREAD_COLOR)
                if picture is None:
                    continue
                stamp = round((frame.header.stamp.sec + frame.header.stamp.nanosec / 1e9) * 1000)
                packet = packets.get(stamp)
                canvas = np.full((picture.shape[0], picture.shape[1] + 485, 3), 24, np.uint8)
                canvas[:, :picture.shape[1]] = picture
                offset = picture.shape[1] + 14

                def label(value, y, color=(230, 230, 230), x=0):
                    cv2.putText(canvas, value, (offset + x, y), cv2.FONT_HERSHEY_SIMPLEX,
                                .50, color, 1, cv2.LINE_AA)

                live = time.monotonic() - received < 1.0
                label('MORAI / LIVE' if live else 'MORAI / LAST FRAME (STALE)', 26,
                      (110, 235, 120) if live else (90, 160, 255))
                if packet is None:
                    label('Waiting for metadata for this image', 55)
                else:
                    status = packet.get('lidar_status', '?')
                    label(f"YOLO {packet['yolo_fps']:.1f} FPS  |  LiDAR {packet['lidar_hz']:.1f} Hz ({status})", 53)
                    for column, heading in zip((0, 110, 175, 245, 354), ('Class', 'YOLO', 'Range', 'Match', 'X / Y (m)')):
                        label(heading, 83, x=column)
                    objects = packet.get('objects', [])
                    for i, obj in enumerate(objects[:14]):
                        confidence, distance = obj['confidence'], obj['range_m']
                        score = '--' if confidence is None else f'{confidence:.0%}'
                        rng = '--' if distance is None else f'{distance:.2f}m'
                        agreement = obj['agreement']
                        position = obj['position_m']
                        xy = '--' if position is None else f'{position[0]:.1f} / {position[1]:.1f}'
                        color = (120, 230, 130) if agreement == 'matched' else (150, 203, 250)
                        for column, value in zip((0, 110, 175, 245, 354),
                                                 (obj['label'], score, rng, agreement, xy)):
                            label(value, 109 + 23 * i, color, x=column)
                    if not objects:
                        label('No objects in this frame', 109)
                cv2.imshow(TITLE, canvas)
                if count != logged and (logged == 0 or count - logged >= 120):
                    print(f'frame={count} stamp_ms={stamp} metadata={packet is not None}', flush=True)
                    logged = count
            if cv2.waitKey(1) & 0xff in (27, ord('q')):
                break
            if cv2.getWindowProperty(TITLE, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
