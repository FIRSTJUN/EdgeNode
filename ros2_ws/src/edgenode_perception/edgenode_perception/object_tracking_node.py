"""Expose existing compensated LiDAR tracks without running a second tracker."""
import json
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class ObjectTrackingNode(Node):
    def __init__(self):
        super().__init__('object_tracking_node')
        self.pub = self.create_publisher(String, '/perception/tracked_objects', 5)
        self.create_subscription(String, '/perception/lane_occupancy', self.receive, 5)

    def receive(self, message):
        try:
            packet = json.loads(message.data)
            stamp = packet['stamp_s']
            now = self.get_clock().now().nanoseconds/1e9
            if type(stamp) not in (int, float) or not math.isfinite(stamp):
                raise ValueError('STAMP_INVALID')
            valid = 0 < stamp <= now <= stamp+.5
            result = dict(stamp_s=stamp, valid_until_s=stamp+.5, frame_id='map',
                          tracks=packet.get('tracks', []) if valid else [],
                          status='SOURCE_TRACKS' if valid else 'STALE',
                          source='/perception/lane_occupancy')
        except (ValueError, TypeError, KeyError, AttributeError):
            result = dict(status='INVALID_SOURCE', tracks=[])
        self.pub.publish(String(data=json.dumps(result, allow_nan=False)))


def main(args=None):
    rclpy.init(args=args)
    node = ObjectTrackingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
