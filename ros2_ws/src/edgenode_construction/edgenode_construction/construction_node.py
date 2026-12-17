#!/usr/bin/env python3
"""Publish a construction speed ceiling; never publish path, steering or control."""

import json

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

from .construction_state import ConstructionConfig, ConstructionState


class ConstructionNode(Node):
    def __init__(self):
        super().__init__('construction_node')
        defaults = ConstructionConfig()
        for name, value in (
                ('detection_topic', '/perception/sign_cone/detections'),
                ('localization_topic', '/localization/odometry'),
                ('speed_cap_topic', '/construction/speed_cap'),
                ('state_topic', '/construction/state'),
                ('expected_frame_id', defaults.expected_frame_id),
                ('site_x', defaults.site_x), ('site_y', defaults.site_y),
                ('sign_x', defaults.sign_x), ('sign_y', defaults.sign_y),
                ('recognition_radius_m', defaults.recognition_radius_m),
                ('core_radius_m', defaults.core_radius_m),
                ('release_radius_m', defaults.release_radius_m),
                ('speed_cap_kmh', defaults.speed_cap_kmh),
                ('sign_confidence', defaults.sign_confidence),
                ('cone_confidence', defaults.cone_confidence),
                ('sign_confirmation_frames', defaults.sign_confirmation_frames),
                ('confirmation_window_sec', defaults.confirmation_window_sec),
                ('approach_timeout_sec', defaults.approach_timeout_sec),
                ('exit_clear_frames', defaults.exit_clear_frames),
                ('release_clear_frames', defaults.release_clear_frames),
                ('max_frame_age_sec', defaults.max_frame_age_sec),
                ('sign_roi', list(defaults.sign_roi))):
            self.declare_parameter(name, value)

        self.state = ConstructionState(ConstructionConfig(
            expected_frame_id=str(self.get_parameter('expected_frame_id').value),
            site_x=float(self.get_parameter('site_x').value),
            site_y=float(self.get_parameter('site_y').value),
            sign_x=float(self.get_parameter('sign_x').value),
            sign_y=float(self.get_parameter('sign_y').value),
            recognition_radius_m=float(self.get_parameter('recognition_radius_m').value),
            core_radius_m=float(self.get_parameter('core_radius_m').value),
            release_radius_m=float(self.get_parameter('release_radius_m').value),
            speed_cap_kmh=float(self.get_parameter('speed_cap_kmh').value),
            sign_confidence=float(self.get_parameter('sign_confidence').value),
            cone_confidence=float(self.get_parameter('cone_confidence').value),
            sign_confirmation_frames=int(self.get_parameter('sign_confirmation_frames').value),
            confirmation_window_sec=float(self.get_parameter('confirmation_window_sec').value),
            approach_timeout_sec=float(self.get_parameter('approach_timeout_sec').value),
            exit_clear_frames=int(self.get_parameter('exit_clear_frames').value),
            release_clear_frames=int(self.get_parameter('release_clear_frames').value),
            max_frame_age_sec=float(self.get_parameter('max_frame_age_sec').value),
            sign_roi=tuple(float(v) for v in self.get_parameter('sign_roi').value)))
        self.sequence = 0
        self.reported_speed_cap = None
        self.speed_cap_pub = self.create_publisher(
            String, self.get_parameter('speed_cap_topic').value, 10)
        self.state_pub = self.create_publisher(
            String, self.get_parameter('state_topic').value, 10)
        self.create_subscription(
            String, self.get_parameter('detection_topic').value,
            self._detections, 1)
        self.create_subscription(
            Odometry, self.get_parameter('localization_topic').value,
            self._localization, 10)
        self.create_timer(0.2, self._publish)
        self.get_logger().info(
            'Independent construction speed-cap provider ready; no control output')

    def _detections(self, message):
        self.state.observe(message.data, self.get_clock().now().nanoseconds)

    def _localization(self, message):
        position = message.pose.pose.position
        self.state.observe_pose(
            position.x, position.y, self.get_clock().now().nanoseconds)

    def _publish(self):
        now_ns = self.get_clock().now().nanoseconds
        self.sequence += 1
        snapshot = self.state.snapshot(now_ns)
        cap = snapshot['cap_kmh']
        if cap != self.reported_speed_cap:
            reason = snapshot['reason']
            message = (f'Construction speed cap applied: {cap:g} km/h'
                       if cap is not None else 'Construction speed cap released')
            self.get_logger().info(f'{message} ({reason})')
            self.reported_speed_cap = cap
        envelope = {
            'schema': 1,
            'source': 'construction',
            'sequence': self.sequence,
            'published_stamp_ns': now_ns,
            'active': snapshot['active'],
            'cap_kmh': snapshot['cap_kmh'],
            'state': snapshot['state'],
            'reason': snapshot['reason'],
        }
        self.speed_cap_pub.publish(String(
            data=json.dumps(envelope, separators=(',', ':'))))
        self.state_pub.publish(String(data=json.dumps(
            dict(envelope, **snapshot), separators=(',', ':'))))


def main(args=None):
    rclpy.init(args=args)
    node = ConstructionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
