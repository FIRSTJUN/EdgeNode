"""Route one module's path and speed to the unchanged Phase A control node."""
import json
import time

import rclpy
from edgenode_behavior_msgs.msg import BehaviorPlan
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import Float32, String

from .selection import ExclusiveSelector, NORMAL, STATIC, StaticCandidate


class BehaviorManagerNode(Node):
    """An exclusive mux, not a safety supervisor or motion planner."""

    def __init__(self):
        super().__init__('behavior_manager')
        self.declare_parameter('static_candidate_timeout_sec', 0.35)
        timeout = float(self.get_parameter('static_candidate_timeout_sec').value)
        if not 0.05 <= timeout <= 0.6:
            raise ValueError('static_candidate_timeout_sec must be in [0.05, 0.6]')
        self.selector = ExclusiveSelector(int(timeout * 1e9))

        self.path_pub = self.create_publisher(Path, '/planning/local_path', 10)
        self.speed_pub = self.create_publisher(Float32, '/planning/target_speed', 10)
        self.error_pub = self.create_publisher(Float32, '/planning/target_error', 10)
        self.state_pub = self.create_publisher(String, '/planning/avoidance_state', 10)
        self.selection_pub = self.create_publisher(String, '/behavior/selected_module', 10)

        self._normal = {}
        self.create_subscription(
            Path, '/behavior/normal/local_path', self._normal_path, 10)
        self.create_subscription(
            Float32, '/behavior/normal/target_speed', self._normal_speed, 10)
        self.create_subscription(
            Float32, '/behavior/normal/target_error', self._normal_error, 10)
        self.create_subscription(
            String, '/behavior/normal/avoidance_state', self._normal_state, 10)
        self.create_subscription(
            BehaviorPlan, '/behavior/static/plan', self._static_plan, 10)
        self.create_timer(0.05, self._poll)
        self._publish_selection('STARTUP_NORMAL')

    @staticmethod
    def _now_ns():
        return time.monotonic_ns()

    def _remember_normal(self, key, message):
        self._normal[key] = (message, self._now_ns())

    def _normal_path(self, message):
        self._remember_normal('path', message)
        if self.selector.selected == NORMAL:
            self.path_pub.publish(message)

    def _normal_speed(self, message):
        self._remember_normal('speed', message)
        if self.selector.selected == NORMAL:
            self.speed_pub.publish(message)

    def _normal_error(self, message):
        self._remember_normal('error', message)
        if self.selector.selected == NORMAL:
            self.error_pub.publish(message)

    def _normal_state(self, message):
        self._remember_normal('state', message)
        if self.selector.selected == NORMAL:
            self.state_pub.publish(message)

    def _static_plan(self, message):
        before = self.selector.selected
        selected = self.selector.accept_static(StaticCandidate(
            active=bool(message.active),
            valid=bool(message.valid),
            path_point_count=len(message.path.poses),
            target_speed_kmh=float(message.target_speed_kmh),
            received_ns=self._now_ns(),
        ))
        if selected == STATIC:
            self.path_pub.publish(message.path)
            self.speed_pub.publish(Float32(data=message.target_speed_kmh))
            self.error_pub.publish(Float32(data=message.target_error))
            self.state_pub.publish(String(data=message.control_state))
        elif before == STATIC:
            self._publish_latest_normal()
        if selected != before:
            self._publish_selection(message.reason or 'STATIC_CANDIDATE_UPDATE')

    def _publish_latest_normal(self):
        now = self._now_ns()
        for key, publisher in (
            ('path', self.path_pub),
            ('speed', self.speed_pub),
            ('error', self.error_pub),
            ('state', self.state_pub),
        ):
            item = self._normal.get(key)
            if item is not None and now - item[1] <= self.selector.candidate_timeout_ns:
                publisher.publish(item[0])

    def _poll(self):
        before = self.selector.selected
        selected = self.selector.poll(self._now_ns())
        if before == STATIC and selected == NORMAL:
            self._publish_latest_normal()
            self._publish_selection('STATIC_CANDIDATE_STALE_FALLBACK_TO_NORMAL')

    def _publish_selection(self, reason):
        self.selection_pub.publish(String(data=json.dumps({
            'selected_module': self.selector.selected,
            'reason': reason,
            'new_stop_logic': False,
            'speed_target_modified_by_manager': False,
        }, separators=(',', ':'))))


def main(args=None):
    rclpy.init(args=args)
    node = BehaviorManagerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
