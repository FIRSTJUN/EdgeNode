"""Route exactly one atomic behavior plan to the existing controller."""
import json
import math
import time

import rclpy
from edgenode_behavior_msgs.msg import BehaviorPlan
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String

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

        self.plan_pub = self.create_publisher(
            BehaviorPlan, '/behavior/selected_plan', 10)
        selection_qos = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.selection_pub = self.create_publisher(
            String, '/behavior/selected_module', selection_qos)

        self._normal = None
        self._normal_common_stop = False
        self._approach_override_active = False
        self._awaiting_normal_after_handoff = False
        self.create_subscription(
            BehaviorPlan, '/behavior/normal/plan', self._normal_plan, 10)
        self.create_subscription(
            BehaviorPlan, '/behavior/static/plan', self._static_plan, 10)
        self.create_timer(0.05, self._poll)
        self._publish_selection('STARTUP_NORMAL')

    @staticmethod
    def _now_ns():
        return time.monotonic_ns()

    @staticmethod
    def _normal_usable(message):
        speed = float(message.target_speed_kmh)
        return (
            message.module_id == NORMAL
            and bool(message.valid)
            and message.header.frame_id.lstrip('/') == 'map'
            and message.path.header.frame_id.lstrip('/') == 'map'
            and math.isfinite(speed) and speed >= 0.0
            and math.isfinite(float(message.target_error))
            and not bool(message.handoff_ready)
            and (speed <= 0.05 or bool(message.active) and len(message.path.poses) >= 2)
            and (not bool(message.common_stop) or speed <= 0.05)
        )

    def _normal_plan(self, message):
        if not self._normal_usable(message):
            return
        self._normal = (message, self._now_ns())
        self._normal_common_stop = bool(
            message.common_stop and message.target_speed_kmh <= 0.05)
        if self.selector.selected == STATIC:
            # Only A's common authorities (sensor, enable, goal, emergency)
            # may override the selected B motion. A path-specific limits do not.
            if message.common_stop and message.target_speed_kmh <= 0.05:
                self.plan_pub.publish(message)
            return
        if self._approach_override_active:
            # Keep A selected so it refreshes and checks its normal path.
            # A's collision/common zero target keeps immediate authority;
            # only positive A output is replaced by B's lower approach cap.
            if message.target_speed_kmh <= 0.05:
                self.plan_pub.publish(message)
            return
        if self._awaiting_normal_after_handoff:
            if message.common_stop:
                self.plan_pub.publish(message)
            elif message.active and message.target_speed_kmh > 0.05:
                self._awaiting_normal_after_handoff = False
                self.plan_pub.publish(message)
            return
        self.plan_pub.publish(message)

    def _static_plan(self, message):
        before = self.selector.selected
        approach = message.control_state == 'STATIC_CLASSIFICATION_APPROACH'
        selected = self.selector.accept_static(StaticCandidate(
            active=bool(message.active),
            valid=bool(message.valid),
            path_point_count=len(message.path.poses),
            target_speed_kmh=float(message.target_speed_kmh),
            received_ns=self._now_ns(),
            handoff_ready=bool(message.handoff_ready),
            motion_ready=message.control_state == 'STATIC_AVOIDANCE',
        ))
        if approach:
            # Approach is an A-path speed override, not a B-path handoff.
            # Keeping A selected prevents its live path/safety refresh from
            # freezing while classification and candidate planning finish.
            usable = (
                bool(message.active)
                and bool(message.valid)
                and len(message.path.poses) >= 2
                and math.isfinite(float(message.target_speed_kmh))
                and float(message.target_speed_kmh) > 0.05
            )
            if usable:
                self._approach_override_active = True
            normal_stop = bool(
                self._normal is not None
                and float(self._normal[0].target_speed_kmh) <= 0.05)
            if usable and not normal_stop:
                self.plan_pub.publish(message)
            return
        self._approach_override_active = False
        if selected == STATIC and bool(message.active) and bool(message.valid):
            if selected != before:
                self._publish_selection(message.reason or 'STATIC_SELECTED')
            # A's existing common stop authority has priority until a newer
            # valid A plan explicitly clears it. B motion must not overwrite
            # drive-disable, sensor, localization, goal or emergency stops.
            if not self._normal_common_stop:
                self.plan_pub.publish(message)
        elif before == STATIC and selected == NORMAL:
            # Never replay a cached A plan. Wait for A to observe the ownership
            # edge and publish a newly validated normal plan.
            self._awaiting_normal_after_handoff = True
            self._publish_selection(message.reason or 'STATIC_HANDOFF_COMPLETE')
        if selected != before:
            return

    def _poll(self):
        self.selector.poll(self._now_ns())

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
