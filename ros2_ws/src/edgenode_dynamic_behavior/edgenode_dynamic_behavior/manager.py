"""ABCD mux preserving the existing A/B selection contract."""
import json
import math
import time

import rclpy
from edgenode_behavior_msgs.msg import BehaviorPlan
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


NORMAL = 'phase_a_normal'
STATIC = 'phase_b_static'
DYNAMIC = 'phase_d_dynamic'


class ABCDBehaviorManager(Node):
    def __init__(self):
        super().__init__('abcd_behavior_manager')
        self.selected = NORMAL
        self.normal = None
        self.normal_common_stop = False
        self.static_approach = False
        self.static_motion_ready = False
        self.traffic_admission = None
        self.traffic_receipt_ns = None
        self.nonstatic_block_until_ns = 0
        self.static_since_ns = None
        self.awaiting_normal = False
        self.plan_pub = self.create_publisher(
            BehaviorPlan, '/behavior/selected_plan', 10)
        transient = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.compatibility_pub = self.create_publisher(
            String, '/behavior/selected_module', transient)
        self.actual_pub = self.create_publisher(
            String, '/behavior/selected_motion_module', transient)
        self.create_subscription(
            BehaviorPlan, '/behavior/normal/plan', self._normal, 10)
        self.create_subscription(
            BehaviorPlan, '/behavior/static/plan', self._static, 10)
        self.create_subscription(
            BehaviorPlan, '/behavior/dynamic/plan', self._dynamic, 10)
        self.create_subscription(
            String, '/dynamic_tracking/tracks', self._traffic, 1)
        self._publish_selection('STARTUP_NORMAL')

    def _traffic(self, message):
        """Admit B only after C proves every relevant lead is STATIC."""
        try:
            payload = json.loads(message.data)
            source_age = float(payload.get('source_age_s', math.inf))
            ego = payload['ego_source_pose'][0]
            yaw = float(ego[2])
            forward = (math.cos(yaw), math.sin(yaw))
            left = (-forward[1], forward[0])
            relevant = []
            for track in payload.get('tracks', ()):
                center = track['center_xy']
                dx = float(center[0]) - float(ego[0])
                dy = float(center[1]) - float(ego[1])
                ahead = dx*forward[0] + dy*forward[1]
                lateral = dx*left[0] + dy*left[1]
                if -5.0 <= ahead <= 60.0 and abs(lateral) <= 3.0:
                    relevant.append(str(track.get('motion', 'UNKNOWN')))
            now_ns = time.monotonic_ns()
            if any(motion != 'STATIC' for motion in relevant):
                self.nonstatic_block_until_ns = now_ns + 1_000_000_000
                self.static_since_ns = None
            elif relevant:
                if self.static_since_ns is None:
                    self.static_since_ns = now_ns
            else:
                self.static_since_ns = None
            self.traffic_admission = bool(
                payload.get('ready') is True and 0.0 <= source_age <= 0.6
                and relevant and all(motion == 'STATIC' for motion in relevant)
                and self.static_since_ns is not None
                and now_ns-self.static_since_ns >= 600_000_000)
            self.traffic_receipt_ns = now_ns
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            self.traffic_admission = False
            self.traffic_receipt_ns = time.monotonic_ns()

    def _static_admitted(self):
        return bool(
            self.traffic_admission is True
            and self.traffic_receipt_ns is not None
            and 0 <= time.monotonic_ns()-self.traffic_receipt_ns <= 600_000_000
            and time.monotonic_ns() >= self.nonstatic_block_until_ns)

    @staticmethod
    def _normal_usable(message):
        speed = float(message.target_speed_kmh)
        return (
            message.module_id == NORMAL and message.valid
            and message.header.frame_id.lstrip('/') == 'map'
            and message.path.header.frame_id.lstrip('/') == 'map'
            and math.isfinite(speed) and speed >= 0.0
            and math.isfinite(float(message.target_error))
            and not message.handoff_ready
            and (speed <= 0.05 or message.active and len(message.path.poses) >= 2)
            and (not message.common_stop or speed <= 0.05)
        )

    @staticmethod
    def _motion_usable(message, module):
        speed = float(message.target_speed_kmh)
        return (
            message.module_id == module and message.active and message.valid
            and not message.handoff_ready
            and message.header.frame_id.lstrip('/') == 'map'
            and message.path.header.frame_id.lstrip('/') == 'map'
            and len(message.path.poses) >= 2
            and math.isfinite(speed) and speed >= 0.0
            and math.isfinite(float(message.target_error))
        )

    def _normal(self, message):
        if not self._normal_usable(message):
            return
        self.normal = (message, time.monotonic_ns())
        self.normal_common_stop = bool(
            message.common_stop and message.target_speed_kmh <= 0.05)
        if self.selected != NORMAL:
            if self.normal_common_stop:
                self.plan_pub.publish(message)
            return
        if self.static_approach:
            if message.target_speed_kmh <= 0.05:
                self.plan_pub.publish(message)
            return
        if self.awaiting_normal:
            if message.common_stop:
                self.plan_pub.publish(message)
            elif message.active and message.target_speed_kmh > 0.05:
                self.awaiting_normal = False
                self.plan_pub.publish(message)
            return
        self.plan_pub.publish(message)

    def _static(self, message):
        approach = message.control_state == 'STATIC_CLASSIFICATION_APPROACH'
        if approach:
            usable = (
                self.selected == NORMAL and message.active and message.valid
                and len(message.path.poses) >= 2
                and math.isfinite(float(message.target_speed_kmh))
                and message.target_speed_kmh > 0.05)
            self.static_approach = usable
            if usable and not self.normal_common_stop:
                self.plan_pub.publish(message)
            return
        self.static_approach = False
        usable = self._motion_usable(message, STATIC)
        # An active B plan has already passed B's exact static-track and
        # collision checks.  Keep the independent traffic admission when A
        # owns motion, but do not repeat its dwell after D misclassifies the
        # same stationary lead and starts following it to a stop.
        if (
            usable and self.selected == NORMAL
            and not self._static_admitted()
        ):
            self.static_motion_ready = False
            return
        self.static_motion_ready = usable
        if self.selected in (NORMAL, DYNAMIC) and usable:
            self.selected = STATIC
            self.awaiting_normal = False
            self._publish_selection(message.reason or 'STATIC_SELECTED')
        if self.selected == STATIC and usable:
            if not self.normal_common_stop:
                self.plan_pub.publish(message)
            return
        if (
            self.selected == STATIC and message.module_id == STATIC
            and message.valid and not message.active and message.handoff_ready
        ):
            self.selected = NORMAL
            self.awaiting_normal = True
            self.static_motion_ready = False
            self._publish_selection(message.reason or 'STATIC_HANDOFF_COMPLETE')

    def _dynamic(self, message):
        usable = self._motion_usable(message, DYNAMIC)
        if (
            self.selected == NORMAL and usable
            and not self.static_approach and not self.static_motion_ready
        ):
            self.selected = DYNAMIC
            self._publish_selection(message.reason or 'DYNAMIC_SELECTED')
        if self.selected == DYNAMIC and usable:
            if not self.normal_common_stop:
                self.plan_pub.publish(message)
            return
        if (
            self.selected == DYNAMIC and message.module_id == DYNAMIC
            and message.valid and not message.active and message.handoff_ready
        ):
            self.selected = NORMAL
            self.awaiting_normal = True
            self._publish_selection(message.reason or 'DYNAMIC_HANDOFF_COMPLETE')

    def _publish_selection(self, reason):
        # The preserved A adapter recognizes phase_b_static as the existing
        # generic external-path flag.  Keep that compatibility signal during D
        # while exposing the truthful owner on the new dedicated topic/field.
        compatibility = STATIC if self.selected == DYNAMIC else self.selected
        payload = {
            'selected_module': compatibility,
            'actual_selected_module': self.selected,
            'reason': reason,
            'new_stop_logic': False,
            'speed_target_modified_by_manager': False,
        }
        self.compatibility_pub.publish(String(
            data=json.dumps(payload, separators=(',', ':'))))
        self.actual_pub.publish(String(data=json.dumps({
            'selected_module': self.selected,
            'reason': reason,
        }, separators=(',', ':'))))


def main(args=None):
    rclpy.init(args=args)
    node = ABCDBehaviorManager()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
