"""Route exactly one atomic behavior plan to the existing controller."""
from copy import copy
import json
import math
import time

import rclpy
from edgenode_behavior_msgs.msg import BehaviorPlan
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String

from edgenode_planning.school_zone_limit import SchoolZoneLimit
from edgenode_planning.speed_sign_limit import SpeedSignLimit
from .crosswalk_lidar_speed_limit import CrosswalkLidarSpeedLimit
from .pedestrian_speed_limit import PedestrianSpeedLimit
from .selection import (
    DYNAMIC, DynamicCandidate, ExclusiveSelector, NORMAL, STATIC,
    StaticCandidate)


class SignalCommand:
    """Transport a time-bounded decision. The planner owns all signal policy."""

    def __init__(self):
        self.stamp = self.expires = -1
        self.cap = 0.
        self.reason = 'SIGNAL_DECISION_MISSING'

    def observe(self, raw, now):
        try:
            msg = json.loads(raw)
            stamp, expires, cap = (msg['published_stamp_ns'], msg['valid_until_ns'],
                                   msg['cap_kmh'])
            if (msg['source'] != 'traffic_light' or msg['schema'] != 1
                    or type(stamp) is not int or type(expires) is not int
                    or type(msg['hold']) is not bool
                    or not self.stamp < stamp <= now <= expires
                    or expires - stamp > 750_000_000
                    or type(cap) not in (float, int) or not 0 <= cap <= 60):
                raise ValueError
            self.stamp, self.expires = stamp, expires
            self.cap = 0. if msg['hold'] else float(cap)
            self.reason = msg.get('reason')
            return True
        except (KeyError, ValueError, TypeError):
            self.cap = 0.
            self.reason = 'SIGNAL_DECISION_INVALID'
            return False

    def ceiling(self, now):
        if self.stamp <= now <= self.expires:
            return self.cap
        if self.stamp >= 0:
            self.reason = 'SIGNAL_DECISION_EXPIRED'
        return 0.


class BehaviorManagerNode(Node):
    """An exclusive mux, not a safety supervisor or motion planner."""

    def __init__(self):
        super().__init__('behavior_manager')
        self.declare_parameter('static_candidate_timeout_sec', 0.35)
        timeout = float(self.get_parameter('static_candidate_timeout_sec').value)
        if not 0.05 <= timeout <= 0.6:
            raise ValueError('static_candidate_timeout_sec must be in [0.05, 0.6]')
        self.selector = ExclusiveSelector(int(timeout * 1e9))

        self.declare_parameter('external_speed_cap_enabled', False)
        self.declare_parameter(
            'external_speed_cap_topic', '/construction/speed_cap')
        self.declare_parameter('external_speed_cap_source', 'construction')
        self.declare_parameter('external_speed_cap_timeout_sec', 0.75)
        self.declare_parameter('external_speed_cap_maximum_kmh', 30.0)
        self.speed_sign_limit = None
        if self.get_parameter('external_speed_cap_enabled').value:
            self.speed_sign_limit = SpeedSignLimit(
                self.get_parameter('external_speed_cap_source').value,
                self.get_parameter('external_speed_cap_timeout_sec').value,
                self.get_parameter('external_speed_cap_maximum_kmh').value)
            self.create_subscription(
                String, self.get_parameter('external_speed_cap_topic').value,
                self._observe_external_speed_cap, 1)

        self.declare_parameter('school_zone_enabled', False)
        self.declare_parameter('school_zone_state_topic', '/school_zone/state')
        self.school_zone_limit = None
        if self.get_parameter('school_zone_enabled').value:
            self.school_zone_limit = SchoolZoneLimit(30.0)
            self.create_subscription(
                String, self.get_parameter('school_zone_state_topic').value,
                self._observe_school_zone, 10)

        self.declare_parameter('pedestrian_enabled', False)
        self.declare_parameter(
            'pedestrian_speed_cap_topic', '/pedestrian/speed_cap')
        self.pedestrian_speed_limit = None
        if self.get_parameter('pedestrian_enabled').value:
            self.pedestrian_speed_limit = PedestrianSpeedLimit()
            self.create_subscription(
                String, self.get_parameter('pedestrian_speed_cap_topic').value,
                self._observe_pedestrian_speed_cap, 10)

        self.declare_parameter('crosswalk_lidar_enabled', False)
        self.declare_parameter(
            'crosswalk_lidar_speed_cap_topic',
            '/crosswalk_lidar/speed_cap')
        self.crosswalk_lidar_speed_limit = None
        if self.get_parameter('crosswalk_lidar_enabled').value:
            self.crosswalk_lidar_speed_limit = CrosswalkLidarSpeedLimit()
            self.create_subscription(
                String,
                self.get_parameter(
                    'crosswalk_lidar_speed_cap_topic').value,
                self._observe_crosswalk_lidar_speed_cap, 10)

        self.declare_parameter('traffic_light_enabled', False)
        self.declare_parameter(
            'traffic_light_speed_cap_topic', '/traffic_light/speed_cap')
        self.signal_command = None
        if self.get_parameter('traffic_light_enabled').value:
            self.signal_command = SignalCommand()
            self.create_subscription(
                String,
                self.get_parameter('traffic_light_speed_cap_topic').value,
                self._observe_traffic_light_speed_cap, 10)

        self.declare_parameter('dynamic_overtaking_enabled', False)
        self.dynamic_overtaking_enabled = bool(
            self.get_parameter('dynamic_overtaking_enabled').value)
        self.declare_parameter('diagnostics_enabled', False)
        self.diagnostics_pub = None
        if self.get_parameter('diagnostics_enabled').value:
            self.diagnostics_pub = self.create_publisher(
                String, '/behavior/diagnostics', 10)

        self.plan_pub = self.create_publisher(
            BehaviorPlan, '/behavior/selected_plan', 10)
        selection_qos = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.selection_pub = self.create_publisher(
            String, '/behavior/selected_module', selection_qos)
        self.motion_selection_pub = None
        if self.dynamic_overtaking_enabled:
            self.motion_selection_pub = self.create_publisher(
                String, '/behavior/selected_motion_module', selection_qos)

        self._normal = None
        self._normal_common_stop = False
        self._approach_override_active = False
        self._dynamic_approach_active = False
        self._awaiting_normal_after_handoff = False
        self.create_subscription(
            BehaviorPlan, '/behavior/normal/plan', self._normal_plan, 10)
        self.create_subscription(
            BehaviorPlan, '/behavior/static/plan', self._static_plan, 10)
        if self.dynamic_overtaking_enabled:
            self.create_subscription(
                BehaviorPlan, '/behavior/dynamic/plan',
                self._dynamic_plan, 10)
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
        if self.selector.selected in (STATIC, DYNAMIC):
            # Only A's common stops may override a maneuver's selected path.
            # A continues validating in the background until a safe handoff.
            if message.common_stop and message.target_speed_kmh <= 0.05:
                BehaviorManagerNode._publish_plan(self, message)
            return
        if (self._approach_override_active
                or getattr(self, '_dynamic_approach_active', False)):
            # Keep A selected so it refreshes and checks its normal path.
            # A's collision/common zero target keeps immediate authority;
            # only positive A output is replaced by B's lower approach cap.
            if message.target_speed_kmh <= 0.05:
                BehaviorManagerNode._publish_plan(self, message)
            return
        if self._awaiting_normal_after_handoff:
            if message.common_stop:
                BehaviorManagerNode._publish_plan(self, message)
            elif message.active and message.target_speed_kmh > 0.05:
                self._awaiting_normal_after_handoff = False
                BehaviorManagerNode._publish_plan(self, message)
            return
        BehaviorManagerNode._publish_plan(self, message)

    def _static_plan(self, message):
        signal = getattr(self, 'signal_command', None)
        if (signal is not None and self.selector.selected == NORMAL
                and signal.ceiling(self.get_clock().now().nanoseconds) == 0.):
            self._approach_override_active = self._dynamic_approach_active = False
            return
        crosswalk = getattr(self, 'crosswalk_lidar_speed_limit', None)
        if (crosswalk is not None
                and crosswalk.motion_blocked(
                    self.get_clock().now().nanoseconds)
                and self.selector.selected == NORMAL):
            self._approach_override_active = False
            return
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
                self.selector.selected == NORMAL
                and
                bool(message.active)
                and bool(message.valid)
                and len(message.path.poses) >= 2
                and math.isfinite(float(message.target_speed_kmh))
                and float(message.target_speed_kmh) > 0.05
            )
            if usable and not self._approach_override_active:
                self._approach_override_active = True
                self._dynamic_approach_active = False
                self._publish_selection('STATIC_CLASSIFICATION_PENDING')
            normal_stop = bool(
                self._normal is not None
                and float(self._normal[0].target_speed_kmh) <= 0.05)
            if usable and not normal_stop:
                BehaviorManagerNode._publish_plan(self, message)
            return
        was_approaching = self._approach_override_active
        self._approach_override_active = False
        if was_approaching and before == selected == NORMAL:
            self._publish_selection(message.reason or 'STATIC_CLASSIFICATION_CLEARED')
        if selected == STATIC and bool(message.active) and bool(message.valid):
            if selected != before:
                # D resets its UNKNOWN state as soon as B owns the path.
                # It will not send a separate release for that speed override.
                self._dynamic_approach_active = False
                self._publish_selection(message.reason or 'STATIC_SELECTED')
            # A's existing common stop authority has priority until a newer
            # valid A plan explicitly clears it. B motion must not overwrite
            # drive-disable, sensor, localization, goal or emergency stops.
            if not self._normal_common_stop:
                BehaviorManagerNode._publish_plan(self, message)
        elif before == STATIC and selected == NORMAL:
            # Never replay a cached A plan. Wait for A to observe the ownership
            # edge and publish a newly validated normal plan.
            self._awaiting_normal_after_handoff = True
            self._publish_selection(message.reason or 'STATIC_HANDOFF_COMPLETE')
        if selected != before:
            return

    def _dynamic_plan(self, message):
        if not self.dynamic_overtaking_enabled:
            return
        signal = getattr(self, 'signal_command', None)
        if (signal is not None and self.selector.selected == NORMAL
                and signal.ceiling(self.get_clock().now().nanoseconds) == 0.):
            self._approach_override_active = self._dynamic_approach_active = False
            return
        crosswalk = getattr(self, 'crosswalk_lidar_speed_limit', None)
        if (crosswalk is not None
                and crosswalk.motion_blocked(
                    self.get_clock().now().nanoseconds)
                and self.selector.selected == NORMAL):
            self._dynamic_approach_active = False
            return
        approach = message.control_state == 'D_UNKNOWN_WAIT'
        if approach:
            usable = (
                self.selector.selected == NORMAL
                and bool(message.active) and bool(message.valid)
                and len(message.path.poses) >= 2
                and math.isfinite(float(message.target_speed_kmh))
                and float(message.target_speed_kmh) >= 0.0)
            self._dynamic_approach_active = usable and not self._approach_override_active
            normal_stop = bool(
                self._normal is not None
                and float(self._normal[0].target_speed_kmh) <= 0.05)
            if usable and not normal_stop and not self._approach_override_active:
                BehaviorManagerNode._publish_plan(self, message)
            return
        self._dynamic_approach_active = False
        before = self.selector.selected
        if before == NORMAL and (self._approach_override_active
                                 or message.control_state != 'D_FOLLOW'
                                 or message.target_speed_kmh <= .05):
            # Honor a stop without changing the current path owner. Only a
            # confirmed follow can start D after B releases its approach.
            if (message.active and message.valid and
                    0.0 <= message.target_speed_kmh <= .05):
                self._dynamic_approach_active = True
                BehaviorManagerNode._publish_plan(self, message)
            return
        selected = self.selector.accept_dynamic(DynamicCandidate(
            active=bool(message.active), valid=bool(message.valid),
            path_point_count=len(message.path.poses),
            target_speed_kmh=float(message.target_speed_kmh),
            received_ns=self._now_ns(),
            handoff_ready=bool(message.handoff_ready)))
        if selected == DYNAMIC and bool(message.active) and bool(message.valid):
            if selected != before:
                self._publish_selection(message.reason or 'DYNAMIC_SELECTED')
            if not self._normal_common_stop:
                BehaviorManagerNode._publish_plan(self, message)
        elif before == DYNAMIC and selected == NORMAL:
            self._awaiting_normal_after_handoff = True
            self._publish_selection(
                message.reason or 'DYNAMIC_HANDOFF_COMPLETE')

    def _poll(self):
        self.selector.poll(self._now_ns())

    def _observe_external_speed_cap(self, message):
        if self.speed_sign_limit is not None:
            self.speed_sign_limit.observe(message.data, self.get_clock().now().nanoseconds)

    def _observe_school_zone(self, message):
        if self.school_zone_limit is not None:
            self.school_zone_limit.observe(
                message.data, self.get_clock().now().nanoseconds)

    def _observe_pedestrian_speed_cap(self, message):
        if self.pedestrian_speed_limit is not None:
            self.pedestrian_speed_limit.observe(
                message.data, self.get_clock().now().nanoseconds)

    def _observe_crosswalk_lidar_speed_cap(self, message):
        if self.crosswalk_lidar_speed_limit is not None:
            self.crosswalk_lidar_speed_limit.observe(
                message.data, self.get_clock().now().nanoseconds)

    def _observe_traffic_light_speed_cap(self, message):
        if self.signal_command is not None:
            self.signal_command.observe(
                message.data, self.get_clock().now().nanoseconds)

    def _publish_plan(self, message):
        processing_started = time.perf_counter()
        output = message
        now_ns = self.get_clock().now().nanoseconds
        signal = getattr(self, 'signal_command', None)
        if signal is not None:
            ceiling = signal.ceiling(now_ns)
            if ceiling < message.target_speed_kmh:
                output = copy(message)
                output.target_speed_kmh = ceiling
        speed_sign_limit = getattr(self, 'speed_sign_limit', None)
        if speed_sign_limit is not None:
            current = float(output.target_speed_kmh)
            limited = speed_sign_limit.limit(current, now_ns)
            if limited < current:
                if output is message:
                    output = copy(message)
                output.target_speed_kmh = limited
        school_zone_limit = getattr(self, 'school_zone_limit', None)
        if school_zone_limit is not None:
            current = float(output.target_speed_kmh)
            limited = school_zone_limit.limit(current, now_ns)
            if limited < current:
                if output is message:
                    output = copy(message)
                output.target_speed_kmh = limited
        pedestrian_speed_limit = getattr(
            self, 'pedestrian_speed_limit', None)
        if pedestrian_speed_limit is not None:
            current = float(output.target_speed_kmh)
            limited = pedestrian_speed_limit.limit(current, now_ns)
            if limited < current:
                if output is message:
                    output = copy(message)
                output.target_speed_kmh = limited
        crosswalk_lidar_speed_limit = getattr(
            self, 'crosswalk_lidar_speed_limit', None)
        if crosswalk_lidar_speed_limit is not None:
            current = float(output.target_speed_kmh)
            limited = crosswalk_lidar_speed_limit.limit(current, now_ns)
            if limited < current:
                if output is message:
                    output = copy(message)
                output.target_speed_kmh = limited
        self.plan_pub.publish(output)
        diagnostics_pub = getattr(self, 'diagnostics_pub', None)
        if diagnostics_pub is not None:
            diagnostics_pub.publish(String(data=json.dumps({
                'processing_ms': (time.perf_counter()-processing_started)*1000.,
                'selected_module': output.module_id,
                'signal_reason': signal.reason if signal is not None else None,
                'input_target_speed_kmh': float(message.target_speed_kmh),
                'output_target_speed_kmh': float(output.target_speed_kmh),
            }, separators=(',', ':'))))

    def _publish_selection(self, reason):
        actual = self.selector.selected
        compatibility = STATIC if actual == DYNAMIC else actual
        self.selection_pub.publish(String(data=json.dumps({
            'selected_module': compatibility,
            'actual_selected_module': actual,
            'reason': reason,
            'new_stop_logic': False,
            'speed_target_modified_by_manager': False,
        }, separators=(',', ':'))))
        if self.motion_selection_pub is not None:
            self.motion_selection_pub.publish(String(data=json.dumps({
                'selected_module': actual,
                'static_approach': self._approach_override_active,
                'reason': reason,
            }, separators=(',', ':'))))


def main(args=None):
    rclpy.init(args=args)
    node = BehaviorManagerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
