import math
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Float32, String
from nav_msgs.msg import Odometry, Path
from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus

from edgenode_control.dynamic_lookahead import calculate_lookahead_distance
from edgenode_control.pure_pursuit import PurePursuit
from edgenode_control.tracking_speed_guard import TrackingSpeedGuard, tracking_errors
from edgenode_control.steering_command import to_morai_front_steer


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class PID:
    def __init__(self, kp: float, ki: float, kd: float, integral_limit: float):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = abs(integral_limit)
        self.integral = 0.0
        self.prev_error = None
        self.output_limits = (-0.8, 0.6)

    def reset(self):
        self.integral = 0.0
        self.prev_error = None

    def update(self, error: float, dt: float) -> float:
        if dt <= 1e-6:
            dt = 1e-3

        candidate = clamp(self.integral + error * dt, -self.integral_limit, self.integral_limit)
        derivative = 0.0 if self.prev_error is None else (error-self.prev_error)/dt
        low, high = self.output_limits
        trial = self.kp*error + self.ki*candidate + self.kd*derivative
        # Conditional integration: saturation cannot accumulate more windup.
        if not ((trial > high and error > 0) or (trial < low and error < 0)):
            self.integral = candidate
        self.prev_error = error
        return self.kp*error + self.ki*self.integral + self.kd*derivative



class ControlNode(Node):
    """
    Pure Pursuit steering and PID throttle/brake for MORAI 2020 Hyundai Sonata.

    longl_cmd_type = 1 -> throttle/brake mode.
    front_steer is normalized [-1, 1] for MoraiCmdController in 26.R1.
    rear_steer stays at 0 for the Sonata baseline.
    """

    def __init__(self):
        super().__init__('control_node')

        for name, default in [
            ('target_error_topic', '/planning/target_error'),
            ('target_speed_topic', '/planning/target_speed'),
            ('local_path_topic', '/planning/local_path'),
            ('localization_topic', '/localization/odometry'),
            ('ego_status_topic', '/ego_vehicle_status'),
            ('gps_speed_topic', '/localization/gps_speed'),
            ('gps_odometry_topic', '/localization/gps_odometry'),
            ('speed_source', 'auto'),
            ('ctrl_cmd_topic', '/ctrl_cmd'),
        ]:
            self.declare_parameter(name, default)

        for name, default in [
            ('control_rate_hz', 30.0),
            ('command_timeout_sec', 0.6),
            ('status_timeout_sec', 0.6),
            ('local_path_timeout_sec', 0.6),
            ('localization_timeout_sec', 0.6),
            ('wheelbase_m', 2.84),
            ('max_wheel_angle_rad', 0.610865),
            ('lookahead_distance_m', 2.5),
            ('lookahead_max_m', 10.0),
            ('lookahead_preview_time_sec', 0.45),
            ('steering_sign', -1.0),
            ('max_front_steer_normalized', 0.70),
            ('speed_kp', 0.14),
            ('speed_ki', 0.015),
            ('speed_kd', 0.02),
            ('speed_integral_limit', 12.0),
            ('max_accel_cmd', 0.60),
            ('max_brake_cmd', 0.80),
            ('tracking_cte_soft_m', .3),
            ('tracking_cte_stop_m', 1.5),
            ('tracking_cte_release_m', .2),
            ('tracking_heading_soft_deg', 8.),
            ('tracking_heading_stop_deg', 35.),
            ('tracking_heading_release_deg', 5.),
            ('tracking_saturation_on_ratio', 1.0),
            ('tracking_saturation_off_ratio', .85),
            ('tracking_saturation_factor', .8),
            ('tracking_confirm_sec', .25),
            ('tracking_release_sec', .75),
            ('tracking_recovery_accel_mps2', .8),
            ('tracking_timeout_sec', .6),
        ]:
            self.declare_parameter(name, default)

        # Legacy configs supply the minimum at startup; an explicit new minimum
        # takes precedence. The legacy parameter no longer fixes the lookahead.
        self.declare_parameter(
            'lookahead_min_m', self.get_parameter('lookahead_distance_m').value)

        self.target_error = 0.0
        self.target_speed_kmh = 0.0
        self.planning_target_speed_kmh = 0.0
        self.current_speed_kmh = 0.0
        self.local_path_points = []
        self.latest_pose = None
        # None means never received; a receive time of zero is valid in ROS time.
        self.target_speed_stamp_ns = None
        self.local_path_stamp_ns = None
        self.localization_stamp_ns = None
        self.status_stamp_ns = None
        self.ego_speed_kmh = 0.
        self.ego_source_stamp_ns = None
        self.ego_received_monotonic = None
        self.gps_speed_kmh = None
        self.gps_speed_stamp_ns = None
        self.gps_received_monotonic = None
        self.gps_odometry_stamp_ns = None
        self.gps_odometry_received_ns = None
        self.gps_odometry_monotonic = None
        self.active_speed_source = None
        self.feedback_reason = 'SPEED_MISSING'
        self.last_pid_target = None
        self.last_control_ns = self.get_clock().now().nanoseconds

        self.tracking_speed_guard = TrackingSpeedGuard(**{
            k: self.get_parameter('tracking_'+k).value for k in (
                'cte_soft_m','cte_stop_m','cte_release_m','heading_soft_deg','heading_stop_deg',
                'heading_release_deg','saturation_on_ratio','saturation_off_ratio','saturation_factor',
                'confirm_sec','release_sec','recovery_accel_mps2','timeout_sec')})
        self.last_tracking_diagnostics = None
        self.control_target_speed_kmh = 0.
        self.pure_pursuit = PurePursuit(
            wheelbase_m=self.get_parameter('wheelbase_m').value,
            max_wheel_angle_rad=self.get_parameter('max_wheel_angle_rad').value,
        )
        self.speed_pid = PID(
            float(self.get_parameter('speed_kp').value),
            float(self.get_parameter('speed_ki').value),
            float(self.get_parameter('speed_kd').value),
            float(self.get_parameter('speed_integral_limit').value),
        )

        self.create_subscription(
            Float32, self.get_parameter('target_error_topic').value,
            self.target_error_cb, 10)
        self.create_subscription(
            Float32, self.get_parameter('target_speed_topic').value,
            self.target_speed_cb, 10)
        self.create_subscription(
            EgoVehicleStatus, self.get_parameter('ego_status_topic').value,
            self.status_cb, qos_profile_sensor_data)
        self.create_subscription(Float32, self.get_parameter('gps_speed_topic').value,
                                 self.gps_speed_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.get_parameter('gps_odometry_topic').value,
                                 self.gps_odometry_cb, qos_profile_sensor_data)
        self.create_subscription(
            Path, self.get_parameter('local_path_topic').value,
            self.local_path_cb, 10)
        self.create_subscription(
            Odometry, self.get_parameter('localization_topic').value,
            self.localization_cb, 10)

        self.ctrl_pub = self.create_publisher(
            CtrlCmd, self.get_parameter('ctrl_cmd_topic').value, 10)

        self.path_error_pub = self.create_publisher(
            Float32, '/control/path_error', 10)

        self.target_left_pub = self.create_publisher(
            Float32, '/control/target_left', 10)

        self.target_forward_pub = self.create_publisher(
            Float32, '/control/target_forward', 10)

        self.pure_pursuit_steering_pub = self.create_publisher(
            Float32, '/control/pure_pursuit_steering', 10)

        self.lookahead_distance_pub = self.create_publisher(
            Float32, '/control/lookahead_distance', 10)

        self.speed_diagnostics_pub = self.create_publisher(String, '/control/speed_diagnostics', 10)

        rate = max(1.0, float(self.get_parameter('control_rate_hz').value))
        self.create_timer(1.0 / rate, self.control_loop)

        self.get_logger().info(
            'Control ready: Pure Pursuit steering + PID throttle/brake, '
            'CtrlCmd longl_cmd_type=1')

    def now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def target_error_cb(self, msg: Float32):
        # Compatibility/debug only: this input never refreshes a watchdog.
        self.target_error = float(msg.data)

    def target_speed_cb(self, msg: Float32):
        speed = float(msg.data)
        self.target_speed_kmh = max(0.0, speed) if math.isfinite(speed) else speed
        self.planning_target_speed_kmh = self.target_speed_kmh
        self.target_speed_stamp_ns = self.now_ns()

    def local_path_cb(self, msg: Path):
        self.local_path_points = [
            [pose.pose.position.x, pose.pose.position.y, pose.pose.position.z]
            for pose in msg.poses
        ]
        self.local_path_stamp_ns = self.now_ns()

    def localization_cb(self, msg: Odometry):
        position = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.localization_stamp_ns = self.now_ns()
        if not all(math.isfinite(value) for value in
                   (position.x, position.y, q.x, q.y, q.z, q.w)):
            self.latest_pose = None
            return
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        self.latest_pose = (position.x, position.y, yaw)

    @staticmethod
    def source_stamp(msg):
        return msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec

    def status_cb(self, msg: EgoVehicleStatus):
        self.ego_speed_kmh = math.hypot(msg.velocity.x, msg.velocity.y, msg.velocity.z)*3.6
        self.current_speed_kmh = self.ego_speed_kmh
        self.status_stamp_ns = self.now_ns()
        self.ego_source_stamp_ns = self.source_stamp(msg) or None
        self.ego_received_monotonic = time.monotonic()

    def gps_speed_cb(self, msg):
        value = float(msg.data)
        self.gps_speed_kmh = value*3.6 if math.isfinite(value) and value >= 0 else None
        self.gps_speed_stamp_ns = self.now_ns()
        self.gps_received_monotonic = time.monotonic()

    def gps_odometry_cb(self, msg):
        # GPS-only odometry twist is deliberately unused: it is a default zero.
        self.gps_odometry_stamp_ns = self.source_stamp(msg) or None
        self.gps_odometry_received_ns = self.now_ns()
        self.gps_odometry_monotonic = time.monotonic()

    def select_speed_feedback(self, now):
        timeout = float(self.get_parameter('status_timeout_sec').value)
        mode = self.get_parameter('speed_source').value
        old_source = self.active_speed_source
        def fresh(received, source=None, monotonic_received=None):
            return (math.isfinite(timeout) and timeout >= 0 and received is not None
                    and 0 <= (now-received)/1e9 <= timeout
                    and (source is None or 0 <= (now-source)/1e9 <= timeout)
                    and monotonic_received is not None
                    and 0 <= time.monotonic()-monotonic_received <= timeout)
        ego_ok = (math.isfinite(self.ego_speed_kmh) and self.ego_speed_kmh >= 0
                  and fresh(self.status_stamp_ns, self.ego_source_stamp_ns, self.ego_received_monotonic))
        gps_ok = (self.gps_speed_kmh is not None
                  and fresh(self.gps_speed_stamp_ns, monotonic_received=self.gps_received_monotonic)
                  and fresh(self.gps_odometry_received_ns, self.gps_odometry_stamp_ns, self.gps_odometry_monotonic)
                  and abs(self.gps_speed_stamp_ns-self.gps_odometry_received_ns)/1e9 <= timeout)
        if mode in ('auto', 'ego') and ego_ok:
            self.current_speed_kmh, source = self.ego_speed_kmh, 'ego'
        elif mode in ('auto', 'gps') and gps_ok:
            self.current_speed_kmh, source = self.gps_speed_kmh, 'gps'
        else:
            self.active_speed_source = None
            self.feedback_reason = 'SPEED_SOURCE_INVALID' if mode not in ('auto','ego','gps') else 'SPEED_MISSING_STALE_OR_INVALID'
            return False
        self.active_speed_source = source
        self.feedback_reason = 'FRESH_'+source.upper()
        if source != old_source:
            self.speed_pid.reset()
        return True

    def publish_speed_diagnostics(self, accel, brake, reason, pedal=None):
        def finite(value):
            return value if isinstance(value,(int,float)) and math.isfinite(value) else None
        self.speed_diagnostics_pub.publish(String(data=json.dumps(dict(
            stamp_ns=self.now_ns(), speed_source=self.active_speed_source,
            feedback_status=self.feedback_reason, current_speed_kmh=finite(self.current_speed_kmh),
            planning_target_speed_kmh=finite(self.planning_target_speed_kmh),
            requested_controller_target_speed_kmh=finite(self.target_speed_kmh),
            controller_target_speed_kmh=finite(self.control_target_speed_kmh),
            tracking_guard=self.last_tracking_diagnostics,
            speed_error_kmh=finite(self.control_target_speed_kmh-self.current_speed_kmh),
            pid_pedal=finite(pedal), integral=finite(self.speed_pid.integral),
            accel=accel, brake=brake, reason=reason,
            ego_source_stamp_available=self.ego_source_stamp_ns is not None,
            gps_source_stamp_available=self.gps_odometry_stamp_ns is not None), allow_nan=False)))

    def control_loop(self):
        now = self.now_ns()
        dt = (now - self.last_control_ns) / 1e9
        self.last_control_ns = now

        # Corruption of a valid cached measurement must fail closed instead of
        # being silently repaired by selecting the same source again.
        if ((not math.isfinite(self.current_speed_kmh) or self.current_speed_kmh < 0)
                and math.isfinite(self.ego_speed_kmh) and self.ego_speed_kmh >= 0):
            self.publish_safe_stop()
            self.speed_pid.reset()
            return
        if not self.select_speed_feedback(now):
            self.publish_safe_stop(self.feedback_reason)
            self.speed_pid.reset()
            return

        watchdogs = (
            (self.target_speed_stamp_ns, 'command_timeout_sec'),
            (self.local_path_stamp_ns, 'local_path_timeout_sec'),
            (self.localization_stamp_ns, 'localization_timeout_sec'),
        )
        for stamp, timeout_parameter in watchdogs:
            timeout = float(self.get_parameter(timeout_parameter).value)
            age = (now - stamp) / 1e9 if stamp is not None else math.inf
            if not math.isfinite(timeout) or timeout < 0 or not 0 <= age <= timeout:
                self.publish_safe_stop('STALE_'+timeout_parameter.upper())
                self.speed_pid.reset()
                return

        if (self.latest_pose is None or len(self.local_path_points) < 2
                or not math.isfinite(self.target_speed_kmh)
                or not math.isfinite(self.current_speed_kmh)):
            self.publish_safe_stop()
            self.speed_pid.reset()
            return

        lookahead_distance_m = calculate_lookahead_distance(
            self.current_speed_kmh,
            lookahead_min_m=self.get_parameter('lookahead_min_m').value,
            lookahead_max_m=self.get_parameter('lookahead_max_m').value,
            lookahead_preview_time_sec=self.get_parameter('lookahead_preview_time_sec').value,
        )
        if lookahead_distance_m is None:
            self.publish_safe_stop()
            self.speed_pid.reset()
            return

        # Pure Pursuit is LEFT-positive; MORAI sign conversion happens here.
        result = self.pure_pursuit.compute(
            self.local_path_points, *self.latest_pose,
            lookahead_distance_m=lookahead_distance_m,
        )
        if result is None:
            self.publish_safe_stop()
            self.speed_pid.reset()
            return
        # Record the arc lookahead passed to Pure Pursuit, not target XY range.
        lookahead_msg = Float32()
        lookahead_msg.data = float(lookahead_distance_m)
        self.lookahead_distance_pub.publish(lookahead_msg)

        path_error_msg = Float32()
        path_error_msg.data = float(result['nearest_distance_m'])
        self.path_error_pub.publish(path_error_msg)

        target_left_msg = Float32()
        target_left_msg.data = float(result['target_left_m'])
        self.target_left_pub.publish(target_left_msg)

        target_forward_msg = Float32()
        target_forward_msg.data = float(result['target_forward_m'])
        self.target_forward_pub.publish(target_forward_msg)

        steering_msg = Float32()
        steering_msg.data = float(result['steering_normalized'])
        self.pure_pursuit_steering_pub.publish(steering_msg)
        front_steer = to_morai_front_steer(
            result['steering_normalized'],
            steering_sign=self.get_parameter('steering_sign').value,
            max_front_steer_normalized=self.get_parameter('max_front_steer_normalized').value,
        )
        if front_steer is None:
            self.publish_safe_stop()
            self.speed_pid.reset()
            return

        errors = tracking_errors(self.local_path_points, self.latest_pose, result['nearest_segment_index'])
        steering_limit = float(self.get_parameter('max_front_steer_normalized').value)
        if errors is None or not math.isfinite(steering_limit) or steering_limit <= 0:
            self.publish_safe_stop('TRACKING_INPUT_INVALID')
            self.speed_pid.reset()
            return
        self.last_tracking_diagnostics = self.tracking_speed_guard.limit(
            self.target_speed_kmh, errors['cte_m'], errors['heading_error_deg'],
            abs(result['steering_normalized'])/steering_limit, now/1e9)
        effective_target = self.last_tracking_diagnostics['target_speed_kmh']
        self.control_target_speed_kmh = effective_target

        # Explicit stop clears PID history and overrides path-tracking steering.
        reason = 'TARGET_TRACKING'
        pedal = None
        if effective_target <= 0.05:
            reason = ('TARGET_STOP' if self.target_speed_kmh <= .05 else self.last_tracking_diagnostics['reason'])
            self.speed_pid.reset()
            accel = 0.0
            brake = 0.65
            front_steer = 0.0
        else:
            max_accel = float(self.get_parameter('max_accel_cmd').value)
            max_brake = float(self.get_parameter('max_brake_cmd').value)
            if (not all(math.isfinite(v) and 0 <= v <= 1 for v in (max_accel, max_brake))
                    or not all(math.isfinite(v) and v >= 0 for v in
                               (self.speed_pid.kp, self.speed_pid.ki, self.speed_pid.kd))):
                self.publish_safe_stop()
                self.speed_pid.reset()
                return
            if self.last_pid_target is not None and effective_target < self.last_pid_target-1e-6:
                self.speed_pid.reset()  # target drop cannot carry acceleration windup
            speed_error = effective_target-self.current_speed_kmh
            self.speed_pid.output_limits = (-max_brake, max_accel)
            if speed_error < 0 and self.speed_pid.integral > 0:
                self.speed_pid.integral = 0.
            pedal = self.speed_pid.update(speed_error, dt)
            if speed_error < 0:
                # Derivative recovery must never produce throttle while overspeed.
                pedal = min(pedal, self.speed_pid.kp*speed_error)
                reason = 'OVERSPEED_BRAKING'
            accel = clamp(pedal, 0.0, max_accel)
            brake = clamp(-pedal, 0.0, max_brake)
        self.last_pid_target = effective_target

        cmd = CtrlCmd()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.longl_cmd_type = 1
        cmd.accel = float(accel)
        cmd.brake = float(brake)
        cmd.front_steer = float(front_steer)
        cmd.rear_steer = 0.0
        cmd.velocity = 0.0
        cmd.acceleration = 0.0
        self.ctrl_pub.publish(cmd)
        self.publish_speed_diagnostics(accel, brake, reason, pedal)

    def publish_safe_stop(self, reason='WATCHDOG_OR_INVALID_INPUT'):
        self.last_pid_target = None
        self.control_target_speed_kmh = 0.
        self.last_tracking_diagnostics = None
        cmd = CtrlCmd()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.longl_cmd_type = 1
        cmd.accel = 0.0
        cmd.brake = 0.8
        cmd.front_steer = 0.0
        cmd.rear_steer = 0.0
        cmd.velocity = 0.0
        cmd.acceleration = 0.0
        self.ctrl_pub.publish(cmd)
        self.publish_speed_diagnostics(0., .8, reason)


def main(args=None):
    rclpy.init(args=args)
    node = ControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_safe_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
