import json
import math

import rclpy
from rclpy.node import Node

from edgenode_behavior_msgs.msg import BehaviorPlan
from std_msgs.msg import Float32, String
from nav_msgs.msg import Odometry, Path
from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus

from edgenode_control.dynamic_lookahead import path_lookahead_distance
from edgenode_control.pure_pursuit import PurePursuit
from edgenode_control.steering_command import to_morai_front_steer, limit_steering_change


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def directionally_consistent_pedal(pedal: float,speed_error_kmh: float,
                                   deadband_kmh: float):
    """Let D damp a pedal demand, but never reverse its physical direction."""
    if (not all(math.isfinite(value) for value in
            (pedal,speed_error_kmh,deadband_kmh)) or deadband_kmh<0.):
        return None
    if abs(speed_error_kmh)<=deadband_kmh:return 0.
    return max(0.,pedal) if speed_error_kmh>0. else min(0.,pedal)


class BrakeHysteresis:
    """Keep a planned deceleration demand continuous across D-term damping.

    The planner may lower a valid target at 10 Hz while MORAI reports speed at
    the same rate.  Measurement-D can momentarily cancel the brake between
    those updates.  This state is keyed to speed error, not elapsed time: a
    stronger PID brake is never delayed, and a real underspeed releases it.
    """

    def __init__(self):
        self.active = False

    def reset(self):
        self.active = False

    def apply(self, requested_brake: float, speed_error_kmh: float,
              target_decreasing: bool, entry_error_kmh: float,
              release_error_kmh: float, hard_release_error_kmh: float,
              minimum_brake: float):
        values = (requested_brake, speed_error_kmh, entry_error_kmh,
                  release_error_kmh, hard_release_error_kmh, minimum_brake)
        if (not all(isinstance(value, (int, float))
                    and not isinstance(value, bool) and math.isfinite(value)
                    for value in values)
                or type(target_decreasing) is not bool
                or requested_brake < 0.0
                or entry_error_kmh < 0.0
                or release_error_kmh < 0.0
                or hard_release_error_kmh < release_error_kmh
                or minimum_brake < 0.0):
            return None

        active = self.active
        if active and (speed_error_kmh >= hard_release_error_kmh
                or (not target_decreasing
                    and speed_error_kmh >= release_error_kmh)):
            active = False
        if (not active and speed_error_kmh < -entry_error_kmh
                and requested_brake > 0.0):
            active = True
        self.active = active
        return max(requested_brake, minimum_brake) if active else requested_brake


class PID:
    def __init__(self, kp: float, ki: float, kd: float, integral_limit: float):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = abs(integral_limit)
        self.integral = 0.0
        self.prev_error = None
        self.prev_measurement = None
        self.prev_measurement_stamp_ns = None
        self.measurement_derivative = 0.0
        self.raw_derivative = 0.0
        self.filtered_derivative = 0.0

    def reset(self):
        self.integral = 0.0
        self.prev_error = None
        self.prev_measurement = None
        self.prev_measurement_stamp_ns = None
        self.measurement_derivative = 0.0
        self.raw_derivative = 0.0
        self.filtered_derivative = 0.0

    def update(self, error: float, dt: float, output_limits=None,
               measurement=None,measurement_stamp_ns=None,
               derivative_scale=1.,
               derivative_filter_time_constant_sec=0.) -> float:
        if dt <= 1e-6:
            dt = 1e-3
        tau=derivative_filter_time_constant_sec
        if (not all(isinstance(value,(int,float)) and
                not isinstance(value,bool) and math.isfinite(value)
                for value in (derivative_scale,tau)) or
                not 0.<=derivative_scale<=1. or not 0.<=tau<=2.):
            return math.nan

        proposed=clamp(self.integral+error*dt,-self.integral_limit,self.integral_limit)

        raw_derivative = 0.0
        derivative_interval = dt
        derivative_updated = False
        if measurement is None:
            if self.prev_error is not None:
                raw_derivative = (error - self.prev_error) / dt
            derivative_updated = True
        else:
            # Differentiate the measured speed, not the setpoint error.  The
            # safety planner can legitimately lower its target in one update;
            # differentiating that step produced a full brake/accelerator
            # reversal even while measured speed was continuous.  Explicit
            # zero-speed safety commands still bypass the PID below.
            if measurement_stamp_ns is None:
                if self.prev_measurement is not None:
                    raw_derivative = -(measurement - self.prev_measurement) / dt
                self.prev_measurement = measurement
                derivative_updated = True
            elif (type(measurement_stamp_ns) is not int or
                    measurement_stamp_ns<0):
                return math.nan
            elif self.prev_measurement_stamp_ns is None:
                self.prev_measurement=measurement
                self.prev_measurement_stamp_ns=measurement_stamp_ns
                self.measurement_derivative=0.
                self.raw_derivative=0.
                self.filtered_derivative=0.
            elif measurement_stamp_ns>self.prev_measurement_stamp_ns:
                derivative_interval=(measurement_stamp_ns-
                    self.prev_measurement_stamp_ns)/1e9
                raw_derivative=-(measurement-
                    self.prev_measurement)/derivative_interval
                self.prev_measurement=measurement
                self.prev_measurement_stamp_ns=measurement_stamp_ns
                derivative_updated=True
            elif measurement_stamp_ns<self.prev_measurement_stamp_ns:
                # Relocation/source-clock reset starts a new derivative epoch.
                self.prev_measurement=measurement
                self.prev_measurement_stamp_ns=measurement_stamp_ns
                self.measurement_derivative=0.
                self.raw_derivative=0.
                self.filtered_derivative=0.
        if derivative_updated:
            self.measurement_derivative=raw_derivative
            self.raw_derivative=raw_derivative
            alpha=1. if tau==0. else derivative_interval/(tau+derivative_interval)
            self.filtered_derivative+=alpha*(raw_derivative-self.filtered_derivative)
        self.prev_error = error
        derivative=self.filtered_derivative*derivative_scale
        output=self.kp*error+self.ki*proposed+self.kd*derivative
        if output_limits is not None:
            low,high=output_limits
            if not all(math.isfinite(v) for v in (low,high)) or low>=high:return math.nan
            # Saturated pedals cannot deliver the excess demand. Do not store
            # that excess as an integral that later drives speed overshoot.
            if (output>high and error>0) or (output<low and error<0):
                return self.kp*error+self.ki*self.integral+self.kd*derivative
        self.integral=proposed
        return output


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
            ('ctrl_cmd_topic', '/ctrl_cmd'),
            ('behavior_plan_topic', ''),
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
            ('lookahead_heading_budget_rad', 0.4),
            ('steering_sign', -1.0),
            ('max_front_steer_normalized', 0.70),
            ('steering_slew_limit_radps', 0.0),
            ('speed_kp', 0.14),
            ('speed_ki', 0.015),
            ('speed_kd', 0.02),
            ('speed_integral_limit', 12.0),
            ('speed_error_deadband_kmh', 0.5),
            ('speed_derivative_filter_time_constant_sec', 0.0),
            ('speed_brake_hysteresis_min_cmd', 0.07),
            ('speed_brake_hysteresis_release_error_kmh', 0.5),
            ('speed_brake_hysteresis_hard_release_error_kmh', 2.0),
            ('speed_target_decrease_epsilon_kmh', 0.01),
            ('max_accel_cmd', 0.60),
            ('max_brake_cmd', 0.80),
            # Disabled unless a launch opts in.  At a nonzero crawl target,
            # full-size derivative kicks and full pedals can form a stop/go
            # limit cycle on MORAI's 10 Hz speed samples.  Explicit zero and
            # high-speed deceleration retain the original immediate braking.
            ('low_speed_control_threshold_kmh', 0.0),
            ('low_speed_current_margin_kmh', 2.0),
            ('low_speed_max_accel_cmd', 0.60),
            ('low_speed_max_brake_cmd', 0.80),
            ('low_speed_derivative_scale', 1.0),
        ]:
            self.declare_parameter(name, default)
        self.declare_parameter('speed_brake_hysteresis_enabled', False)

        # Legacy configs supply the minimum at startup; an explicit new minimum
        # takes precedence. The legacy parameter no longer fixes the lookahead.
        self.declare_parameter(
            'lookahead_min_m', self.get_parameter('lookahead_distance_m').value)
        self.declare_parameter('normal_lookahead_min_m', self.get_parameter('lookahead_min_m').value)
        self.declare_parameter('normal_lookahead_heading_budget_rad',
                               self.get_parameter('lookahead_heading_budget_rad').value)
        self.declare_parameter('normal_lookahead_error_reference_m',0.)
        self.declare_parameter('normal_prediction_time_sec',0.)
        self.declare_parameter('normal_max_front_steer_normalized',
                               self.get_parameter('max_front_steer_normalized').value)
        self.declare_parameter('normal_steering_slew_limit_radps',
                               self.get_parameter('steering_slew_limit_radps').value)
        self._avoidance_state = ''
        self._avoidance_state_stamp_ns = None
        self._behavior_plan_topic = str(
            self.get_parameter('behavior_plan_topic').value).strip()
        if not self._behavior_plan_topic:
            self.create_subscription(
                String, '/planning/avoidance_state', self.avoidance_state_cb, 10)

        self.target_error = 0.0
        self.target_speed_kmh = 0.0
        self._previous_target_speed_kmh = None
        self._target_decreasing = False
        self.current_speed_kmh = 0.0
        self.actual_accel = 0.0
        self.actual_brake = 0.0
        self.actual_front_steer_deg = 0.0
        self.actual_yaw_rate_radps = 0.0
        self.actual_position_x = 0.0
        self.actual_position_y = 0.0
        self.actual_heading_deg = 0.0
        self.actual_cross_track_error_m = 0.0
        self.measured_curvature = 0.
        self.local_path_points = []
        self.latest_pose = None
        self._last_front_steer = 0.
        # None means never received; a receive time of zero is valid in ROS time.
        self.target_speed_stamp_ns = None
        self.local_path_stamp_ns = None
        self.localization_stamp_ns = None
        self.status_stamp_ns = None
        self.speed_measurement_stamp_ns = None
        self._behavior_source_stamp_ns = None
        self._behavior_reason = ''
        self._behavior_active = False
        self._behavior_valid = False
        self._behavior_common_stop = False
        self._behavior_module_id = ''
        self._behavior_generation = 0
        self.last_control_ns = self.get_clock().now().nanoseconds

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
        self.brake_hysteresis = BrakeHysteresis()

        if self._behavior_plan_topic:
            self.create_subscription(
                BehaviorPlan, self._behavior_plan_topic,
                self.behavior_plan_cb, 10)
        else:
            self.create_subscription(
                Float32, self.get_parameter('target_error_topic').value,
                self.target_error_cb, 10)
            self.create_subscription(
                Float32, self.get_parameter('target_speed_topic').value,
                self.target_speed_cb, 10)
            self.create_subscription(
                Path, self.get_parameter('local_path_topic').value,
                self.local_path_cb, 10)
        self.create_subscription(
            EgoVehicleStatus, self.get_parameter('ego_status_topic').value,
            self.status_cb, 10)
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

        # Diagnostic-only publisher.  It is emitted after CtrlCmd so observing it
        # cannot delay the command it describes.  No control state or threshold
        # is changed by this trace.
        self.longitudinal_diagnostics_pub = self.create_publisher(
            String, '/control/longitudinal_diagnostics', 10)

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

    def avoidance_state_cb(self, msg: String):
        self._avoidance_state = msg.data
        self._avoidance_state_stamp_ns = self.now_ns()

    def _update_target_speed(self, speed, now):
        speed = max(0.0, speed) if math.isfinite(speed) else speed
        epsilon = self.get_parameter('speed_target_decrease_epsilon_kmh').value
        valid_epsilon = (isinstance(epsilon, (int, float))
            and not isinstance(epsilon, bool) and math.isfinite(epsilon)
            and epsilon >= 0.0)
        self._target_decreasing = bool(valid_epsilon
            and math.isfinite(speed)
            and self._previous_target_speed_kmh is not None
            and math.isfinite(self._previous_target_speed_kmh)
            and speed < self._previous_target_speed_kmh - float(epsilon))
        self._previous_target_speed_kmh = speed if math.isfinite(speed) else None
        self.target_speed_kmh = speed
        self.target_speed_stamp_ns = now

    def target_speed_cb(self, msg: Float32):
        self._update_target_speed(float(msg.data), self.now_ns())

    def behavior_plan_cb(self, msg: BehaviorPlan):
        """Apply path, speed and behavior state from one DDS sample."""
        speed = float(msg.target_speed_kmh)
        error = float(msg.target_error)
        points = [
            [pose.pose.position.x, pose.pose.position.y, pose.pose.position.z]
            for pose in msg.path.poses
        ]
        structurally_valid = (
            bool(msg.valid)
            and bool(msg.module_id)
            and msg.header.frame_id.lstrip('/') == 'map'
            and msg.path.header.frame_id.lstrip('/') == 'map'
            and math.isfinite(speed) and speed >= 0.0
            and math.isfinite(error)
            and all(math.isfinite(value) for point in points for value in point)
            and not bool(msg.handoff_ready)
            and (speed <= 0.05 or bool(msg.active) and len(points) >= 2)
            and (not bool(msg.common_stop) or speed <= 0.05)
        )
        if not structurally_valid:
            return
        now = self.now_ns()
        self._update_target_speed(speed, now)
        self.target_error = error
        self.local_path_points = points
        self._avoidance_state = msg.control_state
        self.local_path_stamp_ns = now
        self._avoidance_state_stamp_ns = now
        self._behavior_module_id = msg.module_id
        self._behavior_generation = int(msg.generation)
        self._behavior_reason = msg.reason
        self._behavior_active = bool(msg.active)
        self._behavior_valid = bool(msg.valid)
        self._behavior_common_stop = bool(msg.common_stop)
        stamp = msg.header.stamp
        self._behavior_source_stamp_ns = (
            int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec))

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

    def status_cb(self, msg: EgoVehicleStatus):
        received_ns=self.now_ns()
        vx = float(msg.velocity.x)
        vy = float(msg.velocity.y)
        vz = float(msg.velocity.z)
        self.current_speed_kmh = math.sqrt(vx * vx + vy * vy + vz * vz) * 3.6
        self.actual_accel = float(msg.accel)
        self.actual_brake = float(msg.brake)
        self.actual_front_steer_deg = float(msg.front_steer_angle)
        self.actual_yaw_rate_radps = float(msg.angular_velocity.z)
        self.actual_position_x = float(msg.position.x)
        self.actual_position_y = float(msg.position.y)
        self.actual_heading_deg = float(msg.heading)
        self.actual_cross_track_error_m = float(msg.cross_track_error)
        angle=math.radians(float(msg.front_steer_angle))
        wheelbase=float(self.get_parameter('wheelbase_m').value)
        sign=float(self.get_parameter('steering_sign').value)
        if (not math.isfinite(angle) or not math.isfinite(wheelbase) or wheelbase<=0
                or sign not in (-1.,1.) or abs(angle)>self.get_parameter('max_wheel_angle_rad').value+1e-6):
            self.measured_curvature=math.nan
        else:self.measured_curvature=math.tan(angle/sign)/wheelbase
        header=getattr(msg,'header',None);stamp=getattr(header,'stamp',None)
        source_ns=(int(getattr(stamp,'sec',0))*1_000_000_000+
            int(getattr(stamp,'nanosec',0))) if stamp is not None else 0
        self.speed_measurement_stamp_ns=(source_ns
            if source_ns>0 else received_ns)
        self.status_stamp_ns = received_ns

    def control_loop(self):
        now = self.now_ns()
        dt = (now - self.last_control_ns) / 1e9
        self.last_control_ns = now

        watchdogs = (
            (self.target_speed_stamp_ns, 'command_timeout_sec'),
            (self.local_path_stamp_ns, 'local_path_timeout_sec'),
            (self.localization_stamp_ns, 'localization_timeout_sec'),
            (self.status_stamp_ns, 'status_timeout_sec'),
        )
        for stamp, timeout_parameter in watchdogs:
            timeout = float(self.get_parameter(timeout_parameter).value)
            age = (now - stamp) / 1e9 if stamp is not None else math.inf
            if not math.isfinite(timeout) or timeout < 0 or not 0 <= age <= timeout:
                self.publish_safe_stop()
                self.speed_pid.reset()
                return

        if (self.latest_pose is None or len(self.local_path_points) < 2
                or not math.isfinite(self.target_speed_kmh)
                or not math.isfinite(self.current_speed_kmh)):
            self.publish_safe_stop()
            self.speed_pid.reset()
            return

        minimum = self.get_parameter('lookahead_min_m').value
        heading_budget = self.get_parameter('lookahead_heading_budget_rad').value
        path_error_reference = 0.
        state_stamp = getattr(self, '_avoidance_state_stamp_ns', None)
        behavior_state = getattr(self, '_avoidance_state', '')
        state_fresh = (state_stamp is not None
            and 0 <= (now - state_stamp) / 1e9
                <= self.get_parameter('command_timeout_sec').value)
        normal = behavior_state == 'NORMAL' and state_fresh
        static_speed_control = (behavior_state in (
            'STATIC_CLASSIFICATION_APPROACH', 'STATIC_AVOIDANCE')
            and state_fresh)
        if normal:
            minimum = self.get_parameter('normal_lookahead_min_m').value
            heading_budget = self.get_parameter('normal_lookahead_heading_budget_rad').value
            path_error_reference = self.get_parameter('normal_lookahead_error_reference_m').value
            normal=True
        lookahead_distance_m = path_lookahead_distance(
            self.current_speed_kmh,self.local_path_points,self.latest_pose,
            lookahead_min_m=minimum,
            lookahead_max_m=self.get_parameter('lookahead_max_m').value,
            lookahead_preview_time_sec=self.get_parameter('lookahead_preview_time_sec').value,
            heading_budget_rad=heading_budget,
            path_error_reference_m=path_error_reference,
        )
        if lookahead_distance_m is None:
            self.publish_safe_stop()
            self.speed_pid.reset()
            return

        # Pure Pursuit is LEFT-positive; MORAI sign conversion happens here.
        prediction=float(self.get_parameter('normal_prediction_time_sec').value) if normal else 0.
        if prediction!=0.:
            result=self.pure_pursuit.compute_compensated(self.local_path_points,*self.latest_pose,
                speed_kmh=self.current_speed_kmh,measured_curvature=self.measured_curvature,
                prediction_time_sec=prediction,lookahead_distance_m=lookahead_distance_m)
        else:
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
            max_front_steer_normalized=self.get_parameter(
                'normal_max_front_steer_normalized' if normal else 'max_front_steer_normalized').value,
        )
        if front_steer is None:
            self.publish_safe_stop()
            self.speed_pid.reset()
            return

        # Explicit stop clears PID history and overrides path-tracking steering.
        speed_error = self.target_speed_kmh - self.current_speed_kmh
        pid_p = None
        pid_i = None
        pid_d = None
        pid_raw = None
        pid_integral_before = self.speed_pid.integral
        pid_integral_after = self.speed_pid.integral
        derivative_interval_sec = None
        derivative_updated = False
        pedal_after_direction = None
        brake_before_hysteresis = None
        hysteresis_before = self.brake_hysteresis.active
        if self.target_speed_kmh <= 0.05:
            self.speed_pid.reset()
            self.brake_hysteresis.reset()
            self._target_decreasing = False
            accel = 0.0
            brake = 0.65
            front_steer = 0.0
        else:
            # Longitudinal PID in km/h -> normalized pedal command.
            max_accel = float(self.get_parameter('max_accel_cmd').value)
            max_brake = float(self.get_parameter('max_brake_cmd').value)
            derivative_scale=1.
            low_threshold=float(self.get_parameter(
                'low_speed_control_threshold_kmh').value)
            low_margin=float(self.get_parameter(
                'low_speed_current_margin_kmh').value)
            low_mode=(math.isfinite(low_threshold) and low_threshold>0.
                and math.isfinite(low_margin) and low_margin>=0.
                and self.target_speed_kmh<=low_threshold
                and self.current_speed_kmh<=low_threshold+low_margin)
            if low_mode:
                low_accel=float(self.get_parameter(
                    'low_speed_max_accel_cmd').value)
                low_brake=float(self.get_parameter(
                    'low_speed_max_brake_cmd').value)
                derivative_scale=float(self.get_parameter(
                    'low_speed_derivative_scale').value)
                if (not all(math.isfinite(value) for value in
                            (low_accel,low_brake,derivative_scale)) or
                        not 0.<low_accel<=max_accel or
                        not 0.<low_brake<=max_brake or
                        not 0.<=derivative_scale<=1.):
                    self.publish_safe_stop();self.speed_pid.reset();return
                max_accel=low_accel;max_brake=low_brake
            pid_options=dict(output_limits=(-max_brake,max_accel),
                measurement=self.current_speed_kmh,
                measurement_stamp_ns=self.speed_measurement_stamp_ns,
                derivative_filter_time_constant_sec=float(self.get_parameter(
                    'speed_derivative_filter_time_constant_sec').value))
            if low_mode:pid_options['derivative_scale']=derivative_scale
            previous_measurement_stamp_ns = self.speed_pid.prev_measurement_stamp_ns
            pedal = self.speed_pid.update(speed_error,dt,**pid_options)
            pid_raw = pedal
            pid_integral_after = self.speed_pid.integral
            pid_p = self.speed_pid.kp * speed_error
            pid_d = (self.speed_pid.kd * self.speed_pid.filtered_derivative
                * derivative_scale)
            pid_i = pedal - pid_p - pid_d
            if (previous_measurement_stamp_ns is not None
                    and self.speed_measurement_stamp_ns is not None
                    and self.speed_measurement_stamp_ns > previous_measurement_stamp_ns):
                derivative_interval_sec = (
                    self.speed_measurement_stamp_ns - previous_measurement_stamp_ns) / 1e9
                derivative_updated = True
            deadband=float(self.get_parameter(
                'speed_error_deadband_kmh').value)
            pedal=directionally_consistent_pedal(
                pedal,speed_error,deadband)
            if pedal is None:
                self.publish_safe_stop();self.speed_pid.reset();return
            if abs(speed_error)<=deadband:self.speed_pid.integral=0.
            pedal_after_direction = pedal

            accel = clamp(pedal, 0.0, max_accel)
            brake = clamp(-pedal, 0.0, max_brake)
            brake_before_hysteresis = brake
            hysteresis_enabled = self.get_parameter(
                'speed_brake_hysteresis_enabled').value
            if type(hysteresis_enabled) is not bool:
                self.publish_safe_stop();self.speed_pid.reset();return
            if hysteresis_enabled and (normal or static_speed_control):
                brake = self.brake_hysteresis.apply(
                    brake, speed_error, self._target_decreasing,
                    deadband,
                    self.get_parameter(
                        'speed_brake_hysteresis_release_error_kmh').value,
                    self.get_parameter(
                        'speed_brake_hysteresis_hard_release_error_kmh').value,
                    self.get_parameter(
                        'speed_brake_hysteresis_min_cmd').value)
                if brake is None:
                    self.publish_safe_stop();self.speed_pid.reset();return
                brake = min(brake, max_brake)
                if brake > 0.0:
                    accel = 0.0
            else:
                self.brake_hysteresis.reset()

        front_steer_before_slew = front_steer
        slew_rate=float(self.get_parameter(
            'normal_steering_slew_limit_radps' if normal
            else 'steering_slew_limit_radps').value)
        if self.target_speed_kmh>0.05 and slew_rate!=0.:
            angle_scale=float(self.get_parameter('max_wheel_angle_rad').value)
            limited=limit_steering_change(front_steer*angle_scale,
                self._last_front_steer*angle_scale,
                slew_rate,dt)
            if limited is None:
                self.publish_safe_stop();self.speed_pid.reset();return
            front_steer=limited/angle_scale
        self._last_front_steer=front_steer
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
        diagnostic_subscribers = (
            self.longitudinal_diagnostics_pub.get_subscription_count())
        if type(diagnostic_subscribers) is int and diagnostic_subscribers > 0:
            command_stamp_ns = (
                int(cmd.header.stamp.sec) * 1_000_000_000
                + int(cmd.header.stamp.nanosec))
            diagnostic = String()
            diagnostic.data = json.dumps({
                'schema': 1,
                'control_now_ns': now,
                'command_stamp_ns': command_stamp_ns,
                'control_dt_sec': dt,
                'module_id': self._behavior_module_id,
                'generation': self._behavior_generation,
                'control_state': behavior_state,
                'reason': self._behavior_reason,
                'plan_active': self._behavior_active,
                'plan_valid': self._behavior_valid,
                'common_stop': self._behavior_common_stop,
                'plan_source_stamp_ns': self._behavior_source_stamp_ns,
                'plan_receipt_stamp_ns': self.target_speed_stamp_ns,
                'target_speed_kmh': self.target_speed_kmh,
                'target_decreasing': self._target_decreasing,
                'ego_source_stamp_ns': self.speed_measurement_stamp_ns,
                'ego_receipt_stamp_ns': self.status_stamp_ns,
                'actual_speed_kmh': self.current_speed_kmh,
                'actual_accel': self.actual_accel,
                'actual_brake': self.actual_brake,
                'actual_front_steer_deg': self.actual_front_steer_deg,
                'actual_yaw_rate_radps': self.actual_yaw_rate_radps,
                'actual_position_x': self.actual_position_x,
                'actual_position_y': self.actual_position_y,
                'actual_heading_deg': self.actual_heading_deg,
                'actual_cross_track_error_m': self.actual_cross_track_error_m,
                'speed_error_kmh': speed_error,
                'pid_p': pid_p,
                'pid_i': pid_i,
                'pid_d': pid_d,
                'pid_raw': pid_raw,
                'pid_integral_before': pid_integral_before,
                'pid_integral_after': pid_integral_after,
                'pid_raw_derivative': self.speed_pid.raw_derivative,
                'pid_filtered_derivative': self.speed_pid.filtered_derivative,
                'derivative_interval_sec': derivative_interval_sec,
                'derivative_updated': derivative_updated,
                'pedal_after_direction': pedal_after_direction,
                'brake_before_hysteresis': brake_before_hysteresis,
                'hysteresis_before': hysteresis_before,
                'hysteresis_after': self.brake_hysteresis.active,
                'lookahead_m': lookahead_distance_m,
                'path_error_m': result['nearest_distance_m'],
                'pure_pursuit_steering': result['steering_normalized'],
                'command_front_steer_before_slew': front_steer_before_slew,
                'command_front_steer': front_steer,
                'command_accel': accel,
                'command_brake': brake,
            }, separators=(',', ':'), allow_nan=False)
            self.longitudinal_diagnostics_pub.publish(diagnostic)

    def publish_safe_stop(self):
        self._last_front_steer=0.
        self.brake_hysteresis.reset()
        self._target_decreasing=False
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
