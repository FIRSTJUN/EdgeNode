import math

import rclpy
from rclpy.node import Node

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

    def reset(self):
        self.integral = 0.0
        self.prev_error = None
        self.prev_measurement = None
        self.prev_measurement_stamp_ns = None
        self.measurement_derivative = 0.0

    def update(self, error: float, dt: float, output_limits=None,
               measurement=None,measurement_stamp_ns=None,
               derivative_scale=1.) -> float:
        if dt <= 1e-6:
            dt = 1e-3
        if (not isinstance(derivative_scale,(int,float)) or
                not math.isfinite(derivative_scale) or
                not 0.<=derivative_scale<=1.):
            return math.nan

        proposed=clamp(self.integral+error*dt,-self.integral_limit,self.integral_limit)

        derivative = 0.0
        if measurement is None:
            if self.prev_error is not None:
                derivative = (error - self.prev_error) / dt
        else:
            # Differentiate the measured speed, not the setpoint error.  The
            # safety planner can legitimately lower its target in one update;
            # differentiating that step produced a full brake/accelerator
            # reversal even while measured speed was continuous.  Explicit
            # zero-speed safety commands still bypass the PID below.
            if measurement_stamp_ns is None:
                if self.prev_measurement is not None:
                    derivative = -(measurement - self.prev_measurement) / dt
                self.prev_measurement = measurement
            elif (type(measurement_stamp_ns) is not int or
                    measurement_stamp_ns<0):
                return math.nan
            elif self.prev_measurement_stamp_ns is None:
                self.prev_measurement=measurement
                self.prev_measurement_stamp_ns=measurement_stamp_ns
                self.measurement_derivative=0.
            elif measurement_stamp_ns>self.prev_measurement_stamp_ns:
                measurement_dt=(measurement_stamp_ns-
                    self.prev_measurement_stamp_ns)/1e9
                self.measurement_derivative=-(measurement-
                    self.prev_measurement)/measurement_dt
                self.prev_measurement=measurement
                self.prev_measurement_stamp_ns=measurement_stamp_ns
            elif measurement_stamp_ns<self.prev_measurement_stamp_ns:
                # Relocation/source-clock reset starts a new derivative epoch.
                self.prev_measurement=measurement
                self.prev_measurement_stamp_ns=measurement_stamp_ns
                self.measurement_derivative=0.
            derivative=self.measurement_derivative
        self.prev_error = error
        derivative*=derivative_scale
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

        # Legacy configs supply the minimum at startup; an explicit new minimum
        # takes precedence. The legacy parameter no longer fixes the lookahead.
        self.declare_parameter(
            'lookahead_min_m', self.get_parameter('lookahead_distance_m').value)
        self.declare_parameter('normal_lookahead_min_m', self.get_parameter('lookahead_min_m').value)
        self.declare_parameter('normal_lookahead_heading_budget_rad',
                               self.get_parameter('lookahead_heading_budget_rad').value)
        self.declare_parameter('normal_prediction_time_sec',0.)
        self.declare_parameter('normal_max_front_steer_normalized',
                               self.get_parameter('max_front_steer_normalized').value)
        self._avoidance_state = ''
        self._avoidance_state_stamp_ns = None
        self.create_subscription(String, '/planning/avoidance_state', self.avoidance_state_cb, 10)

        self.target_error = 0.0
        self.target_speed_kmh = 0.0
        self.current_speed_kmh = 0.0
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

        self.create_subscription(
            Float32, self.get_parameter('target_error_topic').value,
            self.target_error_cb, 10)
        self.create_subscription(
            Float32, self.get_parameter('target_speed_topic').value,
            self.target_speed_cb, 10)
        self.create_subscription(
            EgoVehicleStatus, self.get_parameter('ego_status_topic').value,
            self.status_cb, 10)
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

    def target_speed_cb(self, msg: Float32):
        speed = float(msg.data)
        self.target_speed_kmh = max(0.0, speed) if math.isfinite(speed) else speed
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

    def status_cb(self, msg: EgoVehicleStatus):
        received_ns=self.now_ns()
        vx = float(msg.velocity.x)
        vy = float(msg.velocity.y)
        vz = float(msg.velocity.z)
        self.current_speed_kmh = math.sqrt(vx * vx + vy * vy + vz * vz) * 3.6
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
        state_stamp = getattr(self, '_avoidance_state_stamp_ns', None)
        normal=False
        if (getattr(self, '_avoidance_state', '') == 'NORMAL' and state_stamp is not None
                and 0 <= (now - state_stamp) / 1e9 <= self.get_parameter('command_timeout_sec').value):
            minimum = self.get_parameter('normal_lookahead_min_m').value
            heading_budget = self.get_parameter('normal_lookahead_heading_budget_rad').value
            normal=True
        lookahead_distance_m = path_lookahead_distance(
            self.current_speed_kmh,self.local_path_points,self.latest_pose,
            lookahead_min_m=minimum,
            lookahead_max_m=self.get_parameter('lookahead_max_m').value,
            lookahead_preview_time_sec=self.get_parameter('lookahead_preview_time_sec').value,
            heading_budget_rad=heading_budget,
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
        if self.target_speed_kmh <= 0.05:
            self.speed_pid.reset()
            accel = 0.0
            brake = 0.65
            front_steer = 0.0
        else:
            # Longitudinal PID in km/h -> normalized pedal command.
            speed_error = self.target_speed_kmh - self.current_speed_kmh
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
                measurement_stamp_ns=self.speed_measurement_stamp_ns)
            if low_mode:pid_options['derivative_scale']=derivative_scale
            pedal = self.speed_pid.update(speed_error,dt,**pid_options)
            deadband=float(self.get_parameter(
                'speed_error_deadband_kmh').value)
            pedal=directionally_consistent_pedal(
                pedal,speed_error,deadband)
            if pedal is None:
                self.publish_safe_stop();self.speed_pid.reset();return
            if abs(speed_error)<=deadband:self.speed_pid.integral=0.

            accel = clamp(pedal, 0.0, max_accel)
            brake = clamp(-pedal, 0.0, max_brake)

        slew_rate=float(self.get_parameter('steering_slew_limit_radps').value)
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

    def publish_safe_stop(self):
        self._last_front_steer=0.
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
