import math
import json
import time

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor

from std_msgs.msg import Float32, String
from nav_msgs.msg import Odometry, Path
from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus

from edgenode_control.selected_path_input import SelectedPathInput
from edgenode_control.morai_path_input import MoraiPathInput
from edgenode_control.dynamic_lookahead import calculate_lookahead_distance
from edgenode_control.pure_pursuit import PurePursuit
from edgenode_control.steering_dynamics import SteeringDynamics, SteeringDynamicsConfig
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

    def reset(self):
        self.integral = 0.0
        self.prev_error = None

    def update(self, error: float, dt: float) -> float:
        if dt <= 1e-6:
            dt = 1e-3

        self.integral += error * dt
        self.integral = clamp(
            self.integral, -self.integral_limit, self.integral_limit)

        derivative = 0.0
        if self.prev_error is not None:
            derivative = (error - self.prev_error) / dt
        self.prev_error = error

        return (
            self.kp * error +
            self.ki * self.integral +
            self.kd * derivative
        )


class ControlNode(Node):
    """
    Pure Pursuit steering and PID throttle/brake for MORAI 2020 Hyundai Sonata.

    longl_cmd_type = 1 -> throttle/brake mode.
    front_steer is normalized [-1, 1] for MoraiCmdController in 26.R1.
    rear_steer stays at 0 for the Sonata baseline.
    """

    def __init__(self):
        super().__init__('control_node')
        self.declare_parameter('simulation_drive_mode',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('morai_function_test_mode',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('morai_overtake_enabled',False,ParameterDescriptor(read_only=True))
        self.morai_path_input=MoraiPathInput()
        if self.get_parameter('morai_overtake_enabled').value:
            if not (self.get_parameter('simulation_drive_mode').value and self.get_parameter('morai_function_test_mode').value):
                raise ValueError('MORAI_OVERTAKE_REQUIRES_FUNCTION_MODE')
            self.morai_selected_pub=self.create_publisher(Path,'/control/selected_path',5)
            self.morai_selected_status_pub=self.create_publisher(String,'/control/morai_selected_path_status',5)
            self.create_subscription(String,'/planning/morai_overtake_selection',self.morai_selected_cb,5)
        self._morai_path_state='DISABLED'
        self._simulation_status=None
        if self.get_parameter('simulation_drive_mode').value:
            self.simulation_diagnostics_pub=self.create_publisher(
                String,'/control/simulation_drive_diagnostics',5)
            self.create_subscription(String,'/planning/simulation_drive_status',
                self.simulation_status_cb,5)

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
            ('path_selection_enabled', False),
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
            ('steering_dynamics_enabled', True),
            ('steering_straight_lookahead_factor',1.4),
            ('steering_curvature_lookahead_gain_m',4.0),
            ('steering_lookahead_filter_tau_sec',0.25),
            ('steering_filter_tau_high_speed_sec',0.20),
            ('steering_speed_transition_kmh',30.0),
            ('steering_corner_preview_distance_m',20.0),
            ('steering_corner_response_gain_m',4.0),
            ('steering_sign', -1.0),
            ('max_front_steer_normalized', 0.70),
            ('speed_kp', 0.14),
            ('speed_ki', 0.015),
            ('speed_kd', 0.02),
            ('speed_integral_limit', 12.0),
            ('max_accel_cmd', 0.60),
            ('max_brake_cmd', 0.80),
        ]:
            self.declare_parameter(name, default)

        # Legacy configs supply the minimum at startup; an explicit new minimum
        # takes precedence. The legacy parameter no longer fixes the lookahead.
        self.declare_parameter(
            'lookahead_min_m', self.get_parameter('lookahead_distance_m').value)

        self.target_error = 0.0
        self.target_speed_kmh = 0.0
        self.current_speed_kmh = 0.0
        self.local_path_points = []
        self.latest_pose = None
        # None means never received; a receive time of zero is valid in ROS time.
        self.target_speed_stamp_ns = None
        self.local_path_stamp_ns = None
        self.localization_stamp_ns = None
        self.status_stamp_ns = None
        self.last_control_ns = self.get_clock().now().nanoseconds

        self.selected_path_input = SelectedPathInput()
        self.create_subscription(String, '/planning/control_path_selection', self.selected_path_cb, 5)
        self.pure_pursuit = PurePursuit(
            wheelbase_m=self.get_parameter('wheelbase_m').value,
            max_wheel_angle_rad=self.get_parameter('max_wheel_angle_rad').value,
        )
        self.steering_dynamics = SteeringDynamics()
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

        self.steering_diagnostics_pub = self.create_publisher(
            String, '/control/steering_diagnostics',10)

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

    def simulation_status_cb(self,msg):
        try:
            value=json.loads(msg.data)
            if not isinstance(value,dict):raise ValueError('SIMULATION_STATUS_OBJECT_REQUIRED')
            self._simulation_status=(value,self.now_ns())
        except (ValueError,TypeError):self._simulation_status=None

    def publish_simulation_diagnostics(self,cmd,result=None):
        """Independent stateless geometry preview; no PID/filter state update.

        Publish after the actual command, including early brake returns. Preview
        availability is not observation clearance or permission to move.
        """
        pub=getattr(self,'simulation_diagnostics_pub',None)
        if pub is None or not self.get_parameter('simulation_drive_mode').value:return
        now=self.now_ns()
        diagnostic=dict(mode='SIMULATION_DRIVE_DIAGNOSTICS_ONLY',stamp_ns=now,
            actuator_authority=False,geometry_status='UNAVAILABLE',geometry=None,
            geometry_basis='CONTROL_RESULT' if result is not None else 'STATELESS_BASE_LOOKAHEAD_PREVIEW',
            steering_convention='PURE_PURSUIT_LEFT_POSITIVE_NOT_MORAI_COMMAND',
            vehicle_geometry_basis='CONTROL_PARAMETERS_NOT_COLLIDER_CERTIFICATION',
            actual_command=dict(accel=cmd.accel,brake=cmd.brake,front_steer=cmd.front_steer),
            planning_status='UNAVAILABLE_OR_STALE',obstacle_diagnostics=None)
        sample=self._simulation_status
        if sample:
            data,received=sample;stamp=data.get('stamp_s');until=data.get('valid_until_s')
            if (type(stamp) in (float,int) and type(until) in (float,int)
                    and math.isfinite(stamp) and math.isfinite(until)
                    and 0<stamp<=now/1e9<=until<=stamp+.1+1e-6
                    and 0<=now-received<=500000000):
                diagnostic.update(planning_status=data.get('status'),
                    planning_reason=data.get('reason'),
                    functional_obstacle=data.get('functional_obstacle'),
                    obstacle_diagnostics=data.get('obstacle_diagnostics'))
        ages=[(now-v)/1e9 if v is not None else math.inf for v in
              (self.localization_stamp_ns,self.local_path_stamp_ns,self.status_stamp_ns)]
        if all(0<=v<=.5 for v in ages):
            try:
                if result is None:
                    lookahead=calculate_lookahead_distance(self.current_speed_kmh,
                        lookahead_min_m=self.get_parameter('lookahead_min_m').value,
                        lookahead_max_m=self.get_parameter('lookahead_max_m').value,
                        lookahead_preview_time_sec=self.get_parameter('lookahead_preview_time_sec').value)
                    if self.latest_pose is not None and lookahead is not None:
                        result=self.pure_pursuit.compute(self.local_path_points,*self.latest_pose,lookahead)
                if result is not None:
                    diagnostic.update(geometry_status='AVAILABLE_NOT_DRIVE_APPROVAL',geometry={
                        k:result[k] for k in ('nearest_distance_m','current_arc_m','target_arc_m',
                            'target_point','curvature','steering_angle_rad')})
            except (TypeError,ValueError,KeyError,IndexError,OverflowError):
                diagnostic['geometry_status']='INVALID_GEOMETRY_INPUT'
        else:diagnostic['geometry_status']='STALE_PATH_POSE_OR_SPEED'
        try:pub.publish(String(data=json.dumps(diagnostic,allow_nan=False)))
        except (ValueError,TypeError):
            # A malformed preview must never interfere with the brake already
            # issued above. No command/evidence fields are repaired to CLEAR.
            diagnostic.update(geometry_status='MALFORMED_DIAGNOSTIC',geometry=None,
                              obstacle_diagnostics=None)
            pub.publish(String(data=json.dumps(diagnostic,allow_nan=False)))

    def target_error_cb(self, msg: Float32):
        # Compatibility/debug only: this input never refreshes a watchdog.
        self.target_error = float(msg.data)

    def target_speed_cb(self, msg: Float32):
        speed = float(msg.data)
        self.target_speed_kmh = max(0.0, speed) if math.isfinite(speed) else speed
        self.target_speed_stamp_ns = self.now_ns()

    def morai_selected_cb(self,msg):
        try:packet=json.loads(msg.data)
        except (ValueError,TypeError):packet=None
        self.morai_path_input.receive(packet,time.monotonic())

    def publish_morai_selected(self,points):
        pub=getattr(self,'morai_selected_pub',None)
        if pub is None:return
        from geometry_msgs.msg import PoseStamped
        from .selected_path_input import digest
        msg=Path();msg.header.frame_id='map';msg.header.stamp=self.get_clock().now().to_msg()
        for point in points:
            p=PoseStamped();p.header=msg.header
            p.pose.position.x=float(point[0]);p.pose.position.y=float(point[1]);p.pose.position.z=float(point[2]);p.pose.orientation.w=1.
            msg.poses.append(p)
        pub.publish(msg)
        self.morai_selected_status_pub.publish(String(data=json.dumps(dict(
            state=self._morai_path_state,path_hash=digest(points) if points else None,
            used_by_pure_pursuit=bool(points),stamp_ns=self.now_ns()),allow_nan=False)))

    def selected_path_cb(self, msg):
        try:
            packet=json.loads(msg.data)
        except (ValueError,TypeError):
            packet=None
        self.selected_path_input.receive(packet,time.monotonic())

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
        vx = float(msg.velocity.x)
        vy = float(msg.velocity.y)
        vz = float(msg.velocity.z)
        self.current_speed_kmh = math.sqrt(vx * vx + vy * vy + vz * vz) * 3.6
        self.status_stamp_ns = self.now_ns()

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

        active_points=self.local_path_points
        if self.get_parameter('simulation_drive_mode').value:
            owners=self.get_publishers_info_by_topic(self.get_parameter('target_speed_topic').value)
            if (self.get_parameter('path_selection_enabled').value or self.selected_path_input.armed
                    or not self.get_parameter('morai_function_test_mode').value and (self.target_speed_kmh>2 or self.current_speed_kmh>2)
                    or self.count_publishers(self.get_parameter('ctrl_cmd_topic').value)!=1
                    or [v.node_name for v in owners]!=['planning_node']):
                self.publish_safe_stop();self.speed_pid.reset();return
        enabled=self.get_parameter('path_selection_enabled').value is True
        if enabled or self.selected_path_input.armed:
            owners=self.get_publishers_info_by_topic('/planning/control_path_selection')
            active_points,selection_state=self.selected_path_input.select(
                enabled=enabled,now=now/1e9,monotonic_s=time.monotonic(),
                normal_points=self.local_path_points,pose=self.latest_pose,
                owner_valid=len(owners)==1 and owners[0].node_name=='planning_node')
            if active_points is None:
                self.publish_safe_stop();self.speed_pid.reset();return

        if self.get_parameter('morai_overtake_enabled').value:
            owners=self.get_publishers_info_by_topic('/planning/morai_overtake_selection')
            active_points,self._morai_path_state=self.morai_path_input.select(
                now=now/1e9,monotonic_s=time.monotonic(),normal_points=self.local_path_points,
                pose=self.latest_pose,owner_valid=[e.node_name for e in owners]==['planning_node'])
            if active_points is None:
                self.publish_safe_stop();self.speed_pid.reset();return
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

        # Keep the original measured-speed preview, then apply candidate C.
        dynamics_enabled=self.get_parameter('steering_dynamics_enabled').value is True
        steering_detail=dict(enabled=dynamics_enabled,dt_sec=dt,base_lookahead_m=lookahead_distance_m)
        if dynamics_enabled:
            self.steering_dynamics.config=SteeringDynamicsConfig(
                straight_lookahead_factor=self.get_parameter('steering_straight_lookahead_factor').value,
                curvature_lookahead_gain_m=self.get_parameter('steering_curvature_lookahead_gain_m').value,
                lookahead_filter_tau_sec=self.get_parameter('steering_lookahead_filter_tau_sec').value,
                filter_tau_high_speed_sec=self.get_parameter('steering_filter_tau_high_speed_sec').value,
                speed_transition_kmh=self.get_parameter('steering_speed_transition_kmh').value,
                corner_preview_distance_m=self.get_parameter('steering_corner_preview_distance_m').value,
                corner_response_gain_m=self.get_parameter('steering_corner_response_gain_m').value)
            projection=self.pure_pursuit.compute(active_points,*self.latest_pose,
                lookahead_distance_m=lookahead_distance_m)
            preview=(self.steering_dynamics.preview(active_points,projection,lookahead_distance_m,
                self.get_parameter('lookahead_min_m').value,self.get_parameter('lookahead_max_m').value,dt)
                if projection is not None else None)
            if preview is None:
                self.publish_safe_stop();self.speed_pid.reset();return
            steering_detail.update(preview)
            lookahead_distance_m=preview['lookahead_m']
            result=self.steering_dynamics.continuous_compute(self.pure_pursuit,
                active_points,self.latest_pose,lookahead_distance_m)
        else:
            self.steering_dynamics.reset()
            result=self.pure_pursuit.compute(active_points,*self.latest_pose,
                lookahead_distance_m=lookahead_distance_m)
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

        raw_front_steer=front_steer
        if dynamics_enabled:
            shaped=self.steering_dynamics.shape(front_steer,self.current_speed_kmh,
                result['curvature'],dt,candidate='C')
            if shaped is None:
                self.publish_safe_stop();self.speed_pid.reset();return
            steering_detail.update(shaped)
            front_steer=shaped['command']
        # Filtering is a convex blend inside the original clamp; clamp again to
        # preserve a live parameter decrease immediately, without a stale limit.
        limit=float(self.get_parameter('max_front_steer_normalized').value)
        front_steer=clamp(front_steer,-limit,limit)
        self.steering_dynamics.command=front_steer

        # Explicit stop clears PID history and overrides path-tracking steering.
        if self.target_speed_kmh <= 0.05:
            self.steering_dynamics.reset()
            self.speed_pid.reset()
            accel = 0.0
            brake = 0.65
            front_steer = 0.0
        else:
            # Longitudinal PID in km/h -> normalized pedal command.
            speed_error = self.target_speed_kmh - self.current_speed_kmh
            if (self.get_parameter('simulation_drive_mode').value
                    and self.get_parameter('morai_function_test_mode').value and speed_error<0):
                # Do not let accumulated positive integral accelerate an
                # overspeed functional-test vehicle. PID still computes brake.
                self.speed_pid.reset()
            pedal = self.speed_pid.update(speed_error, dt)

            max_accel = float(self.get_parameter('max_accel_cmd').value)
            max_brake = float(self.get_parameter('max_brake_cmd').value)

            accel = clamp(pedal, 0.0, max_accel)
            brake = clamp(-pedal, 0.0, max_brake)

        steering_detail.update(stamp_ns=now,speed_kmh=self.current_speed_kmh,
            lookahead_m=lookahead_distance_m,target_point=result['target_point'],
            target_segment_index=result['target_segment_index'],current_arc_m=result['current_arc_m'],
            target_arc_m=result['target_arc_m'],path_start=active_points[0],
            alpha_rad=math.atan2(result['target_left_m'],result['target_forward_m']),
            curvature=result['curvature'],raw_front_steer=raw_front_steer,
            final_front_steer=front_steer,stop_override=self.target_speed_kmh<=.05)
        self.steering_diagnostics_pub.publish(String(data=json.dumps(steering_detail,allow_nan=False)))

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
        self.publish_morai_selected(active_points if self.target_speed_kmh>.05 else [])
        self.publish_simulation_diagnostics(cmd,result)

    def publish_safe_stop(self):
        self.steering_dynamics.reset()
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
        self.publish_morai_selected([])
        self.publish_simulation_diagnostics(cmd)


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
