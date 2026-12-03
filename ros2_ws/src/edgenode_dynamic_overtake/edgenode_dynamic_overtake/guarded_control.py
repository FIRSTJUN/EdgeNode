"""Explicit D launch only; completed Control supplies all other behavior."""
import json
import rclpy
from rclpy.parameter import Parameter
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String
from edgenode_control.control_node import ControlNode
from .command_envelope import PredictiveControlPurePursuit,D_PREDICTION_TIME_SEC,command_limit,LATERAL_COMMAND_MPS2,SPEED_RESERVE_KMH,NOMINAL_SPEED_KMH
from .planner import TIME_HOLD_STATIONARY_LIMIT_KMH
from .provenance import implementation_sha256


class _HoldBrakePublisher:
    """Retain D path steering with the proven stopped brake command."""
    def __init__(self,original):self.original=original
    def publish(self,message):
        # A zero target is still published and acceleration remains forbidden.
        # Pinning the already-qualified 0.65 stop command avoids Control PID's
        # transient 0.8 command being applied by MORAI after recovery release.
        message.accel=0.;message.brake=.65
        self.original.publish(message)


class GuardedControl(ControlNode):
    def __init__(self):
        self._d_active=False;self._d_in_control=False
        self._d_time_hold_path_steering=False
        super().__init__()
        for name,value in [('d_lateral_command_mps2',LATERAL_COMMAND_MPS2),('d_speed_reserve_kmh',SPEED_RESERVE_KMH),('d_nominal_speed_kmh',NOMINAL_SPEED_KMH),('d_prediction_time_sec',D_PREDICTION_TIME_SEC)]:
            self.declare_parameter(name,value,ParameterDescriptor(read_only=True))
            if self.get_parameter(name).value!=value:raise ValueError('D command/model constants differ: '+name)
        # Do not deserialize the unbounded visualization/diagnostic payload in
        # the control executor. Planning publishes this bounded control-only
        # state before constructing the full debug message.
        self.create_subscription(String,'/planning/avoidance_control_state',self.d_debug,10)
        self._d_envelope_pub=self.create_publisher(String,'/control/phase_d_command_envelope',10)
        self.create_timer(1.,self.publish_envelope)
    def d_debug(self,message):
        try:value=json.loads(message.data)
        except (ValueError,TypeError):return
        strategy=value.get('selected_strategy')
        if strategy=='DYNAMIC_OVERTAKE':
            self._d_active=True
            self._d_time_hold_path_steering=bool(
                value.get('kinematic_time_hold') is True
                and value.get('state') in ('AVOID_ENTRY','AVOID_HOLD','RETURN')
                and not value.get('blocked',False))
        elif strategy is not None:
            self._d_active=False;self._d_time_hold_path_steering=False
    def get_parameter(self,name):
        parameter=super().get_parameter(name)
        if self._d_in_control and self._d_active and name in ('max_front_steer_normalized','normal_max_front_steer_normalized'):
            limit=command_limit(self.current_speed_kmh,self.target_speed_kmh,
                super().get_parameter('wheelbase_m').value,super().get_parameter('max_wheel_angle_rad').value,parameter.value)
            return Parameter(name,value=limit)
        return parameter
    def control_loop(self):
        state=self._avoidance_state;original=self.pure_pursuit
        target=self.target_speed_kmh;publisher=self.ctrl_pub;self._d_in_control=True
        hold_steering=(self._d_active and self._d_time_hold_path_steering
            and isinstance(target,(int,float)) and 0.<=target<=.05
            and isinstance(self.current_speed_kmh,(int,float))
            and self.current_speed_kmh>TIME_HOLD_STATIONARY_LIMIT_KMH)
        if self._d_active:
            self._avoidance_state='DYNAMIC_OVERTAKE'
            self.pure_pursuit=PredictiveControlPurePursuit(original,self.current_speed_kmh,self.measured_curvature)
        if hold_steering:
            # The published Planning target remains exactly zero.  The small
            # internal sentinel only selects Control's path-steering branch;
            # this D-only publisher still enforces accel=0 and brake=.65.
            self.target_speed_kmh=.051
            self.ctrl_pub=_HoldBrakePublisher(publisher)
            self.speed_pid.reset()
        try:return super().control_loop()
        finally:
            self._avoidance_state=state;self.pure_pursuit=original
            self.target_speed_kmh=target;self.ctrl_pub=publisher
            self._d_in_control=False
    def publish_envelope(self):
        limit=command_limit(self.current_speed_kmh,self.target_speed_kmh,self.get_parameter('wheelbase_m').value,
            self.get_parameter('max_wheel_angle_rad').value,self.get_parameter('max_front_steer_normalized').value)
        self._d_envelope_pub.publish(String(data=json.dumps(dict(active=self._d_active,limit_normalized=limit,
            speed_kmh=self.current_speed_kmh,target_kmh=self.target_speed_kmh,lateral_command_mps2=LATERAL_COMMAND_MPS2,
            speed_reserve_kmh=SPEED_RESERVE_KMH,prediction_time_sec=D_PREDICTION_TIME_SEC,
            time_hold_path_steering=self._d_time_hold_path_steering,
            time_hold_stationary_limit_kmh=TIME_HOLD_STATIONARY_LIMIT_KMH,
            implementation_sha256=implementation_sha256()))))

def main(args=None):
    rclpy.init(args=args);node=GuardedControl()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.publish_safe_stop();node.destroy_node();rclpy.shutdown()
