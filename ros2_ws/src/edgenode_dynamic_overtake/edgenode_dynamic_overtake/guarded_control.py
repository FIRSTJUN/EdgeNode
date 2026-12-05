"""Explicit D launch only; completed Control supplies all other behavior."""
import json
import math
import rclpy
from rclpy.parameter import Parameter
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String
from edgenode_control.control_node import ControlNode
from .command_envelope import PredictiveControlPurePursuit,D_PREDICTION_TIME_SEC,command_limit,LATERAL_COMMAND_MPS2,SPEED_RESERVE_KMH,NOMINAL_SPEED_KMH
from .planner import TIME_HOLD_STATIONARY_LIMIT_KMH
from .provenance import implementation_sha256

PHASE_F_PREPARATION_BRAKE_CMD=.08
PHASE_F_PREPARATION_SOFT_OVERSPEED_KMH=4.
PHASE_F_PREPARATION_FULL_BRAKE_OVERSPEED_KMH=6.
TIME_REACQUISITION_SETTLING_BRAKE_CMD=.10
TIME_REACQUISITION_FULL_BRAKE_OVERSPEED_KMH=2.


def phase_f_preparation_brake_limit(target_kmh,current_kmh,normal_limit):
    """Bound only the non-emergency Phase-F command-speed settling brake."""
    values=(target_kmh,current_kmh,normal_limit)
    if (not all(isinstance(value,(int,float)) and not isinstance(value,bool)
            for value in values) or not all(math.isfinite(value)
            for value in values) or target_kmh<=0. or normal_limit<=0.):
        return normal_limit
    overspeed=current_kmh-target_kmh
    if (overspeed<0. or
            overspeed>=PHASE_F_PREPARATION_FULL_BRAKE_OVERSPEED_KMH):
        return normal_limit
    if overspeed<=PHASE_F_PREPARATION_SOFT_OVERSPEED_KMH:
        return min(normal_limit,PHASE_F_PREPARATION_BRAKE_CMD)
    ratio=(overspeed-PHASE_F_PREPARATION_SOFT_OVERSPEED_KMH)/(\
        PHASE_F_PREPARATION_FULL_BRAKE_OVERSPEED_KMH-
        PHASE_F_PREPARATION_SOFT_OVERSPEED_KMH)
    return min(normal_limit,PHASE_F_PREPARATION_BRAKE_CMD+
        ratio*(normal_limit-PHASE_F_PREPARATION_BRAKE_CMD))


def time_reacquisition_brake_limit(target_kmh,current_kmh,normal_limit):
    """Damp only the mild overspeed cycle of the capped time reacquisition."""
    values=(target_kmh,current_kmh,normal_limit)
    if (not all(isinstance(value,(int,float)) and not isinstance(value,bool)
            for value in values) or not all(math.isfinite(value)
            for value in values) or target_kmh<=0. or normal_limit<=0.):
        return normal_limit
    overspeed=current_kmh-target_kmh
    if (overspeed<0. or
            overspeed>=TIME_REACQUISITION_FULL_BRAKE_OVERSPEED_KMH):
        return normal_limit
    return min(normal_limit,TIME_REACQUISITION_SETTLING_BRAKE_CMD)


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
        self._phase_f_longitudinal_preparation=False
        self._phase_f_preparation_target_kmh=None
        self._phase_f_preparation_brake_limit=None
        self._d_time_reacquisition=False
        self._d_time_reacquisition_brake_limit=None
        self._d_time_hold_path_steering=False
        self._d_committed_path_braking_hold=False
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
        preparation_target=value.get('phase_f_preparation_target_kmh')
        preparation_target_valid=(isinstance(preparation_target,(int,float))
            and not isinstance(preparation_target,bool)
            and math.isfinite(preparation_target) and preparation_target>0.)
        self._phase_f_longitudinal_preparation=bool(
            value.get('phase_f_longitudinal_preparation') is True and
            value.get('state')=='NORMAL' and
            not value.get('blocked',False) and preparation_target_valid)
        self._phase_f_preparation_target_kmh=(float(preparation_target)
            if self._phase_f_longitudinal_preparation else None)
        strategy=value.get('selected_strategy')
        if strategy=='DYNAMIC_OVERTAKE':
            self._d_active=True
            self._d_time_reacquisition=bool(
                value.get('time_reacquisition') is True and
                value.get('state') in ('AVOID_ENTRY','AVOID_HOLD','RETURN') and
                not value.get('blocked',False))
            self._d_time_hold_path_steering=bool(
                value.get('kinematic_time_hold') is True
                and value.get('state') in ('AVOID_ENTRY','AVOID_HOLD','RETURN')
                and not value.get('blocked',False))
            self._d_committed_path_braking_hold=bool(
                value.get('committed_path_braking_hold') is True
                and value.get('state') in ('AVOID_ENTRY','AVOID_HOLD','RETURN')
                and not value.get('blocked',False))
        elif strategy is not None:
            self._d_active=False;self._d_time_hold_path_steering=False
            self._d_committed_path_braking_hold=False
            self._d_time_reacquisition=False
    def get_parameter(self,name):
        parameter=super().get_parameter(name)
        if (self._d_in_control and
                self._phase_f_preparation_brake_limit is not None and
                name=='max_brake_cmd'):
            return Parameter(name,value=self._phase_f_preparation_brake_limit)
        if (self._d_in_control and
                self._d_time_reacquisition_brake_limit is not None and
                name=='low_speed_max_brake_cmd'):
            return Parameter(
                name,value=self._d_time_reacquisition_brake_limit)
        if self._d_in_control and self._d_active and name in ('max_front_steer_normalized','normal_max_front_steer_normalized'):
            limit=command_limit(self.current_speed_kmh,self.target_speed_kmh,
                super().get_parameter('wheelbase_m').value,super().get_parameter('max_wheel_angle_rad').value,parameter.value)
            return Parameter(name,value=limit)
        return parameter
    def control_loop(self):
        state=self._avoidance_state;original=self.pure_pursuit
        target=self.target_speed_kmh;publisher=self.ctrl_pub;self._d_in_control=True
        preparation_target=self._phase_f_preparation_target_kmh
        if (self._phase_f_longitudinal_preparation and
                isinstance(target,(int,float)) and
                isinstance(self.current_speed_kmh,(int,float)) and
                preparation_target is not None and
                abs(target-preparation_target)<=.25):
            normal_limit=super().get_parameter('max_brake_cmd').value
            self._phase_f_preparation_brake_limit=\
                phase_f_preparation_brake_limit(
                    target,self.current_speed_kmh,normal_limit)
        if (self._d_time_reacquisition and
                isinstance(target,(int,float)) and
                isinstance(self.current_speed_kmh,(int,float))):
            normal_limit=super().get_parameter(
                'low_speed_max_brake_cmd').value
            self._d_time_reacquisition_brake_limit=\
                time_reacquisition_brake_limit(
                    target,self.current_speed_kmh,normal_limit)
        hold_steering=(self._d_active and
            self._d_committed_path_braking_hold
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
            self._phase_f_preparation_brake_limit=None
            self._d_time_reacquisition_brake_limit=None
            self._d_in_control=False
    def publish_envelope(self):
        limit=command_limit(self.current_speed_kmh,self.target_speed_kmh,self.get_parameter('wheelbase_m').value,
            self.get_parameter('max_wheel_angle_rad').value,self.get_parameter('max_front_steer_normalized').value)
        self._d_envelope_pub.publish(String(data=json.dumps(dict(active=self._d_active,limit_normalized=limit,
            speed_kmh=self.current_speed_kmh,target_kmh=self.target_speed_kmh,lateral_command_mps2=LATERAL_COMMAND_MPS2,
            speed_reserve_kmh=SPEED_RESERVE_KMH,prediction_time_sec=D_PREDICTION_TIME_SEC,
            time_hold_path_steering=self._d_time_hold_path_steering,
            time_reacquisition=self._d_time_reacquisition,
            time_reacquisition_settling_brake_cmd=
                TIME_REACQUISITION_SETTLING_BRAKE_CMD,
            committed_path_braking_hold=
                self._d_committed_path_braking_hold,
            time_hold_stationary_limit_kmh=TIME_HOLD_STATIONARY_LIMIT_KMH,
            implementation_sha256=implementation_sha256()))))

def main(args=None):
    rclpy.init(args=args);node=GuardedControl()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.publish_safe_stop();node.destroy_node();rclpy.shutdown()
