"""Explicit D launch only; completed Control supplies all other behavior."""
import json
import rclpy
from rclpy.parameter import Parameter
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String
from edgenode_control.control_node import ControlNode
from .command_envelope import PredictiveControlPurePursuit,D_PREDICTION_TIME_SEC,command_limit,LATERAL_COMMAND_MPS2,SPEED_RESERVE_KMH,NOMINAL_SPEED_KMH
from .provenance import implementation_sha256

class GuardedControl(ControlNode):
    def __init__(self):
        self._d_active=False;self._d_in_control=False
        super().__init__()
        for name,value in [('d_lateral_command_mps2',LATERAL_COMMAND_MPS2),('d_speed_reserve_kmh',SPEED_RESERVE_KMH),('d_nominal_speed_kmh',NOMINAL_SPEED_KMH),('d_prediction_time_sec',D_PREDICTION_TIME_SEC)]:
            self.declare_parameter(name,value,ParameterDescriptor(read_only=True))
            if self.get_parameter(name).value!=value:raise ValueError('D command/model constants differ: '+name)
        self.create_subscription(String,'/planning/avoidance_debug',self.d_debug,10)
        self._d_envelope_pub=self.create_publisher(String,'/control/phase_d_command_envelope',10)
        self.create_timer(1.,self.publish_envelope)
    def d_debug(self,message):
        try:value=json.loads(message.data)
        except (ValueError,TypeError):return
        strategy=value.get('selected_strategy')
        if strategy=='DYNAMIC_OVERTAKE':self._d_active=True
        elif strategy is not None:self._d_active=False
    def get_parameter(self,name):
        parameter=super().get_parameter(name)
        if self._d_in_control and self._d_active and name in ('max_front_steer_normalized','normal_max_front_steer_normalized'):
            limit=command_limit(self.current_speed_kmh,self.target_speed_kmh,
                super().get_parameter('wheelbase_m').value,super().get_parameter('max_wheel_angle_rad').value,parameter.value)
            return Parameter(name,value=limit)
        return parameter
    def control_loop(self):
        state=self._avoidance_state;original=self.pure_pursuit;self._d_in_control=True
        if self._d_active:
            self._avoidance_state='DYNAMIC_OVERTAKE'
            self.pure_pursuit=PredictiveControlPurePursuit(original,self.current_speed_kmh,self.measured_curvature)
        try:return super().control_loop()
        finally:self._avoidance_state=state;self.pure_pursuit=original;self._d_in_control=False
    def publish_envelope(self):
        limit=command_limit(self.current_speed_kmh,self.target_speed_kmh,self.get_parameter('wheelbase_m').value,
            self.get_parameter('max_wheel_angle_rad').value,self.get_parameter('max_front_steer_normalized').value)
        self._d_envelope_pub.publish(String(data=json.dumps(dict(active=self._d_active,limit_normalized=limit,
            speed_kmh=self.current_speed_kmh,target_kmh=self.target_speed_kmh,lateral_command_mps2=LATERAL_COMMAND_MPS2,
            speed_reserve_kmh=SPEED_RESERVE_KMH,prediction_time_sec=D_PREDICTION_TIME_SEC,implementation_sha256=implementation_sha256()))))

def main(args=None):
    rclpy.init(args=args);node=GuardedControl()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.publish_safe_stop();node.destroy_node();rclpy.shutdown()
