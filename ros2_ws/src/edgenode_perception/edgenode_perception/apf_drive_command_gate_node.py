"""Retired legacy gate: claim always denied; private stop diagnostics only."""
import fcntl,json,math,time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import String,Bool,Float32
from std_srvs.srv import Trigger
from nav_msgs.msg import Path,Odometry
from morai_ros2_msgs.msg import CtrlCmd,EgoVehicleStatus
from .apf_drive_gate import command_errors,decision_errors

P='/apf_drive_test'

class CommandGate(Node):
    def __init__(self,**kwargs):
        super().__init__('apf_drive_gate',**kwargs)
        self.declare_parameter('actuation_enabled',False);self.declare_parameter('simulator','DISABLED')
        self.add_on_set_parameters_callback(lambda ps:SetParametersResult(successful=False,reason='Startup configuration is immutable'))
        self.data={};self.received={};self.output=None;self.lock=None;self.stop_latched=False;self.seen_armed=False;self.last_ros=None;self.zero_publishers_since=None;self.reasons=[];self.last_accel=0.;self.hold_since=None
        self.status=self.create_publisher(String,P+'/gate_status',5);self.preview=self.create_publisher(CtrlCmd,P+'/command_preview',5)
        for key,kind,topic in [('controller',CtrlCmd,P+'/controller_cmd'),('decision',String,P+'/decision'),('ego',EgoVehicleStatus,'/ego_vehicle_status'),('odom',Odometry,'/localization/odometry'),('path',Path,P+'/approved_path'),('speed',Float32,P+'/target_speed')]:
            self.create_subscription(kind,topic,lambda m,k=key:self.receive(k,m),qos_profile_sensor_data if key in ('ego','odom') else 5)
        self.create_subscription(Bool,P+'/emergency_stop',self.estop,10)
        self.create_service(Trigger,P+'/claim_control',self.claim);self.create_service(Trigger,P+'/release_control',self.release)
        self.create_timer(1/30,self.tick)
    def receive(self,key,msg):
        try:
            if key=='decision':
                if len(msg.data)>65536:raise ValueError('DECISION_MESSAGE_BUDGET')
                data=json.loads(msg.data,parse_constant=lambda x:(_ for _ in ()).throw(ValueError('NONFINITE_DECISION')))
                if not isinstance(data,dict):raise ValueError('DECISION_OBJECT_REQUIRED')
            else:data=msg
            self.data[key]=data;self.received[key]=time.monotonic()
        except (ValueError,TypeError):self.data.pop(key,None);self.received.pop(key,None)
    def estop(self,msg):
        if msg.data:self.stop_latched=True;self.reasons=['EMERGENCY_STOP'];self.publish_stop()
    def fresh(self,key,now,timeout=.2):
        if key not in self.data or not 0<=time.monotonic()-self.received[key]<=timeout:return False
        msg=self.data[key]
        if hasattr(msg,'header'):
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            return 0<=now-stamp<=timeout
        return True
    def source(self,topic,name):
        endpoints=self.get_publishers_info_by_topic(topic)
        return len(endpoints)==1 and endpoints[0].node_name==name and endpoints[0].node_namespace=='/'
    def simulator_errors(self,now):
        errors=[]
        if self.get_parameter('simulator').value!='MORAI_SIMULATION':errors.append('MORAI_SIMULATION_ACK_REQUIRED')
        consumers=self.get_subscriptions_info_by_topic('/ctrl_cmd')
        if len(consumers)!=1 or consumers[0].node_name!='MoraiSimNode':errors.append('MORAI_ONLY_COMMAND_CONSUMER_REQUIRED')
        if not self.source('/ego_vehicle_status','MoraiSimNode') or not self.fresh('ego',now):errors.append('LIVE_MORAI_STATUS_REQUIRED')
        if not self.fresh('odom',now,.5):errors.append('ODOMETRY_STALE')
        ego=self.data.get('ego');odom=self.data.get('odom')
        if ego:
            if ego.header.frame_id!='MoraiInfo':errors.append('MORAI_STATUS_FRAME_MISMATCH')
            v=ego.velocity;speed=math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z)*3.6
            if not math.isfinite(speed) or speed>3:errors.append('MEASURED_SPEED_LIMIT')
            if odom:
                p=odom.pose.pose.position;delta=math.hypot(ego.position.x-p.x,ego.position.y-p.y)
                if not math.isfinite(delta) or delta>.5:errors.append('MORAI_LOCALIZATION_POSITION_MISMATCH')
        return errors
    def claim(self,req,res):
        now=self.get_clock().now().nanoseconds*1e-9;errors=['LEGACY_ACTUATION_RETIRED_USE_PLANNING_APF']
        if self.get_parameter('actuation_enabled').value is not True:errors.append('ACTUATION_DISABLED')
        if self.output:errors.append('ALREADY_OWNED')
        if self.stop_latched:errors.append('STOP_LATCHED_RESTART_TEST_ONLY')
        errors+=self.simulator_errors(now)
        if self.count_publishers('/ctrl_cmd')!=0:errors.append('EXISTING_CTRL_CMD_PUBLISHER')
        if self.zero_publishers_since is None or time.monotonic()-self.zero_publishers_since<2:errors.append('EXCLUSIVE_GRAPH_SETTLE_REQUIRED')
        if not self.source(P+'/controller_cmd','apf_drive_controller') or not self.fresh('controller',now):errors.append('PRIVATE_CONTROLLER_UNAVAILABLE')
        ego=self.data.get('ego')
        if ego and math.sqrt(ego.velocity.x**2+ego.velocity.y**2+ego.velocity.z**2)>.02:errors.append('CLAIM_REQUIRES_STOPPED_VEHICLE')
        if errors:res.success=False;res.message=';'.join(errors);return res
        try:
            self.lock=open('/tmp/edgenode_morai_apf_drive.lock','a');fcntl.flock(self.lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            # Recheck graph after acquiring the process lock.
            if self.count_publishers('/ctrl_cmd')!=0:raise RuntimeError('OWNER_APPEARED_DURING_CLAIM')
            raise RuntimeError('LEGACY_ACTUATION_RETIRED_USE_PLANNING_APF')
        except (OSError,RuntimeError) as exc:
            if self.lock:self.lock.close();self.lock=None
            res.success=False;res.message=str(exc)
        return res
    def release(self,req,res):
        ego=self.data.get('ego');now=self.get_clock().now().nanoseconds*1e-9
        if not self.fresh('ego',now) or ego is None or math.sqrt(ego.velocity.x**2+ego.velocity.y**2+ego.velocity.z**2)>.02 or self.last_accel!=0 or self.hold_since is None or time.monotonic()-self.hold_since<1:
            res.success=False;res.message='STOP_AND_HOLD_STATIONARY_FOR_ONE_SECOND_REQUIRED';return res
        self.stop_latched=True;self.publish_stop()
        if self.output:self.destroy_publisher(self.output);self.output=None
        if self.lock:self.lock.close();self.lock=None
        res.success=True;res.message='Released while stopped; test remains latched';return res
    def stop_message(self):
        msg=CtrlCmd();msg.header.stamp=self.get_clock().now().to_msg();msg.longl_cmd_type=1;msg.accel=0.;msg.brake=.8;msg.front_steer=0.;msg.rear_steer=0.;msg.velocity=0.;msg.acceleration=0.;return msg
    def publish_stop(self):
        msg=self.stop_message();self.preview.publish(msg)
        if self.output:self.output.publish(msg)
        self.last_accel=0.
        if self.hold_since is None:self.hold_since=time.monotonic()
    def tick(self):
        now=self.get_clock().now().nanoseconds*1e-9;wall=time.monotonic();count=self.count_publishers('/ctrl_cmd');errors=[]
        if self.last_ros is not None and now<self.last_ros:self.stop_latched=True;errors.append('CLOCK_REWIND')
        self.last_ros=now
        if not self.output:
            self.zero_publishers_since=(self.zero_publishers_since or wall) if count==0 else None
            errors+=['ACTUATION_DISABLED' if self.get_parameter('actuation_enabled').value is not True else 'CONTROL_NOT_CLAIMED']
            if count:errors.append('EXISTING_CTRL_CMD_PUBLISHER:'+str(count))
        else:
            # A new competitor is an ownership fault, never a reason to compete.
            peers=self.get_publishers_info_by_topic('/ctrl_cmd')
            if len(peers)>1 or any(p.node_name!=self.get_name() or p.node_namespace!=self.get_namespace() for p in peers):
                self.stop_latched=True;errors.append('CONTROL_OWNERSHIP_CONFLICT');self.destroy_publisher(self.output);self.output=None
                if self.lock:self.lock.close();self.lock=None
            errors+=self.simulator_errors(now)
        decision=self.data.get('decision',{})
        if decision.get('stop_latched') is True:self.stop_latched=True;errors.append('POLICY_STOP_LATCHED')
        active=decision.get('armed') is True
        if active:self.seen_armed=True
        if self.output and (active or self.seen_armed):
            errors+=decision_errors(decision,now,wall-self.received.get('decision',-math.inf))
            for key in ('controller','path','speed'):
                if not self.fresh(key,now):errors.append(key.upper()+'_STALE')
            if not self.source(P+'/controller_cmd','apf_drive_controller'):errors.append('CONTROLLER_SOURCE_NOT_EXCLUSIVE')
            for key in ('decision','approved_path','target_speed'):
                if not self.source(P+'/'+key,'apf_drive_test'):errors.append('APPROVAL_SOURCE_NOT_EXCLUSIVE:'+key)
            path=self.data.get('path');speed=self.data.get('speed');cmd=self.data.get('controller')
            if not path or path.header.frame_id!='map' or len(path.poses)<5:errors.append('APPROVED_PATH_MISSING')
            limit=decision.get('speed_kmh',0)
            if not isinstance(limit,(int,float)) or not math.isfinite(limit):limit=0
            if speed is None or not math.isfinite(speed.data) or not 0<speed.data<=limit<=3:errors.append('SPEED_INPUT_MISMATCH')
            if cmd:
                errors+=command_errors({k:getattr(cmd,k) for k in ('longl_cmd_type','accel','brake','front_steer','rear_steer','velocity','acceleration')})
            else:errors.append('CONTROLLER_COMMAND_MISSING')
        if self.output and self.seen_armed and errors:self.stop_latched=True
        allowed=bool(self.output and active and not errors and not self.stop_latched)
        if allowed:
            # Preserve controller source stamp: stale commands cannot be renewed.
            cmd=self.data['controller'];self.output.publish(cmd);self.preview.publish(cmd);self.last_accel=cmd.accel;self.hold_since=None
        else:self.publish_stop()
        self.reasons=sorted(set(errors+(['STOP_LATCHED'] if self.stop_latched else [])))
        status=dict(mode='MORAI_DRIVE_TEST' if self.output else 'SHADOW_ONLY',actuation_enabled=allowed,owned=self.output is not None,stop_latched=self.stop_latched,stamp_s=now,rejection_reasons=self.reasons,command_topic='/ctrl_cmd' if self.output else None,observed_ctrl_publishers=count,last_accel=self.last_accel)
        self.status.publish(String(data=json.dumps(status,allow_nan=False)))
    def destroy_node(self):
        self.publish_stop()
        if self.lock:self.lock.close();self.lock=None
        return super().destroy_node()

def main(args=None):
    from .apf_drive_runtime import initialize
    initialize(args);node=CommandGate()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():
            for _ in range(3):node.publish_stop();time.sleep(.03)
        node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
