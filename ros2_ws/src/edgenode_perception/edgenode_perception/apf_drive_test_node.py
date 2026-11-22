"""MORAI-only test adapter. Existing operating nodes and source modules untouched."""
import json,math,time
import rclpy
from std_msgs.msg import Bool,Float32,String
from std_srvs.srv import SetBool
from nav_msgs.msg import Path
from .lane_maneuver_shadow_node import LaneManeuverShadowNode
from .apf_drive_policy import DrivePolicy

P='/apf_drive_test'

class APFDriveTestNode(LaneManeuverShadowNode):
    def __init__(self,**kwargs):
        self._defer_parameter_locks=True;self._parent_parameter_locks=[]
        super().__init__(**kwargs)
        for name,value in [('actuation_enabled',False),('simulator','DISABLED'),('test_speed_kmh',2.)]:self.declare_parameter(name,value)
        self._defer_parameter_locks=False
        for callback in self._parent_parameter_locks:super().add_on_set_parameters_callback(callback)
        self.drive=DrivePolicy(float(self.get_parameter('test_speed_kmh').value));self.gate=None;self.gate_received=None;self.last_drive=None
        self.selected_preview=self.create_publisher(Path,P+'/selected_preview',2)
        self.approved_path=self.create_publisher(Path,P+'/approved_path',5);self.target_speed=self.create_publisher(Float32,P+'/target_speed',5)
        self.decision=self.create_publisher(String,P+'/decision',5);self.test_status=self.create_publisher(String,P+'/status',5)
        self.preview={s:self.create_publisher(Path,P+'/candidate_'+s,2) for s in ('left','right')}
        self.create_subscription(String,P+'/gate_status',self.gate_status,5);self.create_subscription(Bool,P+'/emergency_stop',self.estop,10)
        self.create_service(SetBool,P+'/enable',self.enable)
    def add_on_set_parameters_callback(self,callback):
        if getattr(self,'_defer_parameter_locks',False):self._parent_parameter_locks.append(callback)
        else:return super().add_on_set_parameters_callback(callback)
    def frame(self):
        f=super().frame()
        topics={'odom':'/localization/odometry','local_path':'/planning/local_path','global_path':'/planning/global_path','lane':'/perception/lane_geometry','fusion':'/perception/pedestrian_fusion_diagnostics','occupancy':'/shadow/lane_maneuver/occupancy'}
        f['input_source_errors']=[key.upper()+'_PRODUCER_NOT_EXCLUSIVE' for key,topic in topics.items() if self.count_publishers(self.resolve_topic_name(topic))!=1]
        return f
    def gate_status(self,msg):
        try:self.gate=json.loads(msg.data);self.gate_received=time.monotonic()
        except (ValueError,TypeError):self.gate=None
    def estop(self,msg):
        if msg.data:self.drive.stop('EMERGENCY_STOP')
    def enable(self,request,response):
        if not request.data:
            self.drive.stop('MANUAL_DISABLE');response.success=True;response.message='STOP latched; restart only test session to rearm';return response
        errors=[]
        if self.get_parameter('actuation_enabled').value is not True or self.get_parameter('simulator').value!='MORAI_SIMULATION':errors.append('EXPLICIT_MORAI_ACTUATION_OPTIONS_REQUIRED')
        if not self.gate or self.gate_received is None or time.monotonic()-self.gate_received>.2 or not self.gate.get('owned') or self.gate.get('stop_latched'):errors.append('EXCLUSIVE_GATE_OWNERSHIP_REQUIRED')
        if not self.get_parameter('enabled').value:errors.append('TEST_DISABLED')
        if errors:response.success=False;response.message=';'.join(errors);return response
        try:
            f=self.frame()
            if f['provenance']!='REAL_KCITY_LIVE':raise ValueError('REAL_SENSOR_FRAME_REQUIRED')
            r=self.drive.arm(f);response.success=r['armed'];response.message=r['state']+':'+','.join(r['rejection_reasons'])
        except Exception as exc:self.drive.stop('ARM_EXCEPTION:'+str(exc));response.success=False;response.message=str(exc)
        return response
    def tick(self):
        # Parent installs this timer, but none can fire before construction ends.
        if not hasattr(self,'drive'):return
        begin=time.monotonic();now=self.get_clock().now().nanoseconds*1e-9;f=None
        try:
            f=self.frame()
            r=self.drive.evaluate(f) if self.get_parameter('enabled').value else self.drive.result('DISARMED',reasons=['TEST_DISABLED'])
            finish=self.get_clock().now().nanoseconds*1e-9
            expiry=min(f['stamps'].values())+.5 if len(f['stamps'])==6 and all(isinstance(v,(int,float)) and math.isfinite(v) for v in f['stamps'].values()) else now
            if r['state']!='DISARMED' and (finish>expiry or time.monotonic()-begin>.4):
                r=self.drive.stop('EVALUATION_EXPIRED') if self.drive.armed else self.drive.result('DISARMED',reasons=['EVALUATION_EXPIRED'])
            active=bool(self.drive.armed and not self.drive.stopped and r['selected_points'] and finish<=expiry)
        except Exception as exc:
            r=self.drive.stop('ADAPTER_INVALID:'+str(exc)) if self.drive.armed else self.drive.result('DISARMED',reasons=['ADAPTER_INVALID:'+str(exc)]);expiry=now;active=False
        configured=self.get_parameter('actuation_enabled').value is True and self.get_parameter('simulator').value=='MORAI_SIMULATION'
        active=active and configured
        stamp=self.get_clock().now().to_msg();points=r['selected_points'] if active else []
        self.selected_preview.publish(self.path_message(r['selected_points'],stamp));self.approved_path.publish(self.path_message(points,stamp));self.target_speed.publish(Float32(data=float(r['target_speed_kmh']) if active else 0.))
        chosen=r.get('chosen') or {};candidates=r.get('candidates',{})
        for side,pub in self.preview.items():
            choices=[c for c in candidates.values() if c.get('side')==side and c.get('points')];best=min(choices,key=lambda c:(not c.get('road_feasible'),c.get('objective',math.inf))) if choices else chosen if chosen.get('side')==side else {}
            pub.publish(self.path_message(best.get('points',[]),stamp))
        decision=dict(mode='MORAI_DRIVE_TEST' if configured else 'SHADOW_ONLY',stamp_s=self.get_clock().now().nanoseconds*1e-9,input_expiry_s=expiry,armed=active,approved=active,stop_latched=self.drive.stopped,state=r['state'],speed_kmh=float(r['target_speed_kmh']) if active else 0.,source_provenance='REAL_KCITY_LIVE',rejection_reasons=r['rejection_reasons'])
        self.decision.publish(String(data=json.dumps(decision,allow_nan=False)))
        status=dict(decision,preflight_ready=r['state']=='PREFLIGHT_READY',stationary_trial_qualification=self.drive.qualification,gate=self.gate,adapter_errors=dict(self.errors),processing_ms=(time.monotonic()-begin)*1000,candidate_counts=dict(total=len(candidates),road_feasible=sum(c.get('road_feasible',False) for c in candidates.values())),candidate_rejections=sorted(set(reason for c in candidates.values() for reason in c.get('rejection_reasons',[]))),chosen={k:v for k,v in chosen.items() if k not in ('points','attempts','reference')})
        self.test_status.publish(String(data=json.dumps(status,allow_nan=False)));self.last_drive=status
        if self.record:
            self.record.write(json.dumps(dict(frame=f,status=status),allow_nan=False)+'\n');self.record.flush()

def main(args=None):
    from .apf_drive_runtime import initialize
    initialize(args);node=APFDriveTestNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.target_speed.publish(Float32(data=0.));node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
