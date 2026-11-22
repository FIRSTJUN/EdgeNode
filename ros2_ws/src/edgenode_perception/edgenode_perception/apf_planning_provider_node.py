"""Safety-reviewed path proposals only. Never creates a Control or CtrlCmd publisher."""
import json,math,time,uuid
import rclpy
from std_msgs.msg import String,Bool
from nav_msgs.msg import Path
from .lane_maneuver_shadow_node import LaneManeuverShadowNode
from .apf_planning_policy import PlanningManeuverPolicy
from edgenode_planning.apf_path_selection import CHECKS,SIMPLE_CHECKS,MOTION,path_hash
from .apf_simple_policy import SimpleManeuverPolicy
from .apf_simple_evidence import load_simple_evidence,evidence_identity


class APFPlanningProvider(LaneManeuverShadowNode):
    def __init__(self,**kwargs):
        self._defer=True;self._locks=[];super().__init__(**kwargs)
        self.declare_parameter('speed_cap_kmh',2.)
        self.declare_parameter('policy_mode','apf')
        self.declare_parameter('simple_evidence_path','')
        self.simple=self.get_parameter('policy_mode').value=='apf_simple'
        if self.get_parameter('policy_mode').value not in ('apf','apf_simple'):raise ValueError('INVALID_APF_POLICY_MODE')
        self._defer=False
        for callback in self._locks:super().add_on_set_parameters_callback(callback)
        self.maneuver=PlanningManeuverPolicy(float(self.get_parameter('speed_cap_kmh').value));self.session=uuid.uuid4().hex;self.metadata=None;self.meta_received=None;self.started=False
        if self.simple:
            evidence,errors=load_simple_evidence(self.get_parameter('simple_evidence_path').value)
            self.simple_evidence_identity=evidence_identity(self.get_parameter('simple_evidence_path').value)
            self.maneuver=SimpleManeuverPolicy(evidence,errors,float(self.get_parameter('speed_cap_kmh').value))
        self.proposal=self.create_publisher(String,'/planning/apf_proposal',5);self.integration_status=self.create_publisher(String,'/planning/apf_provider_status',5)
        self.selected=self.create_publisher(Path,'/planning/apf_selected_preview',2);self.candidate_pubs={s:self.create_publisher(Path,'/planning/apf_candidate_'+s,2) for s in ('left','right')}
        self.create_subscription(String,'/planning/apf_reference',self.reference,5);self.create_subscription(Bool,'/planning/apf_emergency_stop',self.emergency,10)
    def add_on_set_parameters_callback(self,callback):
        if getattr(self,'_defer',False):self._locks.append(callback)
        else:return super().add_on_set_parameters_callback(callback)
    def reference(self,msg):
        try:
            data=json.loads(msg.data,parse_constant=lambda x:(_ for _ in ()).throw(ValueError('NONFINITE_METADATA')))
            if not isinstance(data,dict):raise ValueError('METADATA_OBJECT_REQUIRED')
            self.metadata=data;self.meta_received=time.monotonic()
        except (ValueError,TypeError):self.metadata=None
    def emergency(self,msg):
        if msg.data:self.maneuver.stop(['EMERGENCY_STOP'])
    def tick(self):
        if not hasattr(self,'maneuver'):return
        begin=time.monotonic();now=self.get_clock().now().nanoseconds*1e-9;f=None;meta=self.metadata or {};requested=meta.get('drive_requested') is True;current_errors=[]
        result=dict(state='WAITING_INPUT',selected_points=[],rejection_reasons=['WAITING_REFERENCE_METADATA']);expiry=now
        try:
            if not self.get_parameter('enabled').value:
                if self.started or requested:result=self.maneuver.stop(['PROVIDER_DISABLED'])
            else:
                if self.meta_received is None or not 0<=time.monotonic()-self.meta_received<=.5:raise ValueError('REFERENCE_METADATA_STALE')
                if not isinstance(meta.get('stamp_s'),(float,int)) or not 0<=now-meta['stamp_s']<=.5:raise ValueError('REFERENCE_METADATA_SOURCE_STALE')
                f=self.frame(require_lane_context=not self.simple);f['preview_speed_kmh']=meta.get('preview_speed_kmh',2.)
                if meta.get('policy_mode','apf')!=('apf_simple' if self.simple else 'apf'):raise ValueError('APF_POLICY_MODE_MISMATCH')
                topics={'odom':'/localization/odometry','local_path':'/planning/local_path','global_path':'/planning/global_path','lane':'/perception/lane_geometry','fusion':'/perception/pedestrian_fusion_diagnostics','occupancy':'/shadow/lane_maneuver/occupancy'}
                if self.simple:topics={k:v for k,v in topics.items() if k not in ('lane','fusion')}
                f['input_source_errors']=[k.upper()+'_PRODUCER_NOT_EXCLUSIVE' for k,t in topics.items() if self.count_publishers(self.resolve_topic_name(t))!=1]
                if path_hash(f['global_path'])!=meta.get('route_hash'):raise ValueError('REFERENCE_ROUTE_MISMATCH')
                errors=self.maneuver.core.gates(f)
                current_errors=errors
                if errors and not self.started and not requested:result=dict(state='WAITING_INPUT',selected_points=[],rejection_reasons=errors)
                else:result=self.maneuver.evaluate(f);self.started=True
                keys=('odom','local_path','global_path','occupancy') if self.simple else ('odom','local_path','global_path','lane','fusion','occupancy')
                stamps=[f['stamps'].get(k) for k in keys];expiry=min(stamps)+.5 if all(isinstance(v,(int,float)) and math.isfinite(v) for v in stamps) else now
        except (ValueError,KeyError,TypeError,IndexError) as exc:
            current_errors=list(dict.fromkeys(current_errors+[str(exc)]))
            result=self.maneuver.stop([str(exc)]) if self.started or requested else dict(state='WAITING_INPUT',selected_points=[],rejection_reasons=[str(exc)])
        finish=self.get_clock().now().nanoseconds*1e-9
        if result['state'] in MOTION and (finish>expiry or time.monotonic()-begin>.4):result=self.maneuver.stop(['APF_EVALUATION_OR_INPUT_EXPIRED'])
        audit=result.get('audit',{});valid=result['state'] in MOTION and audit.get('geometry_feasible') is True and bool(result['selected_points']) and finish<=expiry
        points=result['selected_points'] if valid else []
        packet=dict(schema=1,mode='APF_PLANNING',provenance='REAL_KCITY_LIVE',frame_id='map',planning_epoch=meta.get('planning_epoch'),provider_session=self.session,route_hash=meta.get('route_hash'),stamp_s=finish,input_expiry_s=expiry,state=result['state'],points=points,path_hash=path_hash(points),reference_hash=path_hash(f['local_path']) if f else None,reference_stamp_s=f['stamps'].get('local_path') if f else None,validated=valid,checks={key:valid for key in CHECKS},speed_cap_kmh=self.maneuver.core.speed_kmh,max_curvature_1pm=audit.get('max_curvature_1pm'),minimum_clearance_m=audit.get('minimum_predicted_clearance_m'),rejection_reasons=result['rejection_reasons'])
        if self.simple:
            packet.update(mode='APF_SIMPLE_PLANNING',checks={key:valid for key in SIMPLE_CHECKS})
        packet['behavior_state']={'AVOIDANCE_CHECK':'OBSTACLE_DETECTED','LANE_CHANGE_OUT':'AVOIDANCE','ADJACENT_LANE_FOLLOW':'AVOIDANCE','LANE_RETURN':'RETURN'}.get(result['state'],result['state'])
        self.proposal.publish(String(data=json.dumps(packet,allow_nan=False)))
        stamp=self.get_clock().now().to_msg();self.selected.publish(self.path_message(points,stamp))
        candidates=result.get('candidates',{});chosen=result.get('chosen',{})
        for side,pub in self.candidate_pubs.items():
            options=[c for c in candidates.values() if c.get('side')==side and c.get('points')]
            c=min(options,key=lambda x:(not x.get('road_feasible'),x.get('objective',math.inf))) if options else chosen if chosen.get('side')==side else {}
            pub.publish(self.path_message(c.get('points',[]),stamp))
        status=dict(packet);status.pop('points');status.update(processing_ms=(time.monotonic()-begin)*1000,adapter_errors=dict(self.errors),candidate_rejections=sorted(set(r for c in candidates.values() for r in c.get('rejection_reasons',[]))))
        if self.simple:
            status['simple_audit']=audit
            status['simple_evidence_identity']=self.simple_evidence_identity
        if f:
            status['input_diagnostics']=dict(lane_checks_required=not self.simple,current_gate_rejections=current_errors,actual_map_hash=f.get('map_hash'),evidence_map_hash=self.evidence.get('map_hash'),
                lane_context=f.get('context'),projection_status=f.get('projection',{}).get('status'),
                projection_reason=f.get('projection',{}).get('reason'),
                fusion_status=f['fusion'].get('fusion_status'),fusion_reason=f['fusion'].get('reason'),
                fusion_validation_blockers=f['fusion'].get('validation_blockers'),
                occupancy_rejections=f['occupancy'].get('simple_rejection_reasons' if self.simple else 'rejection_reasons'),
                occupancy_lanes=f['occupancy'].get('lanes'),input_stamps=f.get('stamps'))
        self.integration_status.publish(String(data=json.dumps(status,allow_nan=False)))
        if self.record:self.record.write(json.dumps(dict(frame=f,result=status),allow_nan=False)+'\n');self.record.flush()


def main(args=None):
    import signal
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO);running=[True]
    def stop_signal(signum,frame):running[0]=False
    signal.signal(signal.SIGINT,stop_signal);signal.signal(signal.SIGTERM,stop_signal)
    node=APFPlanningProvider()
    try:
        while running[0] and rclpy.ok():rclpy.spin_once(node,timeout_sec=.05)
    finally:
        signal.signal(signal.SIGINT,signal.SIG_IGN);signal.signal(signal.SIGTERM,signal.SIG_IGN)
        node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
