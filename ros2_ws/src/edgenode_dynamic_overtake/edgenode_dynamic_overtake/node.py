"""D integration: independent rear evidence, preserved A/B/C source modules."""
import json
import threading
import time
from collections import deque
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile,ReliabilityPolicy
from std_msgs.msg import String
from rcl_interfaces.msg import ParameterDescriptor
from edgenode_static20_experiment.static20_node import Static20PlanningNode
from edgenode_static20_experiment.fair_schedule import run_with_gap
from edgenode_planning.planning_node import PlanningNode
from .deadline import should_defer,ValidationBudget,PlanningTransactionDeferred,validation_phase,active_source_budget
from .planner import DynamicPlanner
from .paired_scene import split_frame,health_matches_snapshot
from .rear_sensing import decode_scene
from .rear_history import RearHistory
from .provenance import implementation_sha256,manifest
from .snapshot_wire import BASIS as WIRE_BASIS,decode_snapshot

class DynamicPlanningNode(Static20PlanningNode):
    def __init__(self):
        self._d_timing_trace=None
        self._d_normal_transaction=False;self._d_pending_original=None;self._d_cancel_queued_original=False
        self._d_plan_costs={'normal':ValidationBudget(.27,.25),'admission':ValidationBudget(.18,.14),'active':ValidationBudget(.20,.22),'follow':ValidationBudget(.14,.12)};self._d_deadline_deferrals=0;self._d_deadline_state={}
        self._d_follow_before_optional=False;self._d_cancel_events=deque(maxlen=16)
        self._coherent_snapshot={};self._d_health_ns=0
        self.traffic={};self.rear={};self.rear_history=RearHistory();self.rear_errors=0;self._d_input_lock=threading.RLock();self._d_drained=0
        super().__init__();old=self.avoidance_planner;old.close()
        self.declare_parameter('phase_d_timing_trace_file','',ParameterDescriptor(read_only=True))
        trace_file=self.get_parameter('phase_d_timing_trace_file').value
        if trace_file:
            from .timing_trace import TimingTrace
            self._d_timing_trace=TimingTrace(self,trace_file)
            self._d_timing_trace.install_publishers()
        self.declare_parameter('phase_d_lane_clearance_offsets_m',[0.,.2,.35,.5],ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_entry_speed_kmh',min(18.,old.config.avoid_speed_kmh),ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_approach_distance_m',8.,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_lane_clearance_maximum_offset_m',.6,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_cancel_expired_normal_for_queued_source',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_independent_warmup_geometry',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_refresh_prepared_geometry_during_follow',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_cached_observation_properties',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_native_global_handoff_m',0.,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_source_budget_retry_period_sec',0.,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_active_minimum_source_slack_sec',0.,ParameterDescriptor(read_only=True))
        self._d_active_minimum_source_slack_s=self.get_parameter('phase_d_active_minimum_source_slack_sec').value
        active_source_budget('active',.2,self._d_active_minimum_source_slack_s)
        self._d_source_retry_period_s=self.get_parameter('phase_d_source_budget_retry_period_sec').value
        if not (self._d_source_retry_period_s==0. or .02<=self._d_source_retry_period_s<=self._phase_b_period_s):
            raise ValueError('D_SOURCE_RETRY_PERIOD_INVALID')
        self._d_cancel_queued_original=self.get_parameter('phase_d_cancel_expired_normal_for_queued_source').value
        if self._d_cancel_queued_original:
            from .queued_source import NormalOutputs
            self._d_normal_outputs=NormalOutputs(self.local_path_pub,self.target_speed_pub,self)
            self.local_path_pub=self._d_normal_outputs.path;self.target_speed_pub=self._d_normal_outputs.speed
        self.declare_parameter('phase_d_reported_motion_time_enabled',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_snapshot_wire_format','json',ParameterDescriptor(read_only=True))
        self.d_snapshot_wire_format=self.get_parameter('phase_d_snapshot_wire_format').value
        if self.d_snapshot_wire_format not in ('json',WIRE_BASIS):raise ValueError('Unsupported D atomic snapshot wire format')
        self.avoidance_planner=DynamicPlanner(old.network,config=old.config,weights=old.weights,body=old.body,route_provider=lambda:self._route_result,traffic_provider=lambda:self.traffic,coverage_provider=self.coverage,input_admitter=self.drain_d_inputs,entry_speed_kmh=self.get_parameter('phase_d_entry_speed_kmh').value,lane_clearance_offsets_m=self.get_parameter('phase_d_lane_clearance_offsets_m').value,reported_time_enabled=self.get_parameter('phase_d_reported_motion_time_enabled').value,approach_distance_m=self.get_parameter('phase_d_approach_distance_m').value,maximum_clearance_offset_m=self.get_parameter('phase_d_lane_clearance_maximum_offset_m').value,independent_warmup_geometry=self.get_parameter('phase_d_independent_warmup_geometry').value,native_global_handoff_m=self.get_parameter('phase_d_native_global_handoff_m').value,refresh_prepared_geometry_during_follow=self.get_parameter('phase_d_refresh_prepared_geometry_during_follow').value,cached_observation_properties=self.get_parameter('phase_d_cached_observation_properties').value)
        self.d_input_group=MutuallyExclusiveCallbackGroup()
        if self._d_timing_trace is not None:self._d_timing_trace.install_methods()
        self.destroy_subscription(self.sensor_status_sub)
        self.sensor_status_sub=self.create_subscription(String,'/dynamic_overtake/tracked_main_frame',self.sensor_frame_callback,1)
        self.d_tracks_sub=self.create_subscription(String,'/dynamic_overtake/tracking_health',self.tracks,1)
        self.d_rear_sub=self.create_subscription(String,'/dynamic_overtake/rear_scene',self.rear_scene,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.runtime_pub=self.create_publisher(String,'/planning/phase_d_runtime',1);self.create_timer(1.,self.runtime,callback_group=self.d_input_group)
        self.declare_parameter('d_planning_callback_scheduling','legacy',ParameterDescriptor(read_only=True))
        self.d_callback_admission=None
        scheduling=self.get_parameter('d_planning_callback_scheduling').value
        if scheduling=='serialized_priority_rpc':
            from .serialized_rpc import install
            self.d_callback_admission=install(self)
        elif scheduling!='legacy':raise ValueError('Unsupported D planning callback scheduling')
    def destroy_node(self):
        try:return super().destroy_node()
        finally:
            trace=getattr(self,'_d_timing_trace',None)
            if trace is not None:trace.close()
    def plan(self):
        if getattr(self,'_d_source_retry_period_s',0.):
            from .source_retry import run_with_source_retry
            return run_with_source_retry(self._phase_b_plan_timer,self._phase_b_period_s,
                self._d_source_retry_period_s,self.plan_with_deadline,
                lambda:getattr(self,'_d_waiting_for_validation_source',False))
        return run_with_gap(self._phase_b_plan_timer,self._phase_b_period_s,self.plan_with_deadline)
    def plan_with_deadline(self):
        self._d_waiting_for_validation_source=False
        PlanningNode.drain_atomic_vehicle_state(self);PlanningNode.drain_atomic_sensor(self);self.drain_d_inputs()
        now=self.get_clock().now().nanoseconds;planner=self.avoidance_planner
        phase=validation_phase(planner);costs=self._d_plan_costs[phase]
        dynamic=(getattr(planner,'dynamic',None) is not None or any(t.get('motion') in ('MOVING','UNKNOWN') for t in self.traffic.get('tracks',[])));follow_fallback=False;completed=False
        forced_follow=phase!='active' and getattr(self,'_d_follow_before_optional',False)
        if dynamic and planner.state!='BLOCKED' and self.get_parameter('enable_drive').value:
            budget=(self._d_plan_costs['follow'] if forced_follow else costs).estimate(time.monotonic())
            budget=active_source_budget(phase,budget,getattr(self,'_d_active_minimum_source_slack_s',0.))
            defer,remaining=should_defer(self,now,budget)
            self._d_deadline_state=dict(remaining_source_deadline_s=remaining,required_validation_budget_s=budget,deferred=defer,now_ns=now)
            matched=self.sensor_guard.matched
            self._d_deadline_state['input_sources_ns']=dict(main=matched[0]['source_stamp_ns'] if matched else None,pose=self.latest_pose_stamp_ns,traffic=self.traffic.get('source_stamp_ns'),auxiliary=self.rear.get('auxiliary_source_ns'),rays=[(r['name'],r['ray'].source_ns) for r in self.rear.get('rear_sensors',[])])
            if forced_follow:
                self._d_deadline_state['safe_follow_after_admission_cancel']=True
                if defer:
                    self._d_waiting_for_validation_source=True;self._d_deadline_deferrals+=1;return
                follow_fallback=True;planner.lateral_admission_allowed=False
            elif defer:
                self._d_waiting_for_validation_source=True
                self._d_deadline_deferrals+=1
                if phase=='active':return
                # A costly optional lateral admission must not starve the
                # current lane's fully checked normal following command.
                follow_budget=self._d_plan_costs['follow'].estimate(time.monotonic())
                defer_follow,follow_remaining=should_defer(self,now,follow_budget)
                self._d_deadline_state.update(follow_validation_budget_s=follow_budget,follow_remaining_source_deadline_s=follow_remaining,follow_deferred=defer_follow)
                if defer_follow:return # Let queued ORIGINAL fresh frames run; publish/renew nothing.
                follow_fallback=True;planner.lateral_admission_allowed=False
                self._d_waiting_for_validation_source=False
                self._d_deadline_state['safe_follow_fallback']=True
        began=time.perf_counter()
        self._d_normal_transaction=(getattr(planner,'dynamic',None) is None and planner.state=='NORMAL')
        self._d_transaction_path_published=False
        outputs=getattr(self,'_d_normal_outputs',None)
        if outputs is not None:outputs.discard()
        try:
            result=PlanningNode.plan(self);completed=True;return result
        except PlanningTransactionDeferred as deferred:
            self._d_waiting_for_validation_source=True
            self._d_normal_transaction=False
            if outputs is not None:outputs.discard()
            self._d_deadline_deferrals+=1;self._d_follow_before_optional=True
            if not hasattr(self,'_d_cancel_events'):self._d_cancel_events=deque(maxlen=16)
            self._d_cancel_events.append(dict(ros_ns=self.get_clock().now().nanoseconds,source_ns=self.traffic.get('source_stamp_ns'),elapsed_ms=(time.perf_counter()-began)*1000,reason=str(deferred)))
            self._d_deadline_state.update(cancelled_after_admission=str(deferred),no_new_motion_path_or_positive_speed=True)
            pending=getattr(self,'_d_pending_original',None);self._d_pending_original=None
            if pending is not None:self.sensor_frame_callback(pending)
            # Original clocks are retained; faults/expired data and elapsed
            # distance budgets still stop immediately, even on cancellation.
            PlanningNode.refresh_sensor(self,self.get_clock().now().nanoseconds)
            stopped=self.refresh_distance(began,self._route_result.get('link_ids',()) if self._route_result else ())
            if stopped:self.publish_avoidance(stopped)
            return
        finally:
            self._d_normal_transaction=False
            if outputs is not None:outputs.discard()
            if follow_fallback and completed:self._d_follow_before_optional=False
            planner.lateral_admission_allowed=True
            (self._d_plan_costs['follow'] if follow_fallback else costs).record(time.monotonic(),time.perf_counter()-began)
    def sensor_reason(self,now_ns):
        reason=PlanningNode.sensor_reason(self,now_ns)
        planner=getattr(self,'avoidance_planner',None)
        if (not getattr(self,'_d_cancel_queued_original',False)
                or not getattr(self,'_d_normal_transaction',False)
                or getattr(self,'_d_transaction_path_published',False)
                or reason not in ('SENSOR_SOURCE_STALE','SENSOR_STATUS_STALE')
                or planner is None or planner.state!='NORMAL' or getattr(planner,'dynamic',None) is not None):
            return reason
        sub=self.sensor_status_sub
        try:
            with sub.handle:taken=sub.handle.take_message(sub.msg_type,sub.raw)
        except Exception:
            self.stop_for_sensor('SENSOR_TRANSPORT_ERROR')
            return 'SENSOR_TRANSPORT_ERROR'
        if taken is None:return reason
        self._sensor_inbox_frames=getattr(self,'_sensor_inbox_frames',0)+1
        from .queued_source import contiguous_original
        status=self.sensor_guard.matched[0] if self.sensor_guard.matched else {}
        if contiguous_original(taken[0],wire_format=self.d_snapshot_wire_format,
                source_ns=status.get('source_stamp_ns'),session=status.get('session_id'),
                now_ns=now_ns,fingerprint=implementation_sha256()):
            self._d_pending_original=taken[0]
            raise PlanningTransactionDeferred('D_EXPIRED_NORMAL_CANCEL_FOR_QUEUED_ORIGINAL')
        # Never swallow a taken fault or a discontinuous source. The original
        # callback checks the real message and the expired transaction still
        # returns its original STOP reason, even if the new guard is healthy.
        self._d_normal_transaction=False
        self.sensor_frame_callback(taken[0])
        return reason
    def drain_d_inputs(self):
        with self._d_input_lock:
            for name,callback in (('d_tracks_sub',self.tracks),('d_rear_sub',self.rear_scene)):
                sub=getattr(self,name,None)
                if sub is None:continue
                with sub.handle:taken=sub.handle.take_message(sub.msg_type,sub.raw)
                if taken is not None:self._d_drained+=1;callback(taken[0])
    def sensor_frame_callback(self,msg):
        try:
            envelope=json.loads(decode_snapshot(msg.data,expected=getattr(self,'d_snapshot_wire_format','json')));original,tracks=split_frame(envelope)
        except (ValueError,TypeError,KeyError):
            self.traffic={};self.stop_for_sensor('D_FRAME_TRACK_SNAPSHOT_INVALID');return
        self._coherent_snapshot=tracks or {};self.traffic=self._coherent_snapshot
        PlanningNode.sensor_frame_callback(self,String(data=json.dumps(original,separators=(',',':'))))
        guard=getattr(self,'sensor_guard',None)
        if tracks is None and original.get('status',{}).get('state','').startswith('READY') and (guard is None or not guard.reason(self.get_clock().now().nanoseconds)):
            self.stop_for_sensor('D_FRAME_TRACK_SNAPSHOT_MISSING')
    def tracks(self,msg):
        with self._d_input_lock:
            try:
                value=json.loads(msg.data)
                if value.get('implementation_sha256')!=implementation_sha256():raise ValueError('D tracking implementation mismatch')
                if value.get('published_ns',0)<=self._d_health_ns:return
                self._d_health_ns=value['published_ns'];matched=self.sensor_guard.matched
                if matched is not None and health_matches_snapshot(matched[0],self._coherent_snapshot,value):self.traffic=self._coherent_snapshot
                elif not value.get('ready'):
                    self.traffic=dict(self.traffic,ready=False,reason=value.get('reason','D_TRACKING_HEALTH_UNAVAILABLE'))
            except (ValueError,TypeError):self.traffic={}
    def rear_scene(self,msg):
        with self._d_input_lock:
            try:
                value=json.loads(msg.data)
                if value.get('implementation_sha256')!=implementation_sha256():raise ValueError('rear worker fingerprint mismatch')
                if value.get('published_ns',0)>self.rear.get('evidence_published_ns',0):
                    self.rear=decode_scene(value)
                    self.rear_history.update(self.rear['rear_sensors'],self.get_clock().now().nanoseconds,self.traffic.get('tracker_session_id'))
            except (ValueError,TypeError,KeyError,OSError):self.rear_errors+=1;self.rear={}
    def coverage(self):
        value=dict(self.rear);now=self.get_clock().now().nanoseconds;ns=value.get('evidence_published_ns');fresh=type(ns)is int and -.05<=(now-ns)/1e9<=.6
        value['rear_sensors']=self.rear_history.select(self.traffic.get('source_stamp_ns'),now,self.traffic.get('tracker_session_id'))
        aux=value.get('auxiliary_source_ns');aux_fresh=type(aux)is int and -.05<=(now-aux)/1e9<=.6
        value['auxiliary_ready']=bool(fresh and aux_fresh and value.get('auxiliary_ready') and any(row['name']=='d_roof_hdl64' for row in value['rear_sensors']))
        if not fresh:value['auxiliary_groups']=[]
        value.setdefault('auxiliary_groups',[])
        scene=self.traffic.get('observation_scene',{});roof_source=scene.get('supplemental_source_ns')
        if type(roof_source)is int and -.05<=(now-roof_source)/1e9<=.6:
            points=scene['points'][scene['supplemental_start_index']:]
            value['auxiliary_groups']=list(value['auxiliary_groups'])+[points[i:i+8] for i in range(0,len(points),8)]
        return value
    def runtime(self):
        memory_backend=type(self.avoidance_planner.normal_guard.occupancy.static).__name__
        bounds_backend='ORIGINAL_ENVELOPE_BOUNDS'
        if self.get_parameter('phase_d_cached_observation_properties').value:
            from .geometry_bounds import BASIS
            bounds_backend=BASIS
        coverage=self.coverage();rear={k:v for k,v in coverage.items() if k not in ('rear_sensors','auxiliary_groups')}
        rear['sensors']=[{k:v for k,v in row.items() if k!='ray'}|dict(source_ns=row['ray'].source_ns) for row in coverage['rear_sensors']];rear['current_rear_footprints']=len(coverage['auxiliary_groups'])
        self.runtime_pub.publish(String(data=json.dumps(dict(mode='D_SOURCE_TIME_DYNAMIC_AND_PRESERVED_B_STATIC',callback_scheduling=self.get_parameter('d_planning_callback_scheduling').value,callback_admission=self.d_callback_admission.snapshot() if self.d_callback_admission is not None else None,implementation_sha256=implementation_sha256(),files=manifest(),rear_sensing=rear,rear_decode_errors=self.rear_errors,d_input_inbox_frames=self._d_drained,deadline_deferrals=self._d_deadline_deferrals,source_retry_period_sec=getattr(self,'_d_source_retry_period_s',0.),active_minimum_source_slack_sec=getattr(self,'_d_active_minimum_source_slack_s',0.),waiting_for_validation_source=getattr(self,'_d_waiting_for_validation_source',False),deadline_state=self._d_deadline_state,optional_cancel_events=list(self._d_cancel_events),follow_required_before_next_optional_admission=self._d_follow_before_optional,tracking_source_ns=self.traffic.get('source_stamp_ns'),coherent_main_source_ns=self.sensor_guard.matched[0]['source_stamp_ns'] if self.sensor_guard.matched else None,d_coherent_observation_transaction=True,timing_trace_file=self._d_timing_trace.path if self._d_timing_trace is not None else '',timing_trace_error=self._d_timing_trace.error if self._d_timing_trace is not None else None,observation_memory_backend=memory_backend,observation_bounds_backend=bounds_backend,dynamic_completed=self.avoidance_planner.dynamic_completed,collision_solids_never_removed=True,actor_api_used=False))))

def main(args=None):
    import faulthandler,signal
    faulthandler.enable(all_threads=True)
    faulthandler.register(signal.SIGUSR2,all_threads=True)
    rclpy.init(args=args);node=DynamicPlanningNode();executor=MultiThreadedExecutor(num_threads=2);executor.add_node(node)
    try:executor.spin()
    except KeyboardInterrupt:pass
    finally:executor.shutdown();node.destroy_node();rclpy.shutdown()
