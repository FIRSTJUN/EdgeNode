"""D integration: independent rear evidence, preserved A/B/C source modules."""
import json
import math
import os
import threading
import time
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile,ReliabilityPolicy
from nav_msgs.msg import Path
from std_msgs.msg import String,Float32
from rcl_interfaces.msg import ParameterDescriptor
from edgenode_static20_experiment.static20_node import Static20PlanningNode
from edgenode_static20_experiment.fair_schedule import run_with_gap
from edgenode_planning.planning_node import PlanningNode
from .deadline import (should_defer,should_defer_raw,ValidationBudget,
    PlanningTransactionDeferred,validation_phase,active_source_budget)
from .planner import DynamicPlanner
from .preparation import initialize_maneuver_worker
from .paired_scene import split_frame,health_matches_snapshot
from .rear_sensing import decode_scene
from .rear_history import RearHistory
from .provenance import implementation_sha256,manifest
from .snapshot_wire import BASIS as WIRE_BASIS,decode_snapshot
from .stop_output import StopBeforeEmptyPathPublisher
from .active_rejection import active_time_rejection
from .identity_hold import (FLAG_KEY,IdentityHoldOutputs,IdentityHoldState,
    active_maneuver,health_identity_matches,identity_owner_id,
    validate_identity_flag)
from .tracking_hold import TrackingHoldOutputs,TrackingHoldState
from .completed_provenance_cache import install_completed_planning_provenance_cache


def partition_obstacle_worker_affinity(cpus):
    """Reserve disjoint owner and obstacle-work CPU sets.

    The owner retains sensor admission and every live safety check.  Static
    ENTRY/RETURN, dynamic proposal preparation and history classification use
    only the worker set.  This partitions scheduling, never safety evidence.
    """
    ordered=tuple(sorted(set(cpus)))
    if len(ordered)<2 or any(type(cpu)is not int or cpu<0 for cpu in ordered):
        raise ValueError('D obstacle worker isolation requires at least two CPUs')
    worker_count=2 if len(ordered)>=4 else 1
    return ordered[:-worker_count],ordered[-worker_count:]


def split_obstacle_worker_affinity(cpus):
    """Give maneuver and dynamic geometry independent queues when possible."""
    ordered=tuple(cpus)
    if len(ordered)>=2:
        return ordered[:-1],ordered[-1:]
    return ordered,ordered


def set_owner_thread_affinity(cpus):
    """Pin existing DDS/ROS threads; later executor threads inherit this set."""
    selected=set(cpus);pinned=0
    for name in os.listdir('/proc/self/task'):
        try:
            os.sched_setaffinity(int(name),selected);pinned+=1
        except ProcessLookupError:
            pass
    return pinned


class DynamicPlanningNode(Static20PlanningNode):
    def lane_candidate_visualization_allowed(self):
        """Keep optional bulk diagnostics out of an armed D control cycle.

        Candidate geometry and every safety decision remain in the planner.
        Full debug geometry stays available while disarmed; armed operation
        publishes only bounded state needed for supervision so it cannot delay
        target-speed, sensor-state or Control renewal.
        """
        return not self.get_parameter('enable_drive').value

    def __init__(self):
        # A/B are completed packages.  Freeze their source identities before
        # the inherited constructors create any hot-path planner objects.
        self._d_completed_provenance=install_completed_planning_provenance_cache()
        self._d_timing_trace=None
        self._d_source_wakeup=None
        self._d_normal_transaction=False;self._d_pending_original=None;self._d_cancel_queued_original=False
        # NORMAL usually completes well below 200 ms, but live MORAI load can
        # deschedule the Python owner for another 100--220 ms.  A recent-median
        # estimate deliberately ignores that tail and previously allowed a
        # validation to begin with only 357 ms of raw-source life remaining;
        # the unchanged final gate then discarded the 497 ms transaction and
        # the prior Planning output expired before the 20 ms retry completed.
        # Reserve enough ORIGINAL lifetime for that measured scheduling tail.
        # This changes only whether work starts: the 0.6 s source limit, every
        # collision/map check and the final publication gate stay unchanged.
        base_source_reserve=.38
        self._d_plan_costs={
            'normal':ValidationBudget(base_source_reserve,
                base_source_reserve),
            'admission':ValidationBudget(base_source_reserve,
                base_source_reserve),
            'active':ValidationBudget(.20,.22),
            'follow':ValidationBudget(base_source_reserve,
                base_source_reserve)}
        self._d_deadline_deferrals=0;self._d_deadline_state={}
        self._d_follow_before_optional=False;self._d_cancel_events=deque(maxlen=16)
        self._coherent_snapshot={};self._d_health_ns=0
        self._d_identity_hold=IdentityHoldState()
        self.traffic={};self.rear={};self.rear_history=RearHistory();self.rear_errors=0;self._d_input_lock=threading.RLock();self._d_drained=0
        # Rear ray files are permission evidence for lateral admission, not
        # NORMAL forward-collision input.  Keep only their latest immutable
        # references in the ROS callback.  Decoding/sorting up to two complete
        # clouds is queued on the isolated obstacle worker only when prepared
        # overtake geometry (or an active overtake) actually needs that proof.
        self._d_rear_wire=None;self._d_rear_wire_published_ns=0
        self._d_rear_decode_future=None;self._d_rear_decode_source_ns=None
        self._d_rear_decode_completed=0
        self._d_tracking_hold=TrackingHoldState()
        super().__init__();old=self.avoidance_planner;old.close()
        self.declare_parameter('phase_d_obstacle_worker_cpu_isolation',False,
            ParameterDescriptor(read_only=True))
        isolate_workers=self.get_parameter(
            'phase_d_obstacle_worker_cpu_isolation').value
        if type(isolate_workers)is not bool:
            raise ValueError('D obstacle worker isolation flag must be boolean')
        worker_affinity=();owner_affinity=tuple(sorted(os.sched_getaffinity(0)))
        maneuver_affinity=proposal_affinity=()
        entry_budget=return_budget=None
        if isolate_workers:
            if (not hasattr(self,'_entry_search') or
                    not hasattr(self,'_return_search')):
                raise RuntimeError('D obstacle worker searches unavailable')
            entry_budget=self._entry_search.budget_s
            return_budget=self._return_search.budget_s
            owner_affinity,worker_affinity=partition_obstacle_worker_affinity(
                owner_affinity)
            maneuver_affinity,proposal_affinity=split_obstacle_worker_affinity(
                worker_affinity)
            # Retire the inherited pools before the ROS executor starts. With
            # four CPUs, ENTRY/RETURN and dynamic/history work receive
            # independent bounded queues and disjoint worker CPUs.
            self._entry_search.close(wait=True)
            self._return_search.close(wait=True)
            owner_threads=set_owner_thread_affinity(owner_affinity)
        else:owner_threads=0
        self._d_obstacle_execution=dict(enabled=isolate_workers,
            owner_cpu_affinity=list(owner_affinity),
            worker_cpu_affinity=list(worker_affinity),
            maneuver_cpu_affinity=list(maneuver_affinity),
            proposal_cpu_affinity=list(proposal_affinity),
            owner_threads_pinned=owner_threads,
            shared_geometry_workers=bool(worker_affinity) and
                maneuver_affinity==proposal_affinity)
        self._d_maneuver_executor=None
        self.declare_parameter('d_bounded_past_pose_support',False,
            ParameterDescriptor(read_only=True))
        bounded_pose=self.get_parameter('d_bounded_past_pose_support').value
        from .bounded_past_pose import padding_contract
        self._d_bounded_past_pose_contract=padding_contract(
            bounded_pose,old.config.observation_padding_m)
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
        self.declare_parameter('phase_e_native_lane_clearance_headroom_m',0.,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_e_stationary_body_envelope_enabled',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_e_measured_steering_recovery_tolerance_rad',0.,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_e_early_road_offset_entry',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_e_minimum_road_offset_transition_m',0.,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_e_road_offset_proof_speed_cap_kmh',0.,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_f_max_rear_traffic_speed_kmh',30.,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_f_mixed_traffic_normal_enabled',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_f_dynamic_avoid_speed_kmh',0.,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_f_entry_command_speed_kmh',0.,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_native_global_handoff_m',0.,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_source_budget_retry_period_sec',0.,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_source_ready_wakeup',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_active_minimum_source_slack_sec',0.,ParameterDescriptor(read_only=True))
        self._d_active_minimum_source_slack_s=self.get_parameter('phase_d_active_minimum_source_slack_sec').value
        active_source_budget('active',.2,self._d_active_minimum_source_slack_s)
        self._d_source_retry_period_s=self.get_parameter('phase_d_source_budget_retry_period_sec').value
        if not (self._d_source_retry_period_s==0. or .02<=self._d_source_retry_period_s<=self._phase_b_period_s):
            raise ValueError('D_SOURCE_RETRY_PERIOD_INVALID')
        self._d_cancel_queued_original=self.get_parameter('phase_d_cancel_expired_normal_for_queued_source').value
        self.local_path_pub=StopBeforeEmptyPathPublisher(self.local_path_pub,self.target_speed_pub)
        if self._d_cancel_queued_original:
            from .queued_source import NormalOutputs
            self._d_normal_outputs=NormalOutputs(self.local_path_pub,self.target_speed_pub,self)
            self.local_path_pub=self._d_normal_outputs.path;self.target_speed_pub=self._d_normal_outputs.speed
        # Keep this outermost.  A plan which began before the callback may
        # finish late; every motion output must still cross this shared lock.
        self._d_identity_outputs=IdentityHoldOutputs(
            self.local_path_pub,self.target_speed_pub,self._d_identity_hold)
        self.local_path_pub=self._d_identity_outputs.path
        self.target_speed_pub=self._d_identity_outputs.speed
        self._d_tracking_outputs=TrackingHoldOutputs(
            self.target_speed_pub,self._d_tracking_hold)
        self.target_speed_pub=self._d_tracking_outputs.speed
        self.declare_parameter('phase_d_reported_motion_time_enabled',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_prediction_time_basis','SOURCE_CLOCK_FORECAST_V1',ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_d_snapshot_wire_format','json',ParameterDescriptor(read_only=True))
        self.d_snapshot_wire_format=self.get_parameter('phase_d_snapshot_wire_format').value
        if self.d_snapshot_wire_format not in ('json',WIRE_BASIS):raise ValueError('Unsupported D atomic snapshot wire format')
        dynamic_avoid_speed=self.get_parameter('phase_f_dynamic_avoid_speed_kmh').value
        # The node owns ROS input admission. plan_with_deadline() drains raw,
        # tracking and rear latest-value queues once before its source budget
        # is chosen.  Giving the pure planner the same callback made it drain
        # a second DDS generation midway through that already-admitted
        # transaction, repeating snapshot decode and changing its evidence
        # basis. Standalone DynamicPlanner callers can still inject their own
        # input_admitter; the integrated owner deliberately supplies none.
        self.avoidance_planner=DynamicPlanner(old.network,config=old.config,weights=old.weights,body=old.body,route_provider=lambda:self._route_result,traffic_provider=lambda:self.traffic,coverage_provider=self.coverage,input_admitter=None,entry_speed_kmh=self.get_parameter('phase_d_entry_speed_kmh').value,lane_clearance_offsets_m=self.get_parameter('phase_d_lane_clearance_offsets_m').value,reported_time_enabled=self.get_parameter('phase_d_reported_motion_time_enabled').value,prediction_time_basis=self.get_parameter('phase_d_prediction_time_basis').value,approach_distance_m=self.get_parameter('phase_d_approach_distance_m').value,maximum_clearance_offset_m=self.get_parameter('phase_d_lane_clearance_maximum_offset_m').value,independent_warmup_geometry=self.get_parameter('phase_d_independent_warmup_geometry').value,native_global_handoff_m=self.get_parameter('phase_d_native_global_handoff_m').value,refresh_prepared_geometry_during_follow=self.get_parameter('phase_d_refresh_prepared_geometry_during_follow').value,cached_observation_properties=self.get_parameter('phase_d_cached_observation_properties').value,native_lane_clearance_headroom_m=self.get_parameter('phase_e_native_lane_clearance_headroom_m').value,stationary_body_envelope_enabled=self.get_parameter('phase_e_stationary_body_envelope_enabled').value,measured_steering_recovery_tolerance_rad=self.get_parameter('phase_e_measured_steering_recovery_tolerance_rad').value,early_road_offset_entry=self.get_parameter('phase_e_early_road_offset_entry').value,minimum_road_offset_transition_m=self.get_parameter('phase_e_minimum_road_offset_transition_m').value,road_offset_proof_speed_cap_kmh=self.get_parameter('phase_e_road_offset_proof_speed_cap_kmh').value,maximum_rear_traffic_speed_kmh=self.get_parameter('phase_f_max_rear_traffic_speed_kmh').value,mixed_traffic_normal_enabled=self.get_parameter('phase_f_mixed_traffic_normal_enabled').value,dynamic_avoid_speed_kmh=(None if dynamic_avoid_speed==0. else dynamic_avoid_speed),entry_command_speed_kmh=self.get_parameter('phase_f_entry_command_speed_kmh').value,obstacle_worker_cpu_affinity=proposal_affinity)
        if worker_affinity:
            shared=self.avoidance_planner._proposal_executor
            if maneuver_affinity!=proposal_affinity:
                self._d_maneuver_executor=ProcessPoolExecutor(max_workers=1,
                    mp_context=get_context('spawn'),
                    initializer=initialize_maneuver_worker,
                    initargs=(maneuver_affinity,))
                self._d_maneuver_warmup=self._d_maneuver_executor.submit(os.getpid)
                shared=self._d_maneuver_executor
            self._entry_search=type(self._entry_search)(executor=shared,
                budget_s=entry_budget,shutdown_executor=False)
            self._return_search=type(self._return_search)(executor=shared,
                budget_s=return_budget,shutdown_executor=False)
        if self._d_timing_trace is not None:self._d_timing_trace.install_methods()
        # Normal path/body safety owns the original main LiDAR clock.  It must
        # not wait for three-view vehicle tracking, whose roof/rear pairing and
        # motion fit are lateral-overtake evidence rather than raw collision
        # evidence.  Tracking remains a separate latest-value permission gate:
        # a late/unready snapshot can never authorize ENTRY, while the current
        # raw frame can still renew the fully checked native-lane command.
        self.destroy_subscription(self.sensor_status_sub)
        # Receive transport on the second executor worker, but mutate no
        # planner state there.  The serialized planning group consumes and
        # validates only the newest immutable frame before planning.  A long
        # GEOS transaction can therefore no longer leave a fresh DDS sample
        # waiting behind itself or race the guard midway through validation.
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        self._d_raw_sensor_inbox_lock=threading.Lock()
        self._d_raw_sensor_inbox=None
        self._d_raw_sensor_inbox_received=0
        self._d_raw_sensor_inbox_replaced=0
        self._d_raw_sensor_inbox_group=MutuallyExclusiveCallbackGroup()
        self.sensor_status_sub=self.create_subscription(
            String,'/perception/lidar_frame',self._queue_raw_sensor_frame,1,
            callback_group=self._d_raw_sensor_inbox_group)
        self.d_tracked_frame_sub=self.create_subscription(
            String,'/dynamic_overtake/tracked_main_frame',
            self.tracked_frame_callback,1)
        self.d_tracks_sub=self.create_subscription(String,'/dynamic_overtake/tracking_health',self.tracks,1)
        self.d_rear_sub=self.create_subscription(String,'/dynamic_overtake/rear_scene',self.rear_scene,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self._d_rear_request_pub=self.create_publisher(String,
            '/dynamic_overtake/rear_evidence_request',1)
        wakeup=self.get_parameter('phase_d_source_ready_wakeup').value
        if type(wakeup)is not bool:raise ValueError('D_SOURCE_READY_WAKEUP_REQUIRES_BOOLEAN')
        if wakeup:
            from .source_wakeup import SourceReadyWakeup
            self._d_source_wakeup=SourceReadyWakeup(self,self.plan,
                lambda:getattr(self,'_d_waiting_for_validation_source',False))
        # 리셋 중 NORMAL 메모리가 D 메모리로 교체되기 전의 상태를 읽지 않는다.
        # 기존 D 직렬 admission이 진단과 Planning·리셋에 함께 적용된다.
        self.runtime_pub=self.create_publisher(String,'/planning/phase_d_runtime',1);self.create_timer(1.,self.runtime)
        self.declare_parameter('d_planning_callback_scheduling','legacy',ParameterDescriptor(read_only=True))
        self.d_callback_admission=None
        scheduling=self.get_parameter('d_planning_callback_scheduling').value
        if scheduling=='serialized_priority_rpc':
            from .serialized_rpc import install
            self.d_callback_admission=install(self)
            if self._d_source_wakeup is not None:
                self._d_source_wakeup.bind_admission(
                    self.d_callback_admission)
        elif scheduling!='legacy':raise ValueError('Unsupported D planning callback scheduling')
    def destroy_node(self):
        try:return super().destroy_node()
        finally:
            executor=getattr(self,'_d_maneuver_executor',None)
            if executor is not None:
                executor.shutdown(wait=True,cancel_futures=True)
            trace=getattr(self,'_d_timing_trace',None)
            if trace is not None:trace.close()
    def _cancel_identity_work_locked(self):
        """Invalidate optional NORMAL work without changing the preserved FSM."""
        self._d_normal_transaction=False;self._d_pending_original=None
        self._d_follow_before_optional=False
        outputs=getattr(self,'_d_normal_outputs',None)
        if outputs is not None:outputs.discard()
        planner=getattr(self,'avoidance_planner',None)
        if planner is None:return
        planner._proposal_generation=getattr(planner,'_proposal_generation',0)+1
        pending=getattr(planner,'_proposal_future',None)
        if pending is not None:pending.cancel()
        planner._proposal_future=None
        if getattr(planner,'state',None)=='NORMAL':
            clear=getattr(planner,'_clear_proposed_selection',None)
            if clear is not None:clear()
    def _identity_hold_result_locked(self,reason='D_IDENTITY_AMBIGUOUS_HOLD'):
        planner=self.avoidance_planner
        result=dict(planner._result(),state='IDENTITY_HOLD',stage='IDENTITY_HOLD',
            blocked=True,active=False,points=(),speed_cap_kmh=0.,reason=reason,
            nonterminal_identity_hold=True,planner_state=planner.state,
            expected_empty_path=True)
        stop=Path();stop.header.frame_id='map';stop.header.stamp=self.get_clock().now().to_msg()
        # NormalOutputs must already be discarded.  The explicit target is
        # first; StopBeforeEmptyPathPublisher repeats zero immediately before
        # forwarding the unchanged empty Path to Control.
        self.target_speed_pub.publish(Float32(data=0.))
        self.local_path_pub.publish(stop)
        return result
    def _activate_identity_hold(self,flag,reason,snapshot=None,force_terminal=False):
        hold=self._d_identity_hold;planner=self.avoidance_planner
        terminal=bool(force_terminal or active_maneuver(planner))
        with hold.lock:
            # Publication is blocked before pending work is discarded.  Thus a
            # publisher either completes before this critical section and is
            # followed by STOP, or waits and is suppressed after activation.
            hold.activate(flag,reason,terminal=terminal,
                expected_owner_id=identity_owner_id(snapshot or {}),
                restart_required=bool(force_terminal))
            terminal=terminal or hold.terminal
            self._cancel_identity_work_locked()
            if terminal:
                stop_reason=(reason if force_terminal else
                    'D_IDENTITY_AMBIGUITY_'+planner.state)
                result=self.stop_for_safety(stop_reason)
            else:
                result=self._identity_hold_result_locked()
            self.publish_avoidance(result)
            return result
    def _repeat_identity_hold(self):
        hold=self._d_identity_hold
        with hold.lock:
            if not hold.active:return None
            if hold.terminal or active_maneuver(self.avoidance_planner):
                result=self.stop_for_safety(
                    self.avoidance_planner.reason or 'D_IDENTITY_AMBIGUITY_ACTIVE')
            else:result=self._identity_hold_result_locked()
            self.publish_avoidance(result)
            return result
    def _publish_tracking_hold_zero(self,value,origin):
        """Hold motion without mislabelling a fresh raw frame as a raw fault.

        Tracking readiness cannot renew or replace an original sensor clock.
        Conversely, a real same-source raw frame must not disappear merely
        because its derived motion estimate was conservatively rejected.  Zero
        is therefore published before that raw frame enters Planning; the
        existing planner keeps ``ready=False`` and grants no positive motion.
        """
        if not isinstance(value,dict) or value.get('ready') is True:return False
        state=self._d_tracking_hold;now=self.get_clock().now().nanoseconds
        planner=getattr(self,'avoidance_planner',None)
        stop_required=bool(planner is None or active_maneuver(planner) or
            planner.state!='NORMAL')
        with state.lock:
            # Close the outer publication gate before discarding pending work.
            # A publication either completed first and is followed by this
            # zero, or reaches the gate afterwards and is clamped to zero.
            state.activate(value,origin,now,
                stop_required=stop_required)
            self.traffic=dict(getattr(self,'traffic',{}),ready=False,
                reason=value.get('reason','D_TRACKING_SOURCE_UNAVAILABLE'),
                source_stamp_ns=value.get('source_stamp_ns'),
                tracker_session_id=value.get('tracker_session_id'))
            self._d_normal_transaction=False;self._d_pending_original=None
            outputs=getattr(self,'_d_normal_outputs',None)
            if outputs is not None:outputs.discard()
            if state.publication_blocked:
                self.target_speed_pub.publish(Float32(data=0.))
        return True
    def _begin_tracking_hold_validation(self,value):
        # A light health message can never release this gate.  The exact raw
        # frame has already entered SensorReadiness when this method is called;
        # the first complete plan stays clamped and only validates recovery.
        state=getattr(self,'_d_tracking_hold',None)
        return state.begin_atomic_validation(value) if state is not None else False
    def _reconcile_tracking_after_raw(self):
        """Reconcile a ready tracking result after its raw source is admitted.

        Raw perception and derived tracking use independent ROS subscriptions,
        so either callback may arrive first.  A tracking-first callback cannot
        validate recovery until SensorReadiness has admitted the corresponding
        raw clock; retry that one state transition here instead of forcing the
        planner to wait for another tracker cycle.
        """
        tracks=getattr(self,'_coherent_snapshot',None)
        guard=getattr(self,'sensor_guard',None)
        state=getattr(self,'_d_tracking_hold',None)
        if (not isinstance(tracks,dict) or tracks.get('ready') is not True
                or guard is None or guard.matched is None or state is None):
            return False
        now=self.get_clock().now().nanoseconds
        raw_source=guard.matched[0].get('source_stamp_ns')
        track_source=tracks.get('source_stamp_ns')
        if (type(raw_source)is not int or type(track_source)is not int
                or not 0<=raw_source-track_source<=600_000_000
                or guard.reason(now)):
            return False
        self._begin_tracking_hold_validation(tracks)
        with state.lock:
            if state.active:
                self.traffic=dict(tracks,ready=False,
                    reason='D_TRACKING_READY_BELOW_HOLD_WATERMARK')
                return False
            if (state.validation_required and
                    (track_source!=state.validation_source_ns or
                     tracks.get('tracker_session_id')!=state.validation_session)):
                self.traffic=dict(tracks,ready=False,
                    reason='D_TRACKING_READY_BELOW_VALIDATION_WATERMARK')
                return False
        self.traffic=tracks
        return True
    def _advance_identity_recovery(self,tracks):
        hold=self._d_identity_hold
        if not hold.active:return
        guard=getattr(self,'sensor_guard',None);now=self.get_clock().now().nanoseconds
        matched=guard.matched if guard is not None else None
        source=tracks.get('source_stamp_ns') if isinstance(tracks,dict) else None
        fresh=(matched is not None and tracks.get('ready') is True
            and matched[0].get('source_stamp_ns')==source
            and not guard.reason(now) and -.05<=(now-source)/1e9<=.6)
        speed=getattr(self,'latest_speed_kmh',None)
        stationary=(isinstance(speed,(int,float)) and not isinstance(speed,bool)
                    and math.isfinite(speed) and abs(speed)<=.2)
        if getattr(self,'_use_ego_status',False):
            receipt=getattr(self,'_ego_status_received_ns',None)
            timeout=min(getattr(guard,'timeout_ns',600_000_000),600_000_000)
            stationary=(stationary and type(receipt)is int
                        and 0<=now-receipt<=timeout)
        with hold.lock:
            released=hold.observe_clean(source,tracks,
                stationary=bool(fresh and stationary))
            if hold.terminal and self.avoidance_planner.state!='BLOCKED':
                result=self.stop_for_safety(hold.reason or
                    'D_IDENTITY_RECOVERY_TERMINAL')
                self.publish_avoidance(result)
                return
            if released:
                # The outer publisher remains closed through the preserved
                # three-fresh-pose validation.  Its first successful cycle is
                # deliberately still suppressed; only the next plan can move.
                self._sensor_resume_validation=True
                self._validation_pending_stamp_ns=self.latest_pose_stamp_ns
                self._validation_fresh_stamps.clear()
    def reset_avoidance(self,request,response):
        hold=getattr(self,'_d_identity_hold',None)
        if hold is None:return super().reset_avoidance(request,response)
        with hold.lock:
            if hold.restart_required:
                response.success=False
                response.message='identity integrity fault requires D stack restart with drive disabled'
                return response
            if hold.validation_required:
                response.success=False
                response.message='identity recovery validation still required'
                return response
            if hold.active and (not hold.terminal or not hold.recovery_ready):
                response.success=False
                response.message='fresh single-owner identity recovery required before reset'
                return response
            terminal=hold.active and hold.terminal
            result=super().reset_avoidance(request,response)
            if result.success:
                if terminal:
                    hold.release_terminal_for_reset()
                    self._sensor_resume_validation=True
                    self._validation_pending_stamp_ns=self.latest_pose_stamp_ns
                    self._validation_fresh_stamps.clear()
                else:hold.reset()
            return result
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
        # Reassert STOP immediately after all queues are drained.  HOLD cannot
        # be postponed by CPU reservation, optional work or source deferral.
        hold=getattr(self,'_d_identity_hold',None)
        if hold is not None and hold.active:
            return self._repeat_identity_hold()
        tracking_hold=getattr(self,'_d_tracking_hold',None)
        if (tracking_hold is not None and tracking_hold.active
                and tracking_hold.publication_blocked):
            with tracking_hold.lock:
                self.target_speed_pub.publish(Float32(data=0.))
                self._d_deadline_state=dict(
                    tracking_source_hold=True,
                    source_ns=tracking_hold.last_source_ns,
                    reason=tracking_hold.last_reason,
                    no_positive_permission=True)
            # Continue through the preserved planner.  Its ready=False branch
            # refreshes the committed/reference path at speed 0 without
            # advancing ENTRY/HOLD/RETURN; Control must not depend on an old
            # path merely because derived tracking is temporarily unusable.
        if (tracking_hold is not None and tracking_hold.validation_required
                and tracking_hold.publication_blocked):
            # The recovery plan below executes every preserved safety check,
            # but its path and positive target remain closed.  Motion can be
            # considered only by the following full plan.
            self.target_speed_pub.publish(Float32(data=0.))
        now=self.get_clock().now().nanoseconds;planner=self.avoidance_planner
        self._advance_rear_decode(
            getattr(planner,'dynamic',None) is not None or
            getattr(planner,'_proposal_future',None) is not None)
        phase=validation_phase(planner);costs=self._d_plan_costs[phase]
        dynamic=(getattr(planner,'dynamic',None) is not None or any(t.get('motion') in ('MOVING','UNKNOWN') for t in self.traffic.get('tracks',[])));follow_fallback=False;completed=False
        forced_follow=phase!='active' and getattr(self,'_d_follow_before_optional',False)
        # A NORMAL transaction is cancellable at its final source gate even
        # when the current tracking snapshot has no MOVING/UNKNOWN object.
        # Reserve its measured compute time too; otherwise a dense static
        # SceneMemory pass can start with less than the known NORMAL budget,
        # expire, and leave the previous command live until the watchdog.
        cancellable_normal=(getattr(planner,'dynamic',None) is None
            and planner.state=='NORMAL')
        if ((dynamic or cancellable_normal) and planner.state!='BLOCKED'
                and self.get_parameter('enable_drive').value):
            # An expensive positive validation may wait for its original CPU
            # reserve. An already invalid current motion-time gate must STOP
            # before that wait; it cannot keep an old motion command alive.
            if (phase=='active' and getattr(planner,'reported_time_enabled',False)
                    and not self.sensor_reason(now) and self._sensor_pause is None):
                matched=self.sensor_guard.matched
                reason=active_time_rejection(planner,self.traffic,
                    matched[0]['source_stamp_ns']if matched else None)
                time_hold_cycle=False
                if reason:
                    planner.begin_time_uncertainty_hold(reason,
                        self.traffic.get('source_stamp_ns'),
                        self.traffic.get('tracker_session_id'))
                    self.target_speed_pub.publish(Float32(data=0.))
                    time_hold_cycle=True
                    self._d_deadline_state=dict(
                        negative_time_gate_before_cpu_reservation=True,
                        now_ns=now,source_ns=self.traffic.get('source_stamp_ns'),
                        reason=reason,no_positive_permission=True)
                elif planner._time_uncertainty_hold_active:
                    self.target_speed_pub.publish(Float32(data=0.))
                    evidence=self.traffic.get('kinematic_time') or {}
                    # A bounded low-speed continuation can move only after a
                    # native three-source release.  It is never itself one of
                    # the three independent recovery measurements.
                    continuation=evidence.get('low_speed_continuation')
                    time_hold_cycle=(True if continuation is not None else
                        not planner.validate_time_uncertainty_recovery(
                            self.traffic.get('source_stamp_ns'),
                            self.traffic.get('tracker_session_id'),
                            evidence.get('recovery_validation_sources'),now))
            else:time_hold_cycle=False
            if time_hold_cycle:
                # Recovery is driven by exact original-source evidence.  Mark
                # this cycle as waiting before running the preserved zero-
                # speed plan so SourceReadyWakeup can schedule the next full
                # validation immediately when a newer coherent source lands.
                # The wakeup grants no motion; plan_with_deadline still runs
                # every unchanged time, sensor, path, body and traffic gate.
                self._d_waiting_for_validation_source=True
                budget=0.;defer=False;remaining=0.
            else:
                budget_now=time.monotonic()
                if forced_follow:
                    # FOLLOW still performs the complete NORMAL body/map/
                    # occupancy safety pass. It may omit optional lateral
                    # admission, but can never reserve less than the measured
                    # NORMAL baseline which dominates dense static scenes.
                    budget=max(self._d_plan_costs['follow'].estimate(budget_now),
                        self._d_plan_costs['normal'].estimate(budget_now))
                else:
                    budget=costs.estimate(budget_now)
                budget=active_source_budget(phase,budget,getattr(self,'_d_active_minimum_source_slack_s',0.))
                raw_normal_deadline=(phase!='active' and
                    (forced_follow or not dynamic or
                     (tracking_hold is not None and
                      tracking_hold.lateral_permission_blocked)))
                deadline_check=(should_defer_raw if raw_normal_deadline
                    else should_defer)
                defer,remaining=deadline_check(self,now,budget)
            self._d_deadline_state=dict(remaining_source_deadline_s=remaining,required_validation_budget_s=budget,deferred=defer,now_ns=now)
            self._d_deadline_state['deadline_basis']=(
                'RAW_NORMAL' if not time_hold_cycle and raw_normal_deadline
                else 'ALL_DERIVED')
            if time_hold_cycle:self._d_deadline_state.update(
                negative_time_gate_before_cpu_reservation=True,
                kinematic_time_hold=planner.time_uncertainty_hold_snapshot(),
                no_positive_permission=True)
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
                if phase=='active':
                    trace=getattr(self,'_d_timing_trace',None)
                    if trace is not None:trace.mark('active_validation_deferred',**self._d_deadline_state)
                    return
                if not dynamic:
                    # With no dynamic/admission work, disabling lateral
                    # admission does not make the NORMAL safety pass cheaper.
                    # Wait for an actually newer original instead of running
                    # the same full computation under the smaller FOLLOW
                    # estimate and predictably cancelling at the final gate.
                    self._d_deadline_state['normal_waits_for_fresh_source']=True
                    return
                # A costly optional lateral admission must not starve the
                # current lane's fully checked normal following command.
                budget_now=time.monotonic()
                follow_budget=max(
                    self._d_plan_costs['follow'].estimate(budget_now),
                    self._d_plan_costs['normal'].estimate(budget_now))
                defer_follow,follow_remaining=should_defer_raw(
                    self,now,follow_budget)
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
            if (tracking_hold is not None and
                    tracking_hold.lateral_permission_blocked):
                planner.lateral_admission_allowed=False
            result=PlanningNode.plan(self);completed=True
            if (hold is not None and hold.validation_required
                    and not self._sensor_resume_validation
                    and self._validation_pending_stamp_ns is None):
                # Outputs from this completing validation cycle were still
                # clamped/dropped.  The next full plan is the first one that
                # may publish motion, excluding an old in-flight result.
                hold.finish_validation()
            if (tracking_hold is not None
                    and tracking_hold.validation_required
                    and planner.state!='BLOCKED'
                    and not self._sensor_resume_validation
                    and self._validation_pending_stamp_ns is None):
                matched=self.sensor_guard.matched
                source=self.traffic.get('source_stamp_ns')
                session=self.traffic.get('tracker_session_id')
                raw_source=(matched[0].get('source_stamp_ns')
                    if matched is not None else None)
                if (self.traffic.get('ready') is True and
                        type(raw_source)is int and type(source)is int and
                        raw_source>=source and 0<=self.get_clock().now().nanoseconds-source<=600_000_000
                        and not self.sensor_reason(self.get_clock().now().nanoseconds)):
                    tracking_hold.finish_validation(source,session)
            return result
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
                # 원래 가드는 source age보다 frame_received_ns를 먼저 검사한다.
                # 같은 낡은 계산에서 INPUT_TIMEOUT이 먼저 나와도, 실제 연속
                # 원본이 큐에 있을 때만 계산을 폐기한다. 새 허가는 발행하지 않는다.
                or reason not in ('SENSOR_SOURCE_STALE','SENSOR_STATUS_STALE','SENSOR_INPUT_TIMEOUT')
                or planner is None or planner.state!='NORMAL' or getattr(planner,'dynamic',None) is not None):
            return reason
        message,transport_error=self._take_latest_d_raw_sensor_frame()
        if transport_error:
            self.stop_for_sensor(transport_error)
            return transport_error
        if message is None:return reason
        self._sensor_inbox_frames=getattr(self,'_sensor_inbox_frames',0)+1
        from .queued_source import contiguous_original
        status=self.sensor_guard.matched[0] if self.sensor_guard.matched else {}
        if contiguous_original(message,wire_format=self.d_snapshot_wire_format,
                source_ns=status.get('source_stamp_ns'),session=status.get('session_id'),
                now_ns=now_ns,fingerprint=implementation_sha256()):
            self._d_pending_original=message
            raise PlanningTransactionDeferred('D_EXPIRED_NORMAL_CANCEL_FOR_QUEUED_ORIGINAL')
        # Never swallow a taken fault, stale current frame, or out-of-order
        # source.  Admit it through the original guard, then judge that real
        # frame again.  If it is actually fresh, the old calculation is still
        # discarded: returning the pre-admission timeout here would otherwise
        # latch SENSOR_HOLD while stop_for_sensor() records the newly admitted
        # (fresh) frame, producing an internally contradictory false stop.
        self._d_normal_transaction=False
        self.sensor_frame_callback(message)
        admitted_reason=PlanningNode.sensor_reason(
            self,self.get_clock().now().nanoseconds)
        if not admitted_reason:
            raise PlanningTransactionDeferred(
                'D_EXPIRED_NORMAL_CANCEL_AFTER_DIRECT_ADMISSION')
        return admitted_reason
    def _queue_raw_sensor_frame(self,msg):
        received_ns=self.get_clock().now().nanoseconds
        with self._d_raw_sensor_inbox_lock:
            if self._d_raw_sensor_inbox is not None:
                self._d_raw_sensor_inbox_replaced+=1
            self._d_raw_sensor_inbox=(msg,received_ns)
            self._d_raw_sensor_inbox_received+=1
    def _take_d_raw_sensor_inbox(self):
        with self._d_raw_sensor_inbox_lock:
            value=self._d_raw_sensor_inbox
            self._d_raw_sensor_inbox=None
            return value
    def _take_latest_d_raw_sensor_frame(self):
        """Collapse callback mailbox and DDS KEEP_LAST to one newest original.

        A worker can take source N and wait for the GIL while a serialized
        safety callback directly takes and admits N+1.  When that delayed
        worker finally stores N, consuming the mailbox first would recreate
        old geometry after new geometry.  Compare the immutable producer
        stamps from both transport locations and keep only the newest.  An
        undecodable row is returned unchanged so normal admission fails
        closed; it is never hidden by this ordering optimization.
        """
        candidates=[]
        mailbox=getattr(self,'_take_d_raw_sensor_inbox',None)
        value=mailbox() if mailbox is not None else None
        if value is not None:candidates.append((0,value[0]))
        sub=getattr(self,'sensor_status_sub',None)
        if sub is not None:
            try:
                with sub.handle:
                    taken=sub.handle.take_message(sub.msg_type,sub.raw)
            except Exception:
                return None,'SENSOR_TRANSPORT_ERROR'
            if taken is not None:candidates.append((1,taken[0]))
        if not candidates:return None,''
        from .queued_source import original_identity
        identified=[];malformed=[]
        for priority,message in candidates:
            identity=original_identity(message,
                wire_format=self.d_snapshot_wire_format)
            if identity is None:malformed.append((priority,message))
            else:identified.append((identity[0],priority,identity[1],message))
        if malformed:
            # A malformed original is a current transport integrity failure,
            # not an optimization candidate.  Deliver it to SensorReadiness.
            return max(malformed,key=lambda row:row[0])[1],''
        source,_,session,message=max(identified,
            key=lambda row:(row[0],row[1]))
        matched=self.sensor_guard.matched if getattr(
            self,'sensor_guard',None) is not None else None
        if matched:
            current=matched[0]
            if (session==current.get('session_id') and
                    source<=current.get('source_stamp_ns',source-1)):
                # This is the delayed callback copy of an original already
                # superseded by direct admission.  A genuine current fault is
                # present in the newer producer frame's fault history.
                return None,''
        return message,''
    def _drain_external_atomic_sensor_inbox(self):
        message,transport_error=self._take_latest_d_raw_sensor_frame()
        if transport_error:
            self.stop_for_sensor(transport_error);return
        if message is None:return
        self._sensor_inbox_frames=getattr(self,'_sensor_inbox_frames',0)+1
        # SensorReadiness still checks producer, publish and source clocks
        # against the current ROS time; mailbox receipt never renews stale data.
        self.sensor_frame_callback(message)
    def drain_d_inputs(self):
        with self._d_input_lock:
            for name,callback in (('d_tracked_frame_sub',self.tracked_frame_callback),
                    ('d_tracks_sub',self.tracks),('d_rear_sub',self.rear_scene)):
                sub=getattr(self,name,None)
                if sub is None:continue
                with sub.handle:taken=sub.handle.take_message(sub.msg_type,sub.raw)
                if taken is not None:self._d_drained+=1;callback(taken[0])
    def sensor_frame_callback(self,msg):
        # Preserve PlanningNode's atomic raw-frame validation byte-for-byte.
        # The paired tracking callback below updates only traffic permission.
        # Direct unit/integration callers from the former joined transport may
        # still hand us a pair; split it in the same safe order (tracking gate
        # first, original raw admission second) without using that transport
        # in the live subscription.
        envelope=None
        try:
            envelope=json.loads(decode_snapshot(msg.data,expected=getattr(
                self,'d_snapshot_wire_format','json')))
            original,tracks=split_frame(envelope)
        except (ValueError,TypeError,KeyError):
            original=None;tracks=None
        if original is not None and ('d_tracking_snapshot' in envelope or
                'tracking_snapshot' in envelope):
            self.tracked_frame_callback(msg)
            result=PlanningNode.sensor_frame_callback(self,String(
                data=json.dumps(original,separators=(',',':'))))
            self._reconcile_tracking_after_raw()
            return result
        if isinstance(envelope,dict):
            status=envelope.get('status',{})
            if status.get('state') not in (None,'READY_EMPTY','READY_OBSTACLES'):
                hold=getattr(self,'_publish_tracking_hold_zero',None)
                if hold is not None:
                    hold(dict(source_stamp_ns=status.get('source_stamp_ns'),
                        tracker_session_id='perception:'+str(
                            status.get('session_id','')),ready=False,
                        reason='D_PERCEPTION_'+str(status.get('state'))),
                        'perception')
        result=PlanningNode.sensor_frame_callback(self,msg)
        self._reconcile_tracking_after_raw()
        return result
    def tracked_frame_callback(self,msg):
        try:
            envelope=json.loads(decode_snapshot(msg.data,expected=getattr(self,'d_snapshot_wire_format','json')));original,tracks=split_frame(envelope)
        except (ValueError,TypeError,KeyError):
            self.traffic={};self.stop_for_sensor('D_FRAME_TRACK_SNAPSHOT_INVALID');return
        flag=None;flag_error=None
        if tracks is not None:
            try:flag=validate_identity_flag(tracks,original['status']['source_stamp_ns'],original['status'])
            except (ValueError,TypeError,KeyError) as error:flag_error=error
        # Install the output gate under its lock before the original sensor
        # callback, wakeup, planner or health path can observe this source.
        if flag_error is not None:
            self._activate_identity_hold(None,'D_IDENTITY_FLAG_INVALID',tracks,
                force_terminal=True)
        elif flag is not None:
            self._activate_identity_hold(flag,'D_IDENTITY_AMBIGUOUS_HOLD',tracks)
        status=original.get('status',{})
        producer_fault=None
        if tracks is None and status.get('state') not in (None,'READY_EMPTY','READY_OBSTACLES'):
            # The tracking producer forwards the ORIGINAL perception fault even
            # when its transient-history guard still has an older usable pair.
            # Convert only its control permission into the existing outer HOLD;
            # source/status clocks below remain the untouched original frame.
            producer_fault=dict(
                source_stamp_ns=status.get('source_stamp_ns'),
                tracker_session_id='perception:'+str(status.get('session_id','')),
                published_ns=status.get('published_ns'),ready=False,
                reason='D_PERCEPTION_'+str(status.get('state')),
                original_sensor_state=status.get('state'),
                original_sensor_session_id=status.get('session_id'))
        previous_snapshot=getattr(self,'_coherent_snapshot',{})
        previous_session=(previous_snapshot.get('tracker_session_id')
            if isinstance(previous_snapshot,dict) and
            previous_snapshot.get('ready') is True else None)
        next_session=(tracks.get('tracker_session_id')
            if isinstance(tracks,dict) and tracks.get('ready') is True else None)
        tracking_gate=getattr(self,'_d_tracking_hold',None)
        tracking_permission_open=False
        if tracking_gate is not None:
            with tracking_gate.lock:
                tracking_permission_open=not tracking_gate.lateral_permission_blocked
        tracker_session_changed=bool(
            tracking_permission_open
            and isinstance(previous_session,str) and previous_session
            and isinstance(next_session,str) and next_session
            and previous_session!=next_session)
        self._coherent_snapshot=tracks or producer_fault or {};self.traffic=self._coherent_snapshot
        if tracks is not None:
            hold_zero=getattr(self,'_publish_tracking_hold_zero',None)
            if hold_zero is not None:
                if tracker_session_changed:
                    # A ready result from a new tracker process cannot inherit
                    # the previous process' positive motion permission.  Close
                    # the outer gate before admitting this raw frame, then let
                    # a strictly newer same-session atomic frame start the
                    # existing full-plan validation cycle.
                    hold_zero(dict(tracks,ready=False,
                        reason='D_TRACKER_SESSION_CHANGED'),
                        'atomic_session_change')
                else:hold_zero(tracks,'atomic')
        elif producer_fault is not None:
            hold_zero=getattr(self,'_publish_tracking_hold_zero',None)
            if hold_zero is not None:hold_zero(producer_fault,'perception')
        guard=getattr(self,'sensor_guard',None)
        now=(self.get_clock().now().nanoseconds if guard is not None else None)
        raw_source=(guard.matched[0].get('source_stamp_ns')
            if guard is not None and guard.matched is not None else None)
        track_source=(tracks.get('source_stamp_ns')
            if isinstance(tracks,dict) else None)
        if (tracks is not None and tracks.get('ready') is True
                and type(raw_source)is int and type(track_source)is int
                and 0<=raw_source-track_source<=600_000_000
                and not guard.reason(now)):
            begin=getattr(self,'_begin_tracking_hold_validation',None)
            if begin is not None:begin(tracks)
            tracking_hold=getattr(self,'_d_tracking_hold',None)
            candidate=(tracking_hold.validation_source_ns
                if tracking_hold is not None else None)
            superseded_validation=(tracking_hold is not None
                and tracking_hold.validation_required and candidate is not None
                and (type(track_source)is not int or track_source<candidate
                     or tracks.get('tracker_session_id')!=
                        tracking_hold.validation_session))
            if (tracking_hold is not None
                    and (tracking_hold.active or superseded_validation)):
                # This exact raw frame may legitimately advance freshness, but
                # a ready result below a newer unready-health watermark cannot
                # advance ENTRY/HOLD/RETURN or restore motion permission.
                self.traffic=dict(self.traffic,ready=False,
                    reason=('D_TRACKING_READY_BELOW_VALIDATION_WATERMARK'
                        if superseded_validation else
                        'D_TRACKING_READY_BELOW_HOLD_WATERMARK'))
        tracking_hold=getattr(self,'_d_tracking_hold',None)
        if (tracks is not None and tracks.get('ready') is True and
                tracking_hold is not None):
            with tracking_hold.lock:
                if tracking_hold.active:
                    self.traffic=dict(self.traffic,ready=False,
                        reason='D_TRACKING_READY_BELOW_HOLD_WATERMARK')
                elif (tracking_hold.validation_required and
                        (track_source!=tracking_hold.validation_source_ns or
                         tracks.get('tracker_session_id')!=
                            tracking_hold.validation_session)):
                    self.traffic=dict(self.traffic,ready=False,
                        reason='D_TRACKING_READY_BELOW_VALIDATION_WATERMARK')
        if tracks is None and original.get('status',{}).get('state','').startswith('READY') and (guard is None or not guard.reason(now)):
            # Raw freshness remains valid; close only derived tracking/lateral
            # permission.  NORMAL still executes current raw collision,
            # braking-distance and road-boundary checks.
            missing=dict(producer_fault or {},ready=False,
                reason='D_FRAME_TRACK_SNAPSHOT_MISSING')
            hold_zero=getattr(self,'_publish_tracking_hold_zero',None)
            if hold_zero is not None:hold_zero(missing,'tracked_frame')
        elif tracks is not None and flag is None and flag_error is None:
            advance=getattr(self,'_advance_identity_recovery',None)
            if advance is not None:advance(tracks)
        wakeup=getattr(self,'_d_source_wakeup',None)
        if (wakeup is not None and getattr(self,'_d_waiting_for_validation_source',False)
                and tracks is not None and tracks.get('ready') is True
                and guard is not None and guard.matched is not None
                and not guard.reason(self.get_clock().now().nanoseconds)):
            source=guard.matched[0]['source_stamp_ns']
            if wakeup.notify(source) and self._d_timing_trace is not None:
                self._d_timing_trace.mark('source_ready_wakeup_requested',message_source_ns=source)
    def tracks(self,msg):
        with self._d_input_lock:
            try:
                value=json.loads(msg.data)
                if value.get('implementation_sha256')!=implementation_sha256():raise ValueError('D tracking implementation mismatch')
                if value.get('published_ns',0)<=self._d_health_ns:return
                self._d_health_ns=value['published_ns'];matched=self.sensor_guard.matched
                identity_related=(FLAG_KEY in self._coherent_snapshot or FLAG_KEY in value)
                same_atomic_source=(value.get('source_stamp_ns')==
                    self._coherent_snapshot.get('source_stamp_ns') and matched is not None
                    and matched[0].get('source_stamp_ns')==value.get('source_stamp_ns'))
                # DDS does not order health and atomic topics against each
                # other.  A health row for a newer source waits for its atomic
                # snapshot; only a same-source disagreement is corruption.
                if (same_atomic_source and identity_related
                        and not health_identity_matches(self._coherent_snapshot,value)):
                    self._activate_identity_hold(None,'D_IDENTITY_HEALTH_MISMATCH',
                        self._coherent_snapshot,force_terminal=True)
                tracking_hold=getattr(self,'_d_tracking_hold',None)
                health_source=value.get('source_stamp_ns')
                coherent_source=self._coherent_snapshot.get('source_stamp_ns')
                same_session=(value.get('tracker_session_id')==
                    self._coherent_snapshot.get('tracker_session_id'))
                older_health=(not value.get('ready') and same_session
                    and type(health_source)is int and type(coherent_source)is int
                    and health_source<coherent_source)
                if older_health:
                    if tracking_hold is not None:
                        tracking_hold.note_stale_health(health_source)
                    return
                if (matched is not None
                        and health_matches_snapshot(matched[0],self._coherent_snapshot,value)
                        and not (tracking_hold is not None
                                 and tracking_hold.publication_blocked)):
                    self.traffic=self._coherent_snapshot
                elif not value.get('ready'):
                    self.traffic=dict(self.traffic,ready=False,reason=value.get('reason','D_TRACKING_HEALTH_UNAVAILABLE'))
                    hold_zero=getattr(self,'_publish_tracking_hold_zero',None)
                    if hold_zero is not None:hold_zero(value,'health')
            except (ValueError,TypeError):self.traffic={}
    def _advance_rear_decode(self,required):
        """Collect or queue optional lateral-permission evidence.

        No result grants motion here.  ``DynamicPlanner._rear_proof`` still
        applies every source-age, pose, road and ray predicate in the owner
        process.  Missing, delayed or failed worker output therefore remains
        fail-closed while NORMAL's main-LiDAR collision path stays live.
        """
        self._d_rear_request_pub.publish(String(data=json.dumps(dict(
            published_ns=self.get_clock().now().nanoseconds,
            required=bool(required)),separators=(',',':'))))
        future=self._d_rear_decode_future
        if future is not None and future.done():
            try:
                decoded=future.result()
                if (decoded.get('evidence_published_ns',0)>
                        self.rear.get('evidence_published_ns',0)):
                    self.rear=decoded
                    self.rear_history.update(decoded['rear_sensors'],
                        self.get_clock().now().nanoseconds,
                        self.traffic.get('tracker_session_id'))
                    self._d_rear_decode_completed+=1
            except Exception:
                self.rear_errors+=1;self.rear={}
            self._d_rear_decode_future=None
            future=None
        if not required or future is not None:return
        value=self._d_rear_wire
        published=(value or {}).get('published_ns',0)
        if (not value or published<=0 or
                published==self._d_rear_decode_source_ns):return
        executor=getattr(self.avoidance_planner,'_proposal_executor',None)
        if executor is None:return
        self._d_rear_decode_source_ns=published
        try:self._d_rear_decode_future=executor.submit(decode_scene,value)
        except Exception:
            self.rear_errors+=1;self.rear={}

    def rear_scene(self,msg):
        with self._d_input_lock:
            try:
                value=json.loads(msg.data)
                if value.get('implementation_sha256')!=implementation_sha256():raise ValueError('rear worker fingerprint mismatch')
                published=value.get('published_ns',0)
                if published>self._d_rear_wire_published_ns:
                    self._d_rear_wire=value
                    self._d_rear_wire_published_ns=published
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
        prediction_basis=self.get_parameter('phase_d_prediction_time_basis').value
        bounds_backend='ORIGINAL_ENVELOPE_BOUNDS'
        if self.get_parameter('phase_d_cached_observation_properties').value:
            from .geometry_bounds import BASIS
            bounds_backend=BASIS
        coverage=self.coverage();rear={k:v for k,v in coverage.items() if k not in ('rear_sensors','auxiliary_groups')}
        rear['sensors']=[{k:v for k,v in row.items() if k!='ray'}|dict(source_ns=row['ray'].source_ns) for row in coverage['rear_sensors']];rear['current_rear_footprints']=len(coverage['auxiliary_groups'])
        self.runtime_pub.publish(String(data=json.dumps(dict(mode='D_SOURCE_TIME_DYNAMIC_AND_PRESERVED_B_STATIC',callback_scheduling=self.get_parameter('d_planning_callback_scheduling').value,callback_admission=self.d_callback_admission.snapshot() if self.d_callback_admission is not None else None,obstacle_execution=self._d_obstacle_execution,implementation_sha256=implementation_sha256(),files=manifest(),rear_sensing=rear,rear_decode_errors=self.rear_errors,rear_decode=dict(on_demand=True,pending_published_ns=self._d_rear_wire_published_ns,inflight=self._d_rear_decode_future is not None,completed=self._d_rear_decode_completed),d_input_inbox_frames=self._d_drained,deadline_deferrals=self._d_deadline_deferrals,source_ready_wakeup=self._d_source_wakeup.snapshot() if self._d_source_wakeup is not None else None,source_retry_period_sec=getattr(self,'_d_source_retry_period_s',0.),active_minimum_source_slack_sec=getattr(self,'_d_active_minimum_source_slack_s',0.),waiting_for_validation_source=getattr(self,'_d_waiting_for_validation_source',False),deadline_state=self._d_deadline_state,optional_cancel_events=list(self._d_cancel_events),identity_hold=self._d_identity_hold.snapshot(),tracking_hold=self._d_tracking_hold.snapshot(),kinematic_time_hold=self.avoidance_planner.time_uncertainty_hold_snapshot(),bounded_past_pose=self._d_bounded_past_pose_contract,follow_required_before_next_optional_admission=self._d_follow_before_optional,tracking_source_ns=self.traffic.get('source_stamp_ns'),coherent_main_source_ns=self.sensor_guard.matched[0]['source_stamp_ns'] if self.sensor_guard.matched else None,d_coherent_observation_transaction=True,timing_trace_file=self._d_timing_trace.path if self._d_timing_trace is not None else '',timing_trace_error=self._d_timing_trace.error if self._d_timing_trace is not None else None,observation_memory_backend=memory_backend,observation_bounds_backend=bounds_backend,dynamic_completed=self.avoidance_planner.dynamic_completed,collision_solids_never_removed=True,prediction_time_basis=prediction_basis,actor_api_used=False))))

def main(args=None):
    import faulthandler,signal
    faulthandler.enable(all_threads=True)
    faulthandler.register(signal.SIGUSR2,all_threads=True)
    # Keep one worker available for serialized control services while a heavy
    # plan and the latest sensor callback occupy their separate groups.  State
    # mutation remains protected by the existing priority RPC serialization.
    rclpy.init(args=args);node=DynamicPlanningNode();executor=MultiThreadedExecutor(num_threads=3);executor.add_node(node)
    try:executor.spin()
    except KeyboardInterrupt:pass
    finally:executor.shutdown();node.destroy_node();rclpy.shutdown()
