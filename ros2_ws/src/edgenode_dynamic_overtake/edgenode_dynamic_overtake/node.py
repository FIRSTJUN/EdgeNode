"""D integration: independent rear evidence, preserved A/B/C source modules."""
import json
import math
import os
import threading
import time
from copy import copy
from collections import deque
from concurrent.futures import ProcessPoolExecutor,TimeoutError as FutureTimeoutError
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
from .deadline import (should_defer,should_defer_raw,should_defer_admission,
    admission_remaining_seconds,deadline_basis_for_phase,ValidationBudget,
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
    # Six CPUs let the integrated F stack keep two owner/ingress CPUs while
    # assigning independent rear, geometry, live-validation and proposal
    # execution.  Smaller D/E launches retain their previous split.
    worker_count=3 if len(ordered)>=6 else (2 if len(ordered)>=4 else 1)
    return ordered[:-worker_count],ordered[-worker_count:]


def split_obstacle_worker_affinity(cpus):
    """Give maneuver and dynamic geometry independent queues when possible."""
    ordered=tuple(cpus)
    if len(ordered)>=2:
        return ordered[:-1],ordered[-1:]
    return ordered,ordered


def split_maneuver_worker_affinity(cpus):
    """Keep current-source validation out of the geometry/search queue."""
    ordered=tuple(cpus)
    if len(ordered)>=2:
        return ordered[:1],ordered[1:]
    return ordered,ordered


def split_rear_decode_affinity(owner_cpus,fallback_cpus):
    """Reserve one Planning-set CPU for latency-critical rear ingress.

    Python Planning owns one serialized state transaction and cannot execute
    its bytecode on two CPUs at once.  On the measured four-core partition,
    keep one CPU for that owner and use the other for an independent rear
    decode process.  Smaller standalone partitions retain the owner set and
    share only the fallback CPU affinity, without changing any safety gate.
    """
    owner=tuple(owner_cpus);fallback=tuple(fallback_cpus)
    if len(owner)>=2:return owner[:-1],owner[-1:]
    return owner,fallback[:1]


def waiting_for_source_ready_validation(owner):
    """One scheduling predicate for both deferred owner validations.

    Neither condition grants permission.  A newer original or rear source
    only posts the existing serialized full-plan callback, which retains all
    source timestamps and reruns every safety gate.
    """
    tracking=getattr(owner,'_d_tracking_hold',None)
    return bool(getattr(owner,'_d_waiting_for_validation_source',False) or
        getattr(owner,'_d_rear_commit_wait_after_source_ns',None) is not None or
        (tracking is not None and tracking.validation_required))


def rear_commit_sources_ready(rear_watermark,rear_source,
        original_watermark,original_source):
    """Scheduling opens only after both physical input generations advance."""
    return (type(rear_watermark)is int and type(rear_source)is int and
        rear_source>rear_watermark and type(original_watermark)is int and
        type(original_source)is int and original_source>original_watermark)


def rear_decode_required_for_obstacle_work(planner,traffic):
    """Keep rear decode current while dynamic evidence may need admission."""
    return bool(getattr(planner,'dynamic',None) is not None or
        getattr(planner,'_proposal_future',None) is not None or
        getattr(planner,'_proposal_refresh_future',None) is not None or
        any(isinstance(track,dict) and track.get('motion') in (
            'MOVING','UNKNOWN') for track in (traffic or {}).get('tracks',())))


def set_owner_thread_affinity(cpus):
    """Pin existing DDS/ROS threads; later executor threads inherit this set."""
    selected=set(cpus);pinned=0
    for name in os.listdir('/proc/self/task'):
        try:
            os.sched_setaffinity(int(name),selected);pinned+=1
        except ProcessLookupError:
            pass
    return pinned


def rear_physical_epoch(value):
    """Return the limiting original source epoch of rear evidence.

    ``evidence_published_ns`` is only a transport heartbeat. It may advance
    while every physical ray is unchanged, so it must never wake a failed
    freshness transaction. The oldest original clock is the clock which can
    actually improve the final 0.6 s/0.4 s source reserve.
    """
    if not isinstance(value,dict):
        return None
    sources=[]
    auxiliary=value.get('auxiliary_source_ns')
    if type(auxiliary)is int:
        sources.append(auxiliary)
    rows=value.get('rear_sensors',value.get('sensors',()))
    for row in rows if isinstance(rows,(list,tuple)) else ():
        ray=row.get('ray') if isinstance(row,dict) else None
        source=(getattr(ray,'source_ns',None) if ray is not None else
            row.get('source_ns') if isinstance(row,dict) else None)
        if type(source)is int:
            sources.append(source)
    return min(sources) if sources else None


def rear_decode_key(value):
    """Identify immutable physical rear input, excluding its heartbeat.

    ``rear_scene`` republishes while a request is active even when none of
    the original clouds changed.  Decoding each new ``published_ns`` repeats
    base64/file verification and ``RaySupport`` construction, so the worker
    can lag behind the physical sensor epochs it is meant to protect.  Sensor
    source stamps plus the auxiliary epoch and fixed installation identity
    are the immutable input identity; the publication clock is deliberately
    absent.
    """
    if not isinstance(value,dict):
        return None
    rows=value.get('rear_sensors',value.get('sensors',()))
    sensors=[]
    for row in rows if isinstance(rows,(list,tuple)) else ():
        if not isinstance(row,dict):
            return None
        ray=row.get('ray')
        source=(getattr(ray,'source_ns',None) if ray is not None else
            row.get('source_ns'))
        if type(source)is not int:
            return None
        sensors.append((row.get('name'),source))
    auxiliary=value.get('auxiliary_source_ns')
    if type(auxiliary)is not int and not sensors:
        return None
    faults=value.get('fixed_sensor_faults',{})
    try:fault_key=json.dumps(faults,sort_keys=True,separators=(',',':'))
    except (TypeError,ValueError):return None
    return (auxiliary,bool(value.get('auxiliary_ready')),
        value.get('auxiliary_status_state'),
        value.get('fixed_sensor_snapshot_sha256'),fault_key,
        tuple(sorted(sensors,key=lambda row:(str(row[0]),row[1]))))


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
            # Immutable proposal preparation grants no lateral permission and
            # depends only on the same current raw safety pass as NORMAL.
            'preparation':ValidationBudget(base_source_reserve,
                base_source_reserve),
            # Owner-side ENTRY admission is short but consumes live rear
            # evidence.  Keep it separate from both proposal preparation and
            # the longer NORMAL scheduling-tail reserve.
            'admission':ValidationBudget(.24,.22),
            'active':ValidationBudget(.20,.22),
            'follow':ValidationBudget(base_source_reserve,
                base_source_reserve)}
        # Final rear ray sweep is the only work between acquiring an exact
        # rear epoch and its unchanged 0.4 s active-reserve commit. Keep its
        # measured cost separate from the much larger full admission budget,
        # which cannot fit inside the 0.6 s source lifetime by construction.
        # Before the first complete positive sweep there is no measured cost.
        # Bootstrap with only ValidationBudget's existing 20 ms scheduler
        # tail.  A guessed 10 ms physical cost created a circular starvation:
        # a real 423 ms source reserve could not start the proof, so its actual
        # cost could never be learned.  This is scheduling only; the exact
        # unchanged 0.4 s post-sweep commit check still grants or rejects
        # motion.  The first positive sweep immediately replaces zero with
        # its measured runtime (plus the same scheduler tail).
        self._d_final_rear_cost=ValidationBudget(0.,0.)
        self._d_deadline_deferrals=0;self._d_deadline_state={}
        self._d_follow_before_optional=False;self._d_cancel_events=deque(maxlen=16)
        self._coherent_snapshot={};self._d_health_ns=0
        self._d_identity_hold=IdentityHoldState()
        self.traffic={};self.rear={};self.rear_history=RearHistory();self.rear_errors=0;self._d_input_lock=threading.RLock();self._d_drained=0
        # Rear rays are optional lateral-permission evidence, not NORMAL
        # forward-collision input.  Their independent ROS callback queues the
        # newest immutable wire on an isolated process worker; Planning alone
        # adopts the decoded mailbox into rear/history.  File verification and
        # RaySupport construction must not take the Planning process GIL while
        # a live NORMAL/admission transaction is consuming its source budget.
        self._d_rear_wire=None;self._d_rear_wire_published_ns=0
        self._d_rear_wire_fault=False;self._d_rear_wire_lock=threading.Lock()
        self._d_rear_decode_future=None;self._d_rear_decode_key=None
        self._d_rear_decode_completed=0;self._d_rear_decode_required=False
        self._d_rear_decode_lock=threading.RLock()
        self._d_rear_decode_condition=threading.Condition(
            self._d_rear_decode_lock)
        self._d_rear_decoded_inbox=None;self._d_rear_ingress_decoding=False
        self._d_rear_decode_executor=None
        self._d_rear_handoff_lease=None
        # A failed final reserve check waits for a strictly newer decoded rear
        # epoch.  NORMAL safety planning remains live during that wait; the
        # expensive lateral owner transaction is not repeated on evidence
        # which can only get older.
        self._d_rear_commit_wait_after_source_ns=None
        self._d_rear_commit_wait_after_original_source_ns=None
        self._d_tracking_hold=TrackingHoldState()
        self._d_tracking_stop_ingress_lock=threading.Lock()
        self._d_tracking_stop_ingress_ns=0
        self._d_tracking_stop_ingress_received=0
        self._d_tracking_stop_ingress_zeroes=0
        self._d_tracking_stop_ingress_stale=0
        super().__init__();old=self.avoidance_planner;old.close()
        self.declare_parameter('phase_d_obstacle_worker_cpu_isolation',False,
            ParameterDescriptor(read_only=True))
        isolate_workers=self.get_parameter(
            'phase_d_obstacle_worker_cpu_isolation').value
        if type(isolate_workers)is not bool:
            raise ValueError('D obstacle worker isolation flag must be boolean')
        worker_affinity=();owner_affinity=tuple(sorted(os.sched_getaffinity(0)))
        maneuver_affinity=proposal_affinity=rear_decode_affinity=()
        geometry_affinity=live_validation_affinity=()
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
            geometry_affinity,live_validation_affinity=\
                split_maneuver_worker_affinity(maneuver_affinity)
            owner_affinity,rear_decode_affinity=split_rear_decode_affinity(
                owner_affinity,maneuver_affinity)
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
            geometry_cpu_affinity=list(geometry_affinity),
            live_validation_cpu_affinity=list(live_validation_affinity),
            proposal_cpu_affinity=list(proposal_affinity),
            rear_decode_cpu_affinity=list(rear_decode_affinity),
            owner_threads_pinned=owner_threads,
            shared_geometry_workers=bool(worker_affinity) and
                geometry_affinity==proposal_affinity,
            shared_live_validation_worker=bool(worker_affinity) and
                live_validation_affinity==geometry_affinity)
        self._d_maneuver_executor=None
        self._d_live_validation_executor=None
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
        # Keep a direct handle solely for the independent tracking STOP
        # interlock. All ordinary Planning output continues through the
        # staged identity/tracking wrappers below.
        self._d_tracking_emergency_speed_pub=self.target_speed_pub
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
        self.avoidance_planner=DynamicPlanner(old.network,config=old.config,weights=old.weights,body=old.body,route_provider=lambda:self._route_result,traffic_provider=lambda:self.traffic,coverage_provider=self.coverage,input_admitter=None,rear_commit_admitter=self._commit_rear_ready,rear_evidence_refresher=self._refresh_rear_for_final_proof,rear_evidence_cost_observer=self._record_final_rear_proof_cost,entry_speed_kmh=self.get_parameter('phase_d_entry_speed_kmh').value,lane_clearance_offsets_m=self.get_parameter('phase_d_lane_clearance_offsets_m').value,reported_time_enabled=self.get_parameter('phase_d_reported_motion_time_enabled').value,prediction_time_basis=self.get_parameter('phase_d_prediction_time_basis').value,approach_distance_m=self.get_parameter('phase_d_approach_distance_m').value,maximum_clearance_offset_m=self.get_parameter('phase_d_lane_clearance_maximum_offset_m').value,independent_warmup_geometry=self.get_parameter('phase_d_independent_warmup_geometry').value,native_global_handoff_m=self.get_parameter('phase_d_native_global_handoff_m').value,refresh_prepared_geometry_during_follow=self.get_parameter('phase_d_refresh_prepared_geometry_during_follow').value,cached_observation_properties=self.get_parameter('phase_d_cached_observation_properties').value,native_lane_clearance_headroom_m=self.get_parameter('phase_e_native_lane_clearance_headroom_m').value,stationary_body_envelope_enabled=self.get_parameter('phase_e_stationary_body_envelope_enabled').value,measured_steering_recovery_tolerance_rad=self.get_parameter('phase_e_measured_steering_recovery_tolerance_rad').value,early_road_offset_entry=self.get_parameter('phase_e_early_road_offset_entry').value,minimum_road_offset_transition_m=self.get_parameter('phase_e_minimum_road_offset_transition_m').value,road_offset_proof_speed_cap_kmh=self.get_parameter('phase_e_road_offset_proof_speed_cap_kmh').value,maximum_rear_traffic_speed_kmh=self.get_parameter('phase_f_max_rear_traffic_speed_kmh').value,mixed_traffic_normal_enabled=self.get_parameter('phase_f_mixed_traffic_normal_enabled').value,dynamic_avoid_speed_kmh=(None if dynamic_avoid_speed==0. else dynamic_avoid_speed),entry_command_speed_kmh=self.get_parameter('phase_f_entry_command_speed_kmh').value,speed_recovery_acceleration_mps2=getattr(self,'_speed_recovery_acceleration_mps2',2.),active_source_reserve_s=self._d_active_minimum_source_slack_s,obstacle_worker_cpu_affinity=proposal_affinity)
        if self._fixed_static_scenario_manifest:
            self.avoidance_planner.load_fixed_scenarios(
                self._fixed_static_scenario_manifest)
        if worker_affinity:
            geometry=self.avoidance_planner._proposal_executor
            if geometry_affinity!=proposal_affinity:
                self._d_maneuver_executor=ProcessPoolExecutor(max_workers=1,
                    mp_context=get_context('spawn'),
                    initializer=initialize_maneuver_worker,
                    initargs=(geometry_affinity,
                        copy(self.avoidance_planner)))
                self._d_maneuver_warmup=self._d_maneuver_executor.submit(os.getpid)
                geometry=self._d_maneuver_executor
            live=geometry
            if live_validation_affinity!=geometry_affinity:
                self._d_live_validation_executor=ProcessPoolExecutor(
                    max_workers=1,mp_context=get_context('spawn'),
                    initializer=initialize_maneuver_worker,
                    initargs=(live_validation_affinity,
                        copy(self.avoidance_planner)))
                self._d_live_validation_warmup=\
                    self._d_live_validation_executor.submit(os.getpid)
                live=self._d_live_validation_executor
            # Immutable geometry/search and exact-current-source path/PP
            # validation have independent bounded queues. A long regeneration
            # can no longer starve the validation needed for the finite
            # passing window; neither worker can publish motion permission.
            self.avoidance_planner._geometry_executor=geometry
            self.avoidance_planner._live_validation_executor=live
            self._entry_search=type(self._entry_search)(executor=geometry,
                budget_s=entry_budget,shutdown_executor=False)
            self._return_search=type(self._return_search)(executor=geometry,
                budget_s=return_budget,shutdown_executor=False)
        # Rear decoding is sensor ingress work. Isolated launches give it a
        # dedicated process/queue; standalone launches retain the prior
        # shared fallback without changing their CPU topology.
        if isolate_workers:
            # Rear evidence is latency-critical sensor ingress, not optional
            # maneuver geometry.  A dedicated process/queue prevents a long
            # ENTRY/RETURN search from delaying its file verification and
            # RaySupport construction.  Its disjoint CPU also prevents that
            # work from pre-empting the serialized Planning owner.
            self._d_rear_decode_executor=ProcessPoolExecutor(max_workers=1,
                mp_context=get_context('spawn'),
                initializer=initialize_maneuver_worker,
                initargs=(rear_decode_affinity,))
            self._d_rear_decode_executor_owned=True
            self._d_rear_decode_warmup=self._d_rear_decode_executor.submit(
                os.getpid)
        else:
            self._d_rear_decode_executor=(self._d_maneuver_executor or
                self.avoidance_planner._proposal_executor)
            self._d_rear_decode_executor_owned=False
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
        self._d_tracking_stop_ingress_group=MutuallyExclusiveCallbackGroup()
        self._d_rear_wire_group=MutuallyExclusiveCallbackGroup()
        self.sensor_status_sub=self.create_subscription(
            String,'/perception/lidar_frame',self._queue_raw_sensor_frame,1,
            callback_group=self._d_raw_sensor_inbox_group)
        self.d_tracked_frame_sub=self.create_subscription(
            String,'/dynamic_overtake/tracked_main_frame',
            self.tracked_frame_callback,1)
        self.d_tracks_sub=self.create_subscription(String,'/dynamic_overtake/tracking_health',self.tracks,1)
        # This duplicate subscription mutates no planner/traffic state.  It
        # only closes the shared positive-speed gate and emits zero before a
        # long serialized plan can delay the ordinary health callback.  The
        # original subscription above remains the sole state owner and may
        # reopen raw NORMAL only after the in-flight plan has finished.
        self._d_tracking_stop_sub=self.create_subscription(
            String,'/dynamic_overtake/tracking_health',
            self._tracking_health_stop_ingress,1,
            callback_group=self._d_tracking_stop_ingress_group)
        self.d_rear_sub=self.create_subscription(String,
            '/dynamic_overtake/rear_scene',self.rear_scene,
            QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT),
            callback_group=self._d_rear_wire_group)
        self._d_rear_request_pub=self.create_publisher(String,
            '/dynamic_overtake/rear_evidence_request',1)
        wakeup=self.get_parameter('phase_d_source_ready_wakeup').value
        if type(wakeup)is not bool:raise ValueError('D_SOURCE_READY_WAKEUP_REQUIRES_BOOLEAN')
        if wakeup:
            from .source_wakeup import SourceReadyWakeup
            self._d_source_wakeup=SourceReadyWakeup(self,self.plan,
                lambda:waiting_for_source_ready_validation(self))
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
            rear=getattr(self,'_d_rear_decode_executor',None)
            if (rear is not None and
                    getattr(self,'_d_rear_decode_executor_owned',False)):
                rear.shutdown(wait=True,cancel_futures=True)
            executor=getattr(self,'_d_maneuver_executor',None)
            if executor is not None:
                executor.shutdown(wait=True,cancel_futures=True)
            live=getattr(self,'_d_live_validation_executor',None)
            if live is not None:
                live.shutdown(wait=True,cancel_futures=True)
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
        refresh=getattr(planner,'_proposal_refresh_future',None)
        if refresh is not None:refresh.cancel()
        owner_regeneration=getattr(
            planner,'_owner_regeneration_future',None)
        if owner_regeneration is not None:owner_regeneration.cancel()
        planner._proposal_future=None
        planner._proposal_refresh_future=None
        planner._proposal_refresh_map_context=None
        planner._owner_regeneration_future=None
        planner._owner_regeneration_context=None
        self._d_rear_commit_wait_after_source_ns=None
        self._d_rear_commit_wait_after_original_source_ns=None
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
    def _tracking_motion_stop_required(self):
        """Keep raw-NORMAL motion separate from derived lateral permission."""
        planner=getattr(self,'avoidance_planner',None)
        return bool(planner is None or active_maneuver(planner) or
            planner.state!='NORMAL')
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
        stop_required=self._tracking_motion_stop_required()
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
    def _tracking_health_stop_ingress(self,msg):
        """Publish fail-closed zero without waiting for Planning ownership.

        The serialized ``tracks`` callback still performs every identity,
        source-order and raw-NORMAL decision.  This ingress path merely
        prevents a positive command from surviving while that callback waits
        behind optional GEOS/rollout work; it never grants motion or changes
        the planner's traffic snapshot.
        """
        now=self.get_clock().now().nanoseconds
        try:
            value=json.loads(msg.data)
            if value.get('implementation_sha256')!=implementation_sha256():
                raise ValueError('D tracking implementation mismatch')
            published=value.get('published_ns')
            if type(published)is not int:raise ValueError(
                'D tracking health published clock missing')
        except (ValueError,TypeError,AttributeError):
            value=dict(ready=False,source_stamp_ns=None,
                tracker_session_id=None,
                reason='D_TRACKING_HEALTH_INVALID')
            published=now
        with self._d_tracking_stop_ingress_lock:
            if published<=self._d_tracking_stop_ingress_ns:return
            self._d_tracking_stop_ingress_ns=published
            self._d_tracking_stop_ingress_received+=1
        if value.get('ready') is True:return
        coherent=getattr(self,'_coherent_snapshot',{})
        source=value.get('source_stamp_ns')
        coherent_source=(coherent.get('source_stamp_ns')
            if isinstance(coherent,dict) else None)
        same_session=(isinstance(coherent,dict) and
            value.get('tracker_session_id')==
                coherent.get('tracker_session_id'))
        if (same_session and type(source)is int and
                type(coherent_source)is int and source<coherent_source):
            self._d_tracking_stop_ingress_stale+=1
            return
        state=self._d_tracking_hold
        with state.lock:
            stop_required=self._tracking_motion_stop_required()
            state.activate(value,'health_ingress',now,
                stop_required=stop_required)
            # Publish directly to the original target topic.  A concurrently
            # finishing plan still crosses TrackingHoldOutputs under this same
            # lock and is therefore clamped to zero.
            if state.publication_blocked:
                self._d_tracking_emergency_speed_pub.publish(Float32(data=0.))
                self._d_tracking_stop_ingress_zeroes+=1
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
            rear_decode_required_for_obstacle_work(planner,self.traffic))
        dynamic=(getattr(planner,'dynamic',None) is not None or any(t.get('motion') in ('MOVING','UNKNOWN') for t in self.traffic.get('tracks',[])))
        phase=validation_phase(planner)
        if phase=='normal' and dynamic:phase='preparation'
        elif phase=='normal' and getattr(planner,'_proposal_future',None) is not None:
            phase='preparation'
        costs=self._d_plan_costs[phase];follow_fallback=False;completed=False
        preparation_only=phase=='preparation'
        wait_after=getattr(
            self,'_d_rear_commit_wait_after_source_ns',None)
        wait_after_original=getattr(
            self,'_d_rear_commit_wait_after_original_source_ns',None)
        rear_source=rear_physical_epoch(getattr(self,'rear',{}))
        matched=getattr(self.sensor_guard,'matched',None)
        original_source=(matched[0].get('source_stamp_ns')
            if matched is not None else None)
        paired_sources_ready=rear_commit_sources_ready(
            wait_after,rear_source,wait_after_original,original_source)
        rear_commit_wait=(phase=='admission' and type(wait_after)is int and
            not paired_sources_ready)
        if wait_after is not None and phase!='admission':
            self._d_rear_commit_wait_after_source_ns=None
            self._d_rear_commit_wait_after_original_source_ns=None
        elif (phase=='admission' and type(wait_after)is int and
                paired_sources_ready):
            # A newer rear epoch alone used to consume the same original
            # generation before its callback arrived.  Open scheduling only
            # when both physical inputs advanced; every live proof still runs.
            self._d_rear_commit_wait_after_source_ns=None
            self._d_rear_commit_wait_after_original_source_ns=None
            rear_commit_wait=False
        forced_follow=(phase!='active' and
            (getattr(self,'_d_follow_before_optional',False) or
             rear_commit_wait))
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
                    evidence=self.traffic.get('kinematic_time') or {}
                    # A bounded continuation is never one of the three native
                    # release measurements.  It may, however, run the complete
                    # active plan on the already committed path so the existing
                    # 5 km/h cap can make the fixed native window observable
                    # again.  Any deferral or failed live gate leaves the
                    # previously published zero target in force.
                    continuation=evidence.get('low_speed_continuation')
                    if continuation is not None:
                        time_hold_cycle=False
                    else:
                        time_hold_cycle=not planner.validate_time_uncertainty_recovery(
                            self.traffic.get('source_stamp_ns'),
                            self.traffic.get('tracker_session_id'),
                            evidence.get('recovery_validation_sources'),now)
                        if time_hold_cycle:
                            self.target_speed_pub.publish(Float32(data=0.))
            else:time_hold_cycle=False
            if (not time_hold_cycle and phase=='active' and
                    DynamicPlanningNode._rear_decode_handoff_pending(
                        self,now)):
                self._d_waiting_for_validation_source=True
                self._d_deadline_deferrals+=1
                self._d_deadline_state=dict(
                    rear_decode_handoff_pending=True,
                    no_new_motion_path_or_positive_speed=True,
                    now_ns=now,
                    handoff_deadline_ns=self._d_rear_handoff_lease[
                        'deadline_ns'])
                return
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
                    (preparation_only or forced_follow or not dynamic or
                     (tracking_hold is not None and
                      tracking_hold.lateral_permission_blocked)))
                deadline_basis=deadline_basis_for_phase(
                    phase,raw_normal_deadline)
                deadline_check={'raw':should_defer_raw,
                    'admission':should_defer_admission,
                    'all':should_defer}[deadline_basis]
                defer,remaining=deadline_check(self,now,budget)
            self._d_deadline_state=dict(remaining_source_deadline_s=remaining,required_validation_budget_s=budget,deferred=defer,now_ns=now)
            self._d_deadline_state['deadline_basis']=(
                'ADMISSION_RAW_TRAFFIC_FINAL_REAR_RECHECK' if
                    not time_hold_cycle and phase=='admission' else
                'RAW_NORMAL' if not time_hold_cycle and raw_normal_deadline
                else 'ALL_DERIVED')
            if time_hold_cycle:self._d_deadline_state.update(
                negative_time_gate_before_cpu_reservation=True,
                kinematic_time_hold=planner.time_uncertainty_hold_snapshot(),
                no_positive_permission=True)
            matched=self.sensor_guard.matched
            self._d_deadline_state['input_sources_ns']=dict(main=matched[0]['source_stamp_ns'] if matched else None,pose=self.latest_pose_stamp_ns,traffic=self.traffic.get('source_stamp_ns'),auxiliary=self.rear.get('auxiliary_source_ns'),rays=[(r['name'],r['ray'].source_ns) for r in self.rear.get('rear_sensors',[])])
            if rear_commit_wait:
                self._d_deadline_state.update(
                    rear_commit_wait_after_source_ns=wait_after,
                    rear_commit_wait_after_original_source_ns=
                        wait_after_original,
                    rear_commit_current_source_ns=rear_source,
                    rear_commit_current_original_source_ns=original_source,
                    current_lane_full_safety_plan=True,
                    lateral_admission_skipped=True)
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
            if preparation_only:
                # A worker may finish between phase classification and this
                # call.  Keep this transaction preparation-only; the next
                # cycle must reacquire fresh rear evidence before ENTRY.
                planner.preparation_only=True
            result=PlanningNode.plan(self);completed=True
            coverage_provider=getattr(self,'coverage',None)
            if (phase=='active' and planner.dynamic is not None and
                    planner.state!='BLOCKED' and
                    coverage_provider is not None):
                DynamicPlanningNode._remember_rear_handoff(
                    self,coverage_provider(),
                    self.get_clock().now().nanoseconds)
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
            planner.preparation_only=False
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
                    ('d_tracks_sub',self.tracks)):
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
        if (wakeup is not None and waiting_for_source_ready_validation(self)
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
        lock=getattr(self,'_d_rear_decode_lock',None)
        if lock is None:return self._advance_rear_decode_unlocked(required)
        with lock:return self._advance_rear_decode_unlocked(required)
    def _adopt_rear_decoded_unlocked(self,decoded):
        if (not isinstance(decoded,dict) or
                decoded.get('evidence_published_ns',0)<=
                self.rear.get('evidence_published_ns',0)):
            return False
        self.rear=decoded
        self.rear_history.update(decoded['rear_sensors'],
            self.get_clock().now().nanoseconds,
            self.traffic.get('tracker_session_id'))
        self._d_rear_decode_completed+=1
        wait_after=getattr(
            self,'_d_rear_commit_wait_after_source_ns',None)
        source_epoch=rear_physical_epoch(decoded)
        wakeup=getattr(self,'_d_source_wakeup',None)
        if (type(wait_after)is int and type(source_epoch)is int
                and source_epoch>wait_after and wakeup is not None):
            # Trigger only the existing serialized Planning owner; adopting
            # fresh evidence still grants no lateral or motion permission.
            wakeup.notify(source_epoch,channel='rear')
        return True
    def _advance_rear_decode_unlocked(self,required):
        """Collect or queue optional lateral-permission evidence.

        No result grants motion here.  ``DynamicPlanner._rear_proof`` still
        applies every source-age, pose, road and ray predicate in the owner
        process.  Missing, delayed or failed worker output therefore remains
        fail-closed while NORMAL's main-LiDAR collision path stays live.
        """
        self._d_rear_decode_required=bool(required)
        self._d_rear_request_pub.publish(String(data=json.dumps(dict(
            published_ns=self.get_clock().now().nanoseconds,
            required=bool(required)),separators=(',',':'))))
        decoded=getattr(self,'_d_rear_decoded_inbox',None)
        if decoded is not None:
            self._d_rear_decoded_inbox=None
            self._adopt_rear_decoded_unlocked(decoded)
        future=self._d_rear_decode_future
        if future is not None and future.done():
            try:
                decoded=future.result()
                self._adopt_rear_decoded_unlocked(decoded)
            except Exception:
                self.rear_errors+=1;self.rear={}
            self._d_rear_decode_future=None
            future=None
        if not required or future is not None:return
        wire_lock=getattr(self,'_d_rear_wire_lock',None)
        if wire_lock is None:value=self._d_rear_wire
        else:
            with wire_lock:value=self._d_rear_wire
        key=rear_decode_key(value)
        if key is None or key==self._d_rear_decode_key:return
        executor=(getattr(self,'_d_rear_decode_executor',None) or
            getattr(self.avoidance_planner,'_proposal_executor',None))
        if executor is None:return
        self._d_rear_decode_key=key
        try:self._d_rear_decode_future=executor.submit(decode_scene,value)
        except Exception:
            self.rear_errors+=1;self.rear={}

    def rear_scene(self,msg):
        try:
            value=json.loads(msg.data)
            if value.get('implementation_sha256')!=implementation_sha256():
                raise ValueError('rear worker fingerprint mismatch')
            published=value.get('published_ns',0)
            if type(published)is not int or published<=0:
                raise ValueError('rear worker publication time invalid')
        except (ValueError,TypeError,KeyError,OSError):
            lock=getattr(self,'_d_rear_wire_lock',None)
            if lock is None:self._d_rear_wire_fault=True
            else:
                with lock:self._d_rear_wire_fault=True
            self.rear_errors+=1
            return
        lock=getattr(self,'_d_rear_wire_lock',None)
        accepted=False
        if lock is None:
            if published>self._d_rear_wire_published_ns:
                self._d_rear_wire=value
                self._d_rear_wire_published_ns=published
                self._d_rear_wire_fault=False
                accepted=True
        else:
            with lock:
                if published>self._d_rear_wire_published_ns:
                    self._d_rear_wire=value
                    self._d_rear_wire_published_ns=published
                    self._d_rear_wire_fault=False
                    accepted=True
        if accepted and getattr(self,'_d_rear_decode_required',False):
            self._queue_rear_decode_from_ingress(value)
    def _queue_rear_decode_from_ingress(self,value):
        """Queue immutable rear decode outside the Planning process GIL.

        Only ``_advance_rear_decode`` adopts the mailbox into ``rear`` and
        history.  The ROS callback therefore grants no safety permission and
        performs no ray-file verification or ``RaySupport`` construction.
        Those CPU operations run in the already isolated maneuver worker;
        completion only fills a private immutable mailbox and wakes the same
        serialized owner that reruns every source-age and physical proof.
        """
        lock=getattr(self,'_d_rear_decode_lock',None)
        if lock is None:return False
        with lock:
            key=rear_decode_key(value)
            if (key is None or key==getattr(
                    self,'_d_rear_decode_key',None)):
                return False
            future=getattr(self,'_d_rear_decode_future',None)
            if future is not None:
                # ``rear_scene`` already retained this newer KEEP_LAST wire.
                # The owner submits it after collecting the in-flight result;
                # never queue an unbounded process backlog.
                return False
            executor=(getattr(self,'_d_rear_decode_executor',None) or
                getattr(getattr(self,'avoidance_planner',None),
                    '_proposal_executor',None))
            if executor is None:return False
            self._d_rear_decode_key=key
            self._d_rear_ingress_decoding=True
            try:future=executor.submit(decode_scene,value)
            except Exception:
                self.rear_errors+=1
                self._d_rear_ingress_decoding=False
                condition=getattr(self,'_d_rear_decode_condition',None)
                if condition is not None:condition.notify_all()
                return False
            self._d_rear_decode_future=future
        future.add_done_callback(self._rear_decode_from_ingress_done)
        return True
    def _rear_decode_from_ingress_done(self,future):
        """Publish no permission; keep the private KEEP_LAST decoder current.

        A completed process job used to remain installed until the serialized
        Planning owner collected it.  While the owner was busy validating a
        proposal, the next rear frame therefore could not start decoding and
        every commit saw evidence one physical generation behind.  Move only
        the immutable result into the private mailbox here, release the worker
        slot, then immediately queue the latest retained wire frame.  Planning
        still exclusively adopts the mailbox and reruns every physical/source
        proof before granting lateral motion.
        """
        try:decoded=future.result()
        except Exception:
            decoded=None
        lock=getattr(self,'_d_rear_decode_lock',None)
        if lock is None:return
        notify=False
        keep_decoding=False
        with lock:
            if future is not getattr(self,'_d_rear_decode_future',None):
                return
            if decoded is None:
                # Error accounting and fail-closed clearing stay with the
                # serialized owner when it collects this completed future.
                self._d_rear_ingress_decoding=False
                condition=getattr(self,'_d_rear_decode_condition',None)
                if condition is not None:condition.notify_all()
                return
            current=getattr(self,'_d_rear_decoded_inbox',None)
            if (current is None or decoded.get('evidence_published_ns',0)>
                    current.get('evidence_published_ns',0)):
                self._d_rear_decoded_inbox=decoded
            self._d_rear_decode_future=None
            self._d_rear_ingress_decoding=False
            keep_decoding=bool(getattr(
                self,'_d_rear_decode_required',False))
            condition=getattr(self,'_d_rear_decode_condition',None)
            if condition is not None:condition.notify_all()
            wait_after=getattr(
                self,'_d_rear_commit_wait_after_source_ns',None)
            source_epoch=rear_physical_epoch(decoded)
            notify=(type(wait_after)is int and type(source_epoch)is int and
                source_epoch>wait_after)
        wakeup=getattr(self,'_d_source_wakeup',None)
        if notify and wakeup is not None:
            # The guard executes in the serialized Planning owner; this worker
            # completion itself cannot publish path, speed or lateral motion.
            wakeup.notify(source_epoch,channel='rear')
        if keep_decoding:
            wire_lock=getattr(self,'_d_rear_wire_lock',None)
            if wire_lock is None:
                latest=getattr(self,'_d_rear_wire',None)
            else:
                with wire_lock:
                    latest=getattr(self,'_d_rear_wire',None)
            if latest is not None:
                self._queue_rear_decode_from_ingress(latest)
    def _remember_rear_handoff(self,value,now_ns=None):
        """Bound a decode handoff to clocks already used by a valid plan.

        This lease never makes rear evidence valid. It only permits the
        existing source-retry timer to wait for a currently queued decode
        while every original clock used by the preceding plan is still live.
        No timestamp is copied or renewed.
        """
        if not value.get('auxiliary_ready'):return False
        rows=value.get('rear_sensors',[])
        if not rows:return False
        now=(self.get_clock().now().nanoseconds if now_ns is None else now_ns)
        guard=self.sensor_guard
        sources=[value.get('auxiliary_source_ns')]+[
            row['ray'].source_ns for row in rows if row.get('ray') is not None]
        published=value.get('evidence_published_ns')
        if (not sources or any(type(source)is not int for source in sources)
                or type(published)is not int):return False
        deadlines=[source+guard.max_age_ns for source in sources]
        deadlines.append(published+guard.timeout_ns)
        traffic=getattr(self,'traffic',{});traffic_source=traffic.get(
            'source_stamp_ns')
        if type(traffic_source)is int:
            deadlines.append(traffic_source+guard.max_age_ns)
        pose_source=getattr(self,'latest_pose_stamp_ns',None)
        if type(pose_source)is int:
            deadlines.append(pose_source+guard.max_age_ns)
        matched=getattr(guard,'matched',None)
        if matched:
            status=matched[0];receipt=matched[2]
            for key,limit in (('source_stamp_ns',guard.max_age_ns),
                    ('frame_received_ns',guard.timeout_ns)):
                source=status.get(key)
                if type(source)is int:deadlines.append(source+limit)
            if type(receipt)is int:deadlines.append(receipt+guard.timeout_ns)
            published_status=getattr(guard,'status',{}).get('published_ns')
            if type(published_status)is int:
                deadlines.append(published_status+guard.timeout_ns)
        deadline=min(deadlines)
        if deadline<=now:return False
        self._d_rear_handoff_lease=dict(deadline_ns=deadline,
            tracker_session_id=traffic.get('tracker_session_id'),
            tracking_source_ns=traffic_source,
            evidence_published_ns=published)
        return True
    def _rear_decode_handoff_pending(self,now_ns):
        """Wait only for a queued, clock-compatible rear decode.

        A real stale/fault remains an immediate rejection. The wait is bounded
        by the exact prior plan's source lease and publishes nothing;
        Planning/Control freshness watchdogs therefore remain authoritative.
        """
        planner=getattr(self,'avoidance_planner',None)
        lease=getattr(self,'_d_rear_handoff_lease',None)
        future=getattr(self,'_d_rear_decode_future',None)
        if (planner is None or getattr(planner,'dynamic',None) is None or
                getattr(planner,'state',None)=='BLOCKED' or not lease or
                future is None or now_ns>=lease.get('deadline_ns',0) or
                self._sensor_pause is not None or self.sensor_reason(now_ns)):
            return False
        traffic=getattr(self,'traffic',{});source=traffic.get('source_stamp_ns')
        if (traffic.get('ready') is not True or type(source)is not int or
                not -.05<=(now_ns-source)/1e9<=.6 or
                traffic.get('tracker_session_id')!=
                    lease.get('tracker_session_id')):
            return False
        if self.coverage().get('auxiliary_ready'):return False
        wire=getattr(self,'_d_rear_wire',None) or {}
        published=wire.get('published_ns');aux=wire.get('auxiliary_source_ns')
        if (wire.get('auxiliary_ready') is not True or
                wire.get('fixed_sensor_faults') or type(published)is not int or
                type(aux)is not int or not -.05<=(now_ns-published)/1e9<=.6 or
                not -.05<=(now_ns-aux)/1e9<=.6 or
                abs(aux-source)>200_000_000):
            return False
        rows=wire.get('sensors',[])
        return any(row.get('name')=='d_roof_hdl64' and
            type(row.get('source_ns'))is int and
            -.05<=(now_ns-row['source_ns'])/1e9<=.6 and
            abs(row['source_ns']-source)<=200_000_000 for row in rows)
    def coverage(self,minimum_remaining_s=None):
        value=dict(self.rear);now=self.get_clock().now().nanoseconds;ns=value.get('evidence_published_ns');fresh=type(ns)is int and -.05<=(now-ns)/1e9<=.6
        guard=getattr(self,'sensor_guard',None)
        maximum_age_s=getattr(guard,'max_age_ns',600_000_000)/1e9
        if minimum_remaining_s is None:
            minimum_remaining_s=getattr(
                self,'_d_active_minimum_source_slack_s',0.)
        if (isinstance(minimum_remaining_s,bool) or
                not isinstance(minimum_remaining_s,(int,float)) or
                not math.isfinite(minimum_remaining_s) or
                not 0.<=minimum_remaining_s<=maximum_age_s):
            raise ValueError('D_REAR_MINIMUM_REMAINING_INVALID')
        value['rear_sensors']=self.rear_history.select(
            self.traffic.get('source_stamp_ns'),now,
            self.traffic.get('tracker_session_id'),
            minimum_remaining_s=minimum_remaining_s,
            maximum_age_s=maximum_age_s)
        aux=value.get('auxiliary_source_ns');aux_fresh=type(aux)is int and -.05<=(now-aux)/1e9<=.6
        value['auxiliary_ready']=bool(fresh and aux_fresh and value.get('auxiliary_ready') and any(row['name']=='d_roof_hdl64' for row in value['rear_sensors']))
        if not fresh:value['auxiliary_groups']=[]
        value.setdefault('auxiliary_groups',[])
        scene=self.traffic.get('observation_scene',{});roof_source=scene.get('supplemental_source_ns')
        if type(roof_source)is int and -.05<=(now-roof_source)/1e9<=.6:
            points=scene['points'][scene['supplemental_start_index']:]
            value['auxiliary_groups']=list(value['auxiliary_groups'])+[points[i:i+8] for i in range(0,len(points),8)]
        lock=getattr(self,'_d_rear_wire_lock',None)
        if lock is None:fault=getattr(self,'_d_rear_wire_fault',False)
        else:
            with lock:fault=getattr(self,'_d_rear_wire_fault',False)
        if fault:
            value['auxiliary_ready']=False
            value['auxiliary_groups']=[]
            value['ingress_fault']=True
        return value
    def _refresh_rear_for_final_proof(self):
        """Admit only an already-decoded epoch with proof plus active reserve.

        Rear decoding is independent from the serialized Planning owner. A
        result can finish while the owner performs current-lane, path and
        timed-traffic checks. Collect a completed mailbox once and, when the
        exact next decode is already running, join it only inside the existing
        20 ms source-retry bound. Never wait for a future sensor epoch on the
        real-time owner. Insufficient evidence schedules the existing source
        wakeup and returns NORMAL; the woken transaction repeats every proof
        before lateral permission.
        """
        before=getattr(self,'rear',{}).get('evidence_published_ns')
        # A physical cost cannot be learned before one real positive sweep.
        # Let that cold sweep start with the unchanged active reserve only;
        # it still grants nothing unless the exact post-sweep commit retains
        # the full reserve. Once observed, every later start includes measured
        # cost plus ValidationBudget's scheduler tail.
        estimated_cost=self._d_final_rear_cost.estimate(time.monotonic())
        cost_measured=bool(self._d_final_rear_cost.costs)
        proof_budget=estimated_cost if cost_measured else 0.
        active_reserve=self._d_active_minimum_source_slack_s
        required=active_reserve+proof_budget
        def current():
            value=self.coverage(minimum_remaining_s=required)
            rows=value.get('rear_sensors',[])
            now=self.get_clock().now().nanoseconds;guard=self.sensor_guard
            sources=[value.get('auxiliary_source_ns')]+[
                row['ray'].source_ns for row in rows]
            published=value.get('evidence_published_ns')
            if (value.get('auxiliary_ready') and rows and
                    all(type(source)is int for source in sources) and
                    type(published)is int):
                remaining=min([
                    source+guard.max_age_ns-now for source in sources]+[
                    published+guard.timeout_ns-now])/1e9
            else:remaining=None
            return value,remaining
        self._advance_rear_decode(True)
        value,remaining=current();bounded_wait=False
        if (remaining is None or remaining<required):
            # The expensive owner checks can finish just before an already
            # running rear decode. Join only that bounded in-flight work; this
            # neither waits for a new physical frame nor renews any clock.
            bounded_wait=bool(self._await_rear_decode_for_commit())
            if bounded_wait:
                self._advance_rear_decode(True)
                value,remaining=current()
        if remaining is not None and remaining>=required:
            after=getattr(self,'rear',{}).get('evidence_published_ns')
            return dict(ready_for_physical_proof=True,
                adopted_newer_epoch=(type(after)is int and
                    (type(before)is not int or after>before)),
                bounded_wait=bounded_wait,evidence_published_ns=after,
                available_source_reserve_s=remaining,
                required_source_reserve_s=required,
                measured_proof_budget_s=proof_budget,
                physical_cost_measured=cost_measured,
                freshness_threshold_s=.6,
                active_reserve_s=active_reserve)
        DynamicPlanningNode._wait_for_fresher_rear_commit(self,value)
        after=getattr(self,'rear',{}).get('evidence_published_ns')
        return dict(adopted_newer_epoch=(
            type(after)is int and (type(before)is not int or after>before)),
            ready_for_physical_proof=False,bounded_wait=bounded_wait,
            evidence_published_ns=after,
            available_source_reserve_s=remaining,
            required_source_reserve_s=required,
            measured_proof_budget_s=proof_budget,
            physical_cost_measured=cost_measured,
            freshness_threshold_s=.6,active_reserve_s=active_reserve)
    def _record_final_rear_proof_cost(self,elapsed_s):
        if (isinstance(elapsed_s,(int,float)) and
                not isinstance(elapsed_s,bool) and
                math.isfinite(elapsed_s) and elapsed_s>=0.):
            self._d_final_rear_cost.record(time.monotonic(),elapsed_s)
    def _commit_rear_ready(self):
        """Require active reserve on the exact epoch proved at commit."""
        proof=getattr(self.avoidance_planner,'_rear_commit_proof',None)
        # Once _rear_proof has swept one exact epoch, do not replace it with a
        # newer decoded inbox row before checking that proof.  The proved row
        # remains valid only while its unchanged 0.6 s clocks retain the full
        # 0.4 s active reserve below; a newer row is adopted on the next owner
        # cycle if this one expires.  Eager adoption here made every proof
        # race the 10 Hz rear producer and reject itself by source mismatch.
        if proof is None:self._advance_rear_decode(True)
        value=self.coverage();rows=value.get('rear_sensors',[])
        if not value.get('auxiliary_ready') or not rows:
            return DynamicPlanningNode._wait_for_fresher_rear_commit(
                self,value)
        if proof is not None:
            expected=proof.get('rear_evidence_sources')
            actual=sorted((str(row.get('name')),int(row['ray'].source_ns))
                for row in rows if row.get('ray') is not None)
            if (expected!=actual
                    or proof.get('auxiliary_source_ns')!=
                        value.get('auxiliary_source_ns')
                    or proof.get('evidence_published_ns')!=
                        value.get('evidence_published_ns')):
                # A newer epoch replaced the one just swept. Retry every
                # owner proof on that epoch next cycle; this exact proof can
                # never authorize a different source generation.
                return False
        now=self.get_clock().now().nanoseconds;guard=self.sensor_guard
        sources=[value.get('auxiliary_source_ns')]+[
            row['ray'].source_ns for row in rows]
        published=value.get('evidence_published_ns')
        if (any(type(source)is not int for source in sources) or
                type(published)is not int):
            return False
        remaining=min([source+guard.max_age_ns-now for source in sources]+[
            published+guard.timeout_ns-now])/1e9
        ready=remaining>=self._d_active_minimum_source_slack_s
        if not ready:
            return DynamicPlanningNode._wait_for_fresher_rear_commit(
                self,value)
        if ready and hasattr(self,'traffic'):
            # Neither bounded wait renews raw, pose or tracking clocks.
            # Recheck their original deadlines after the wait so a late rear
            # result can never turn into motion permission.
            input_remaining=admission_remaining_seconds(self,now)
            if input_remaining is None or input_remaining<=0.:
                raise PlanningTransactionDeferred(
                    'D_FINAL_ADMISSION_INPUT_EXPIRED')
        if ready and proof is not None:
            DynamicPlanningNode._remember_rear_handoff(self,value,now)
        return bool(ready)
    def _await_fresher_rear_epoch_for_commit(self,value):
        """Wait only inside the unchanged original-input admission lifetime.

        This is scheduling, not a source extension.  The independent ingress
        decodes a strictly newer epoch and wakes this condition; the owner
        then reruns all physical/source proofs.  Original raw and tracking
        deadlines cap the wait and are checked again before any permission.
        A rear-scene publication timer is not a physical-source period: when
        MORAI delivers the next original cloud after more than one 100 ms
        Planning period, limiting this wait to that period repeatedly starts
        the same expensive admission just before the newer epoch arrives.
        Leave 50 ms on the existing 0.5 s admission deadline instead.  No
        clock is renewed, and a missing epoch still grants no permission.
        """
        watermark=rear_physical_epoch(getattr(self,'rear',None))
        if type(watermark)is not int:
            watermark=rear_physical_epoch(value)
        if type(watermark)is not int:watermark=0
        now=self.get_clock().now().nanoseconds
        try:remaining=admission_remaining_seconds(self,now)
        except (AttributeError,TypeError,KeyError):return False
        timeout=max(0.,remaining-.05)
        if timeout<=0.:return False
        self._d_rear_decode_required=True
        def ready():
            decoded=getattr(self,'_d_rear_decoded_inbox',None)
            epoch=rear_physical_epoch(decoded)
            return type(epoch)is int and epoch>watermark
        if ready():return True
        condition=getattr(self,'_d_rear_decode_condition',None)
        if condition is None:return False
        with condition:
            if not ready():condition.wait_for(ready,timeout=timeout)
            return ready()
    def _await_rear_decode_for_commit(self):
        """Bounded synchronization with the independent rear decoder.

        Only an already-running process job may be joined, and only inside
        the configured source-retry window while the unchanged raw/traffic
        clocks still have margin.  A timeout grants nothing and falls through
        to the newer-epoch scheduling path.
        """
        future=getattr(self,'_d_rear_decode_future',None)
        ingress=getattr(self,'_d_rear_ingress_decoding',False)
        inbox=getattr(self,'_d_rear_decoded_inbox',None)
        if inbox is not None:return True
        if (future is None or future.done()) and not ingress:return False
        now=self.get_clock().now().nanoseconds
        try:remaining=admission_remaining_seconds(self,now)
        except (AttributeError,TypeError,KeyError):return False
        retry=getattr(self,'_d_source_retry_period_s',0.) or .02
        timeout=min(.02,retry,max(0.,remaining-.01))
        if timeout<=0.:return False
        if future is not None and not future.done():
            try:future.result(timeout=timeout)
            except FutureTimeoutError:
                return getattr(self,'_d_rear_decoded_inbox',None) is not None
            except Exception:
                # _advance_rear_decode owns error accounting and fail-closed
                # clearing of the result. It will collect the failure.
                pass
            return True
        condition=getattr(self,'_d_rear_decode_condition',None)
        if condition is None:return False
        with condition:
            if getattr(self,'_d_rear_decoded_inbox',None) is None:
                condition.wait(timeout=timeout)
            return getattr(self,'_d_rear_decoded_inbox',None) is not None
    def _wait_for_fresher_rear_commit(self,value):
        """Schedule, never authorize, the next live owner transaction.

        The current epoch cannot regain source lifetime.  Remember its
        limiting physical-source watermark so NORMAL can keep running while
        rear decoding proceeds independently, then wake the serialized owner
        only for a strictly newer epoch. A transport heartbeat over unchanged
        rays is not newer evidence. All 0.6 s and 0.4 s gates remain unchanged.
        """
        source_epoch=rear_physical_epoch(getattr(self,'rear',None))
        if type(source_epoch)is not int:
            source_epoch=rear_physical_epoch(value)
        if type(source_epoch)is not int:source_epoch=0
        previous=getattr(
            self,'_d_rear_commit_wait_after_source_ns',None)
        self._d_rear_commit_wait_after_source_ns=max(
            source_epoch,previous if type(previous)is int else 0)
        guard=getattr(self,'sensor_guard',None)
        matched=getattr(guard,'matched',None)
        original_source=(matched[0].get('source_stamp_ns')
            if matched is not None else 0)
        previous_original=getattr(
            self,'_d_rear_commit_wait_after_original_source_ns',None)
        self._d_rear_commit_wait_after_original_source_ns=max(
            original_source if type(original_source)is int else 0,
            previous_original if type(previous_original)is int else 0)
        self._d_rear_decode_required=True
        return False
    def runtime(self):
        memory_backend=type(self.avoidance_planner.normal_guard.occupancy.static).__name__
        prediction_basis=self.get_parameter('phase_d_prediction_time_basis').value
        bounds_backend='ORIGINAL_ENVELOPE_BOUNDS'
        if self.get_parameter('phase_d_cached_observation_properties').value:
            from .geometry_bounds import BASIS
            bounds_backend=BASIS
        coverage=self.coverage();rear={k:v for k,v in coverage.items() if k not in ('rear_sensors','auxiliary_groups')}
        rear['sensors']=[{k:v for k,v in row.items() if k!='ray'}|dict(source_ns=row['ray'].source_ns) for row in coverage['rear_sensors']];rear['current_rear_footprints']=len(coverage['auxiliary_groups'])
        payload=dict(
            mode='D_SOURCE_TIME_DYNAMIC_AND_PRESERVED_B_STATIC',
            callback_scheduling=self.get_parameter(
                'd_planning_callback_scheduling').value,
            callback_admission=(self.d_callback_admission.snapshot() if
                self.d_callback_admission is not None else None),
            obstacle_execution=self._d_obstacle_execution,
            implementation_sha256=implementation_sha256(),files=manifest(),
            rear_sensing=rear,rear_decode_errors=self.rear_errors,
            rear_decode=dict(on_demand=True,
                pending_published_ns=self._d_rear_wire_published_ns,
                inflight=self._d_rear_decode_future is not None,
                completed=self._d_rear_decode_completed,
                commit_wait_after_source_ns=getattr(
                    self,'_d_rear_commit_wait_after_source_ns',None),
                commit_wait_after_original_source_ns=getattr(self,
                    '_d_rear_commit_wait_after_original_source_ns',None)),
            tracking_stop_ingress=dict(independent=True,
                received=self._d_tracking_stop_ingress_received,
                zeroes=self._d_tracking_stop_ingress_zeroes,
                stale_ignored=self._d_tracking_stop_ingress_stale),
            d_input_inbox_frames=self._d_drained,
            deadline_deferrals=self._d_deadline_deferrals,
            source_ready_wakeup=(self._d_source_wakeup.snapshot() if
                self._d_source_wakeup is not None else None),
            source_retry_period_sec=getattr(
                self,'_d_source_retry_period_s',0.),
            active_minimum_source_slack_sec=getattr(
                self,'_d_active_minimum_source_slack_s',0.),
            waiting_for_validation_source=getattr(
                self,'_d_waiting_for_validation_source',False),
            deadline_state=self._d_deadline_state,
            optional_cancel_events=list(self._d_cancel_events),
            identity_hold=self._d_identity_hold.snapshot(),
            tracking_hold=self._d_tracking_hold.snapshot(),
            kinematic_time_hold=(self.avoidance_planner.
                time_uncertainty_hold_snapshot()),
            bounded_past_pose=self._d_bounded_past_pose_contract,
            follow_required_before_next_optional_admission=
                self._d_follow_before_optional,
            tracking_source_ns=self.traffic.get('source_stamp_ns'),
            coherent_main_source_ns=(
                self.sensor_guard.matched[0]['source_stamp_ns'] if
                self.sensor_guard.matched else None),
            d_coherent_observation_transaction=True,
            timing_trace_file=(self._d_timing_trace.path if
                self._d_timing_trace is not None else ''),
            timing_trace_error=(self._d_timing_trace.error if
                self._d_timing_trace is not None else None),
            observation_memory_backend=memory_backend,
            observation_bounds_backend=bounds_backend,
            dynamic_completed=self.avoidance_planner.dynamic_completed,
            collision_solids_never_removed=True,
            prediction_time_basis=prediction_basis,actor_api_used=False)
        self.runtime_pub.publish(String(data=json.dumps(payload)))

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
