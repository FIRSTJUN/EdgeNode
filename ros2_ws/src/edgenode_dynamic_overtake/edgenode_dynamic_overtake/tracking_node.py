"""Explicit D tracker adaptation with honest combined implementation identity."""
import json,math,time
from edgenode_dynamic_tracking.node import DynamicTrackingNode
from .exact_native_projection import nearest_native,enable as enable_exact_projection
from .road_kinematics import RoadObstacleTracking
from .view_tracker import ViewConsistentTracker
from .provenance import implementation_sha256,manifest
from .rear_view_pairs import SourceTriples
from .rear_tracking import original_scene
from .fixed_sensor_calibration import sensor_profiles
from .paired_scene import pair_frame,OrderedAtomicPublisher
from .source_ego_speed import source_raw_position_velocity,apply_source_speed
from .adaptive_ego_velocity import BASIS as ADAPTIVE_EGO_BASIS,measured_source_velocity
from .ego_ingress import BASIS as EGO_INGRESS_BASIS,DEPTH as EGO_INGRESS_DEPTH,drain_original_ego
from .kinematic_time import BASIS as KINEMATIC_TIME_BASIS,INDEPENDENT_INCREMENTS,KinematicTimeHistory
from .motion_time_confidence import BASIS as MOTION_CONFIDENCE_BASIS,fit_motion_confidence
from .ancillary_surfaces import BASIS as BODY_PARTS_BASIS,add_source_body_parts
from .source_association import BASIS as SOURCE_ASSOCIATION_BASIS
from .snapshot_wire import BASIS as WIRE_BASIS,ExactSnapshotPublisher
from .identity_hold import FLAG_KEY,derive_identity_flag
from .completed_provenance_cache import install_completed_tracking_provenance_cache
from edgenode_dynamic_tracking.provenance import implementation_sha256 as c_sha
from edgenode_dynamic_tracking.ego_history import EgoHistory
from morai_ros2_msgs.msg import EgoVehicleStatus
from rcl_interfaces.msg import ParameterDescriptor
from edgenode_planning.sensor_readiness import SensorReadiness,READY
from std_msgs.msg import String
from std_srvs.srv import Trigger
import rclpy
from rclpy.clock import Clock,ClockType

# RoadTrackingNode replaces this completed-C callable with its startup-frozen
# equivalent.  The original callable remains the standalone adapter default,
# preserving the existing TaggedPublisher unit contract before a node exists.

class TaggedPublisher:
    def __init__(self,publisher,filter_provider,scene_provider,fusion_provider=None,ego_speed_provider=None,atomic_publisher=None,frame_provider=None,health_publisher=None,kinematic_time_provider=None,body_parts_enabled=False,pair_fault_provider=None,ego_ingress_provider=None,motion_confidence_provider=None):self.motion_confidence_provider=motion_confidence_provider;self.ego_ingress_provider=ego_ingress_provider;self.pair_fault_provider=pair_fault_provider;self.kinematic_time_provider=kinematic_time_provider;self.body_parts_enabled=body_parts_enabled;self.health_publisher=health_publisher;self.atomic_publisher=atomic_publisher;self.frame_provider=frame_provider;self.atomic_identity=None;self.publisher=publisher;self.filter_provider=filter_provider;self.scene_provider=scene_provider;self.fusion_provider=fusion_provider;self.ego_speed_provider=ego_speed_provider
    def publish(self,message):
        value=json.loads(message.data);value['base_tracking_files']=value.get('files',{});value['files']=manifest();value.update(base_tracking_implementation_sha256=c_sha(),implementation_sha256=implementation_sha256(),mode='D_ANISOTROPIC_LANE_FOLLOWING_TRACKING',process_assumption=dict(longitudinal_acceleration_std_mps2=1.5,lateral_acceleration_std_mps2=.15,isotropic_when_unaligned=True,visible_face_hypothesis='EGO_VIEW_CONSISTENT_D_PRIOR'))
        for track in value['tracks']:
            track['road_motion_conditioned']=self.filter_provider().process_modes.get(track['id'],False)
            original=self.filter_provider().tracks.get(track['id'])
            track['source_footprints_raw']=original.observation.footprints if original is not None else []
            track['observed_axis_motion_evidence']=getattr(original,'axis_motion_evidence',None)
            if self.motion_confidence_provider is not None:
                track['reported_motion_confidence']=self.motion_confidence_provider(original,value.get('source_stamp_ns'))
        if self.ego_speed_provider is not None:apply_source_speed(value,self.ego_speed_provider(value.get('source_stamp_ns')))
        if self.ego_ingress_provider is not None:value['source_ego_ingress']=self.ego_ingress_provider()
        value['observation_scene']=self.scene_provider()
        if getattr(self.filter_provider(),'source_support_association',False):
            value['source_support_association']=dict(basis=SOURCE_ASSOCIATION_BASIS,
                merged_views=getattr(self.filter_provider(),'source_association_evidence',[]),
                contained_parts=getattr(self.filter_provider(),'source_part_associations',[]),
                raw_collision_solids_unchanged=True)
        identity_flag=derive_identity_flag(value)
        if identity_flag is not None:value[FLAG_KEY]=identity_flag
        value['rear_tracking_evidence']=getattr(self.filter_provider(),'rear_tracking_evidence',None)
        if self.fusion_provider is not None:
            value['fixed_sensor_fusion']=self.fusion_provider()
            if not value['fixed_sensor_fusion']['ready']:
                value['ready']=False;value['reason']='D_FIXED_SENSOR_SOURCE_PAIR_UNAVAILABLE'
                for track in value['tracks']:track['usable']=False
        if self.kinematic_time_provider is not None:
            value['kinematic_time']=self.kinematic_time_provider(value.get('source_stamp_ns'))
        if self.body_parts_enabled:add_source_body_parts(value)
        if self.pair_fault_provider is not None:value['d_last_pair_failure']=self.pair_fault_provider()
        if self.health_publisher is not None:
            frame=self.frame_provider()
            health={k:value.get(k) for k in ('source_stamp_ns','tracker_session_id','published_ns','ready','reason','implementation_sha256')}
            if FLAG_KEY in value:health[FLAG_KEY]=value[FLAG_KEY]
            if self.pair_fault_provider is not None:health['d_last_pair_failure']=value['d_last_pair_failure']
            health['main_observation_digest']=frame['status']['obstacle_digest'] if frame is not None and frame['status']['source_stamp_ns']==value.get('source_stamp_ns') else None
            self.health_publisher.publish(String(data=json.dumps(health,separators=(',',':'))))
        # The raw frame clock and tracking permission are separate contracts.
        # Pair an exact same-source tracking rejection with its original frame
        # too: Planning then advances only the genuine raw source while the
        # unchanged ``ready=False`` gate holds the committed path at speed 0.
        # Withholding this transaction leaves the raw guard on an older source
        # and can misclassify a bounded tracking rejection as a sensor outage.
        if self.atomic_publisher is not None:
            frame=self.frame_provider()
            if frame is not None and frame['status']['source_stamp_ns']==value.get('source_stamp_ns'):
                identity=(value['source_stamp_ns'],value['ready'],value.get('reason'),bool(value.get('kinematic_time')))
                if identity!=self.atomic_identity:
                    joined=pair_frame(frame,value)
                    self.atomic_publisher.publish(String(data=json.dumps(joined,allow_nan=False,separators=(',',':'))))
                    self.atomic_identity=identity
        message.data=json.dumps(value,allow_nan=False,separators=(',',':'));self.publisher.publish(message)

class RoadTrackingNode(DynamicTrackingNode):
    def __init__(self):
        global c_sha
        self._d_completed_provenance=install_completed_tracking_provenance_cache()
        c_sha=self._d_completed_provenance.implementation_sha256
        self.raw_ego_positions=EgoHistory();self.kinematic_history=KinematicTimeHistory();self.source_main_frame=None;self._d_motion_confidence_cache={}
        self.source_pairs=SourceTriples();self.main_pair_guard=SensorReadiness(allow_transient_history=True);self.roof_pair_guard=SensorReadiness(allow_transient_history=True);self.rear_pair_guard=SensorReadiness(allow_transient_history=True);self.scene={};self.paired_sources=0
        super().__init__()
        self.declare_parameter('d_relative_ego_velocity_basis','RAW_EGO_POSITION_SOURCE_DISPLACEMENT_0_3S',ParameterDescriptor(read_only=True))
        self.declare_parameter('d_kinematic_time_basis','disabled',ParameterDescriptor(read_only=True))
        self.declare_parameter('d_kinematic_time_uncertainty_model',INDEPENDENT_INCREMENTS,ParameterDescriptor(read_only=True))
        self.declare_parameter('d_kinematic_motion_confidence_model','disabled',ParameterDescriptor(read_only=True))
        self.declare_parameter('d_exact_native_segment_projection',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('d_source_body_part_ownership','disabled',ParameterDescriptor(read_only=True))
        self.declare_parameter('d_atomic_snapshot_wire_format','json',ParameterDescriptor(read_only=True))
        self.declare_parameter('d_pair_fault_diagnostics',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('d_source_support_association','disabled',ParameterDescriptor(read_only=True))
        self.declare_parameter('phase_f_vehicle_center_native_distance_m',
            2.2,ParameterDescriptor(read_only=True))
        source_association=self.get_parameter('d_source_support_association').value
        if source_association not in ('disabled',SOURCE_ASSOCIATION_BASIS):raise ValueError('Unsupported D source support association')
        self.pair_fault_diagnostics=self.get_parameter('d_pair_fault_diagnostics').value
        self.last_pair_failure=None;self._pair_fault_log_ns=0
        wire_format=self.get_parameter('d_atomic_snapshot_wire_format').value
        if wire_format not in ('json',WIRE_BASIS):raise ValueError('Unsupported D atomic snapshot wire format')
        time_basis=self.get_parameter('d_kinematic_time_basis').value
        self.kinematic_history=KinematicTimeHistory(uncertainty_model=self.get_parameter('d_kinematic_time_uncertainty_model').value)
        confidence_model=self.get_parameter('d_kinematic_motion_confidence_model').value
        if confidence_model not in ('disabled',MOTION_CONFIDENCE_BASIS):raise ValueError('Unsupported D motion confidence model')
        body_parts=self.get_parameter('d_source_body_part_ownership').value
        if time_basis not in ('disabled',KINEMATIC_TIME_BASIS):raise ValueError('Unsupported D kinematic time basis')
        if body_parts not in ('disabled',BODY_PARTS_BASIS):raise ValueError('Unsupported D source body ownership')
        velocity_basis=self.get_parameter('d_relative_ego_velocity_basis').value
        if velocity_basis not in ('RAW_EGO_POSITION_SOURCE_DISPLACEMENT_0_3S',ADAPTIVE_EGO_BASIS):raise ValueError('Unsupported D relative Ego velocity source')
        self._d_ego_drained=0;self._d_localization_drained=0;self._d_ego_ingress={}
        self._d_reported_ego_time_enabled=time_basis==KINEMATIC_TIME_BASIS
        source_velocity=self.source_velocity
        self._d_ego_upper_deadline=None
        self._d_ego_upper_timer=self.create_timer(
            .1,self.expire_ego_upper_wait,
            clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._d_ego_upper_timer.cancel()
        self.raw_ego_position_sub=self.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',self.receive_original_ego,EGO_INGRESS_DEPTH)
        self.tracker=ViewConsistentTracker.from_existing(self.tracker)
        fitted_native_distance=self.get_parameter(
            'phase_f_vehicle_center_native_distance_m').value
        if (isinstance(fitted_native_distance,bool) or
                not isinstance(fitted_native_distance,(int,float)) or
                not math.isfinite(fitted_native_distance) or
                not 1.0<=fitted_native_distance<=2.2):
            raise ValueError(
                'F vehicle center native distance must be in [1.0, 2.2] m')
        self.tracker.maximum_fitted_native_distance_m=float(
            fitted_native_distance)
        # The R8 unconditioned duplicate fallback is legal only when its
        # same-snapshot STOP interlock is installed by this D producer.
        self.tracker.identity_ambiguity_hold_enabled=(source_association==SOURCE_ASSOCIATION_BASIS)
        if self.get_parameter('d_exact_native_segment_projection').value:
            enable_exact_projection(self.tracker.matcher)
        for key,value in [('d_rear_tracking_roi_max_x_m',-3.),('d_rear_tracking_edge_margin_m',.25)]:self.declare_parameter(key,value,ParameterDescriptor(read_only=True))
        self.tracker.rear_roi_max_x_m=self.get_parameter('d_rear_tracking_roi_max_x_m').value
        self.tracker.rear_edge_margin_m=self.get_parameter('d_rear_tracking_edge_margin_m').value
        if self.tracker.rear_roi_max_x_m!=-3. or self.tracker.rear_edge_margin_m<.25:raise ValueError('D fixed rear ROI estimation contract mismatch')
        self.tracker.rear_sensor_offset_x_m=sensor_profiles()['roof']['offset_x_m']
        def heading(center):
            row=nearest_native(self.tracker.matcher,center)
            return math.radians(row[1]) if row is not None and row[0]<=2.2 else None
        self.tracker.filter=RoadObstacleTracking(self.get_parameter('measurement_std_m').value,self.get_parameter('acceleration_std_mps2').value,self.get_parameter('max_missed_sec').value,heading_provider=heading)
        self.tracker.source_support_association=source_association==SOURCE_ASSOCIATION_BASIS
        self.tracker.filter.source_support_association=self.tracker.source_support_association
        self.health_pub=self.create_publisher(String,'/dynamic_overtake/tracking_health',1)
        atomic=self.create_publisher(String,'/dynamic_overtake/tracked_main_frame',1)
        self.atomic_pub=OrderedAtomicPublisher(ExactSnapshotPublisher(atomic)if wire_format==WIRE_BASIS else atomic)
        self.scene={};original_update=self.tracker.update
        def update(envelope,ego):
            roof=envelope.get('d_roof_source_frame');rear=envelope.get('d_rear_source_frame');main_source=envelope['status']['source_stamp_ns'];roof_source=roof['status']['source_stamp_ns'] if roof is not None else None
            if roof is None or rear is None:raise ValueError('D fused tracker requires three original fixed sensor views')
            if abs(roof_source-main_source)>20_000_000:raise ValueError('D sensor source pair exceeds20ms')
            if rear['status']['source_stamp_ns']!=roof_source:raise ValueError('D roof front/rear physical epoch mismatch')
            base_variance=self.tracker.filter.measurement_var
            self.tracker.filter.measurement_var=base_variance+(30./3.6*abs(roof_source-main_source)/1e9)**2
            try:result=original_update(envelope,ego)
            finally:self.tracker.filter.measurement_var=base_variance
            self.scene=original_scene(envelope,roof,rear)
            self.tracker.filter.rear_tracking_evidence=self.tracker.rear_tracking_evidence
            self.tracker.filter.source_association_evidence=self.tracker.source_association_evidence
            self.source_main_frame=envelope
            self.paired_sources+=1
            return result
        self.tracker.update=update
        clock=(self.kinematic_history.estimate_with_recovery_sources
               if time_basis==KINEMATIC_TIME_BASIS else None)
        self.pub=TaggedPublisher(self.pub,lambda:self.tracker.filter,lambda:self.scene,self.fusion_status,source_velocity,self.atomic_pub,lambda:self.source_main_frame,self.health_pub,clock,body_parts==BODY_PARTS_BASIS,(lambda:self.last_pair_failure)if self.pair_fault_diagnostics else None,lambda:self._d_ego_ingress,self.motion_confidence if confidence_model==MOTION_CONFIDENCE_BASIS else None)
        self.create_subscription(String,'/perception/roof_front_lidar_frame',self.roof_frame,1)
        self.create_subscription(String,'/perception/rear_lidar_frame',self.rear_frame,1)
    def motion_confidence(self,track,source):
        # Only actual complete 2-D measurement history, never filtered means
        # or the midpoint of a hidden-axis interval, can grant this evidence.
        if track is None or track.observed_ns!=source or not track.history or track.history[-1][0]!=source:return None
        cached=self._d_motion_confidence_cache.get(track.identifier)
        if cached is not None and cached['last_source_ns']==source:return cached
        variances=dict(getattr(track,'motion_history_variances',()))
        if any(ns not in variances for ns,_ in track.history):return None
        value=fit_motion_confidence(track.history,self.kinematic_history,max(variances[ns]for ns,_ in track.history))
        if value is not None:
            self._d_motion_confidence_cache={k:v for k,v in self._d_motion_confidence_cache.items()if k in self.tracker.filter.tracks}
            self._d_motion_confidence_cache[track.identifier]=value
        return value
    def source_velocity(self,stamp):
        # 한 source의 추적 계산 중 대기한 원본을 먼저 반영한다. 원본 callback의
        # 0.6초 수신 admission·250ms 보간·실측 변위 조건은 그대로 적용한다.
        diagnostic=dict(basis=EGO_INGRESS_BASIS,depth=EGO_INGRESS_DEPTH,
                        requested_source_ns=stamp,source_clock_unchanged=True)
        try:
            drained=drain_original_ego(self.raw_ego_position_sub,self.original_ego_state)
        except Exception as error:
            self._d_ego_ingress=dict(diagnostic,error=repr(error),ready_sample=False)
            return None
        self._d_ego_drained+=drained
        rows=self.raw_ego_positions.rows
        diagnostic.update(drained_this_lookup=drained,total_drained=self._d_ego_drained,
                          localization_total_drained=getattr(
                              self,'_d_localization_drained',0),
                          history_rows=len(rows),latest_source_ns=rows[-1][0]if rows else None,
                          interpolation_max_gap_ns=self.raw_ego_positions.max_gap_ns,
                          original_ego_single_subscription=True,
                          kinematic_history_rows=len(self.kinematic_history.rows),
                          latest_kinematic_source_ns=self.kinematic_history.rows[-1][0]if self.kinematic_history.rows else None)
        if self.get_parameter('d_relative_ego_velocity_basis').value==ADAPTIVE_EGO_BASIS:
            sample=measured_source_velocity(self.raw_ego_positions,stamp,
                acceleration_std_mps2=self.get_parameter('acceleration_std_mps2').value)
        else:sample=source_raw_position_velocity(self.raw_ego_positions,stamp)
        diagnostic['ready_sample']=sample is not None
        if sample is None and type(stamp)is int:
            diagnostic.update(current_pose_available=self.raw_ego_positions.sample(stamp)is not None,
                              nominal_past_pose_available=self.raw_ego_positions.sample(stamp-300_000_000)is not None,
                              nearby_original_source_ns=[ns for ns,_,_ in rows if stamp-600_000_000<=ns<=stamp+300_000_000])
        self._d_ego_ingress=diagnostic
        return sample
    def process(self):
        # Geometry work can delay executor callbacks even though their samples
        # are already waiting in DDS.  Consume only these node-owned bounded
        # queues before judging the LiDAR epoch.  EgoHistory's unchanged
        # 250 ms interpolation and the 0.6 s source admission below still
        # reject a real gap; this does not extrapolate or reuse stale state.
        if self.pending is not None:
            try:
                raw_sub=getattr(self,'raw_ego_position_sub',None)
                if raw_sub is not None:
                    self._d_ego_drained+=drain_original_ego(
                        raw_sub,self.original_ego_state)
                odom_sub=getattr(self,'odom_sub',None)
                if odom_sub is not None:
                    self._d_localization_drained+=drain_original_ego(
                        odom_sub,self._record_odom)
            except Exception as error:
                self._d_ego_ingress=dict(error=repr(error),ready_sample=False,
                    source_clock_unchanged=True)
                self.reason='SOURCE_EGO_INGRESS_ERROR';self.errors+=1
                return
        # Complete both Ego causal joins before committing this LiDAR epoch.
        # The original raw status and localization odometry subscriptions can
        # be delivered in either order.  Waiting for only the raw-status upper
        # bracket can therefore expose a transient SOURCE_EGO_POSE_UNPAIRED
        # frame even though the matching odometry is already in flight.  Both
        # streams retain their original interpolation bounds; an impossible
        # bracket still falls through to the existing fail-closed rejection.
        # The previous tracking source also still expires at the D admission
        # age, so this wait never grants motion from stale evidence.
        pending=self.pending
        rows=self.raw_ego_positions.rows
        deadline=self._d_ego_upper_deadline
        if pending is not None and rows:
            stamp=pending['status']['source_stamp_ns']
            now_ns=self.get_clock().now().nanoseconds
            previous_source=self.last_source if self.last_source is not None else stamp
            raw_sample=self.raw_ego_positions.sample(stamp)
            localization_sample=self.ego.sample(stamp)
            upper_limits=[]
            if raw_sample is None:
                latest_upper_ns=rows[-1][0]+self.raw_ego_positions.max_gap_ns
                if rows[-1][0]<stamp<=latest_upper_ns:
                    upper_limits.append(latest_upper_ns)
                else:
                    upper_limits=None
            if upper_limits is not None and localization_sample is None:
                localization_rows=getattr(self.ego,'rows',())
                if localization_rows:
                    latest_localization_ns=localization_rows[-1][0]
                    localization_upper_ns=(latest_localization_ns
                        +self.ego.max_gap_ns)
                    if latest_localization_ns<stamp<=localization_upper_ns:
                        upper_limits.append(localization_upper_ns)
                    else:
                        upper_limits=None
                else:
                    upper_limits=None
            wait_ns=(None if not upper_limits else
                min(*upper_limits,previous_source+500_000_000)-now_ns)
            velocity_basis=self.get_parameter(
                'd_relative_ego_velocity_basis').value
            if velocity_basis==ADAPTIVE_EGO_BASIS:
                past_velocity_endpoint=any(
                    150_000_000<=stamp-ns<=450_000_000
                    for ns,_,_ in rows)
            else:
                past_velocity_endpoint=(self.raw_ego_positions.sample(
                    stamp-300_000_000) is not None)
            awaiting_upper=(wait_ns is not None and wait_ns>0
                and -50_000_000<=now_ns-stamp<=600_000_000
                and past_velocity_endpoint)
            if awaiting_upper:
                now=time.monotonic_ns()
                if deadline is None:
                    self._d_ego_upper_deadline=now+wait_ns
                    self._d_ego_upper_timer.timer_period_ns=wait_ns
                    self._d_ego_upper_timer.reset()
                    return
                if now<deadline:return
        if deadline is not None:
            self._d_ego_upper_deadline=None
            self._d_ego_upper_timer.cancel()
        return super().process()
    def expire_ego_upper_wait(self):
        # One shot. Expiry runs the existing pairing/rejection path, including
        # its original timestamp and bounds, even if no Ego callback arrives.
        self._d_ego_upper_timer.cancel()
        if self._d_ego_upper_deadline is not None:
            self._d_ego_upper_deadline=0
            self.process()
    def receive_original_ego(self,message):
        self.original_ego_state(message)
        if self._d_ego_upper_deadline is not None:self.process()
    def original_ego_state(self,message):
        # 위치·보고 속도를 서로 다른 구독 큐의 누락/대기로 분리하지 않는다.
        self.raw_ego_position(message)
        if self._d_reported_ego_time_enabled:self.reported_ego_time(message)
    def raw_ego_position(self,message):
        source=message.header.stamp.sec*10**9+message.header.stamp.nanosec
        if not -.05<=(self.get_clock().now().nanoseconds-source)/1e9<=.6:return
        self.raw_ego_positions.add(source,(message.position.x,message.position.y,0.),0.)
    def reported_ego_time(self,message):
        source=message.header.stamp.sec*10**9+message.header.stamp.nanosec
        if not -.05<=(self.get_clock().now().nanoseconds-source)/1e9<=.6:return
        self.kinematic_history.add(source,(message.position.x,message.position.y),math.hypot(message.velocity.x,message.velocity.y,message.velocity.z))
    def reset(self,request,response):
        model=self.kinematic_history.uncertainty_model
        if getattr(self,'_d_ego_upper_deadline',None) is not None:
            self._d_ego_upper_deadline=None
            self._d_ego_upper_timer.cancel()
        self._d_motion_confidence_cache={}
        self.source_pairs=SourceTriples();self.scene={};self.source_main_frame=None;self.kinematic_history=KinematicTimeHistory(uncertainty_model=model)
        if isinstance(self.pub,TaggedPublisher) and self.pub.kinematic_time_provider is not None:self.pub.kinematic_time_provider=self.kinematic_history.estimate_with_recovery_sources
        return super().reset(request,response)
    def frame(self,msg):
        self.add_source('main',msg,self.main_pair_guard)
    def roof_frame(self,msg):
        self.add_source('roof',msg,self.roof_pair_guard)
    def rear_frame(self,msg):
        self.add_source('rear',msg,self.rear_pair_guard)
    def add_source(self,kind,msg,guard):
        now=self.get_clock().now().nanoseconds;guard.frame(msg.data,now)
        try:
            envelope=json.loads(msg.data)
            # A producer's explicit fault is a wire fact, even while the
            # transient-history policy keeps an older complete frame usable.
            # Forward it before any later positive tracking result so Planning
            # cannot continue motion on an implicit old READY source.
            if (kind=='main' and (guard.reason(now)
                    or envelope['status']['state'] not in READY)):
                self.atomic_pub.publish(msg)
            if not guard.reason(now) and envelope['status']['state'] in READY:self.source_pairs.add(kind,envelope)
            paired=self.source_pairs.take()
            if paired is not None:
                DynamicTrackingNode.frame(self,String(data=json.dumps(paired,separators=(',',':'))))
        except (ValueError,TypeError,KeyError)as error:
            if kind=='main' and guard.reason(now):self.atomic_pub.publish(msg)
            self.reason='D_FIXED_SENSOR_PAIR_INVALID';self.errors+=1
            if getattr(self,'pair_fault_diagnostics',False):
                import traceback
                self.last_pair_failure=dict(kind=kind,ros_ns=now,error_type=type(error).__name__,
                    error=str(error),traceback=traceback.format_exc(),
                    last_tracking_source_ns=getattr(self,'last_source',None),
                    incoming_status=envelope.get('status')if 'envelope'in locals()else None,
                    source_clocks_and_safety_unchanged=True)
                if now-getattr(self,'_pair_fault_log_ns',0)>=1_000_000_000:
                    self._pair_fault_log_ns=now
                    self.get_logger().error('D source pair exception: '+json.dumps(self.last_pair_failure,separators=(',',':')))
    def fusion_status(self):
        now=self.get_clock().now().nanoseconds;source=self.scene.get('supplemental_source_ns');age=(now-source)/1e9 if type(source)is int else None
        main_reason=self.main_pair_guard.reason(now);roof_reason=self.roof_pair_guard.reason(now);rear_reason=self.rear_pair_guard.reason(now)
        return dict(ready=not main_reason and not roof_reason and not rear_reason and age is not None and -.05<=age<=.6,main_reason=main_reason,roof_reason=roof_reason,rear_reason=rear_reason,roof_source_ns=source,rear_source_ns=source,roof_source_age_s=age,paired_sources=self.paired_sources,withheld_old_atomic_statuses=self.atomic_pub.withheld,pair_source_tolerance_s=.02,roof_front_rear_source_tolerance_s=0.,original_sensor_configuration_unchanged=True)

def main(args=None):
    rclpy.init(args=args);node=RoadTrackingNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
