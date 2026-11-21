"""Explicit D tracker adaptation with honest combined implementation identity."""
import json,math
from edgenode_dynamic_tracking.node import DynamicTrackingNode
from edgenode_dynamic_tracking.provenance import implementation_sha256 as c_sha
from edgenode_dynamic_tracking.vehicle_observation import nearest_native
from .road_kinematics import RoadObstacleTracking
from .view_tracker import ViewConsistentTracker
from .provenance import implementation_sha256,manifest
from .rear_view_pairs import SourceTriples
from .rear_tracking import original_scene
from .fixed_sensor_calibration import sensor_profiles
from .paired_scene import pair_frame,OrderedAtomicPublisher
from .source_ego_speed import source_raw_position_velocity,apply_source_speed
from .adaptive_ego_velocity import BASIS as ADAPTIVE_EGO_BASIS,measured_source_velocity
from .kinematic_time import BASIS as KINEMATIC_TIME_BASIS,KinematicTimeHistory
from .ancillary_surfaces import BASIS as BODY_PARTS_BASIS,add_source_body_parts
from .source_association import BASIS as SOURCE_ASSOCIATION_BASIS
from .snapshot_wire import BASIS as WIRE_BASIS,ExactSnapshotPublisher
from edgenode_dynamic_tracking.ego_history import EgoHistory
from morai_ros2_msgs.msg import EgoVehicleStatus
from rcl_interfaces.msg import ParameterDescriptor
from edgenode_planning.sensor_readiness import SensorReadiness,READY
from std_msgs.msg import String
from std_srvs.srv import Trigger
import rclpy

class TaggedPublisher:
    def __init__(self,publisher,filter_provider,scene_provider,fusion_provider=None,ego_speed_provider=None,atomic_publisher=None,frame_provider=None,health_publisher=None,kinematic_time_provider=None,body_parts_enabled=False,pair_fault_provider=None):self.pair_fault_provider=pair_fault_provider;self.kinematic_time_provider=kinematic_time_provider;self.body_parts_enabled=body_parts_enabled;self.health_publisher=health_publisher;self.atomic_publisher=atomic_publisher;self.frame_provider=frame_provider;self.atomic_identity=None;self.publisher=publisher;self.filter_provider=filter_provider;self.scene_provider=scene_provider;self.fusion_provider=fusion_provider;self.ego_speed_provider=ego_speed_provider
    def publish(self,message):
        value=json.loads(message.data);value['base_tracking_files']=value.get('files',{});value['files']=manifest();value.update(base_tracking_implementation_sha256=c_sha(),implementation_sha256=implementation_sha256(),mode='D_ANISOTROPIC_LANE_FOLLOWING_TRACKING',process_assumption=dict(longitudinal_acceleration_std_mps2=1.5,lateral_acceleration_std_mps2=.15,isotropic_when_unaligned=True,visible_face_hypothesis='EGO_VIEW_CONSISTENT_D_PRIOR'))
        for track in value['tracks']:
            track['road_motion_conditioned']=self.filter_provider().process_modes.get(track['id'],False)
            original=self.filter_provider().tracks.get(track['id'])
            track['source_footprints_raw']=original.observation.footprints if original is not None else []
            track['observed_axis_motion_evidence']=getattr(original,'axis_motion_evidence',None)
        if self.ego_speed_provider is not None:apply_source_speed(value,self.ego_speed_provider(value.get('source_stamp_ns')))
        value['observation_scene']=self.scene_provider()
        if getattr(self.filter_provider(),'source_support_association',False):
            value['source_support_association']=dict(basis=SOURCE_ASSOCIATION_BASIS,
                merged_views=getattr(self.filter_provider(),'source_association_evidence',[]),
                contained_parts=getattr(self.filter_provider(),'source_part_associations',[]),
                raw_collision_solids_unchanged=True)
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
        message.data=json.dumps(value,allow_nan=False,separators=(',',':'));self.publisher.publish(message)
        if self.health_publisher is not None:
            frame=self.frame_provider()
            health={k:value.get(k) for k in ('source_stamp_ns','tracker_session_id','published_ns','ready','reason','implementation_sha256')}
            if self.pair_fault_provider is not None:health['d_last_pair_failure']=value['d_last_pair_failure']
            health['main_observation_digest']=frame['status']['obstacle_digest'] if frame is not None and frame['status']['source_stamp_ns']==value.get('source_stamp_ns') else None
            self.health_publisher.publish(String(data=json.dumps(health,separators=(',',':'))))
        if self.atomic_publisher is not None and value['ready']:
            frame=self.frame_provider()
            if frame is not None and frame['status']['source_stamp_ns']==value.get('source_stamp_ns'):
                identity=(value['source_stamp_ns'],value['ready'],value.get('reason'),bool(value.get('kinematic_time')))
                if identity!=self.atomic_identity:
                    joined=pair_frame(frame,value)
                    self.atomic_publisher.publish(String(data=json.dumps(joined,allow_nan=False,separators=(',',':'))))
                    self.atomic_identity=identity

class RoadTrackingNode(DynamicTrackingNode):
    def __init__(self):
        self.raw_ego_positions=EgoHistory();self.kinematic_history=KinematicTimeHistory();self.source_main_frame=None
        self.source_pairs=SourceTriples();self.main_pair_guard=SensorReadiness(allow_transient_history=True);self.roof_pair_guard=SensorReadiness(allow_transient_history=True);self.rear_pair_guard=SensorReadiness(allow_transient_history=True);self.scene={};self.paired_sources=0
        super().__init__()
        self.declare_parameter('d_relative_ego_velocity_basis','RAW_EGO_POSITION_SOURCE_DISPLACEMENT_0_3S',ParameterDescriptor(read_only=True))
        self.declare_parameter('d_kinematic_time_basis','disabled',ParameterDescriptor(read_only=True))
        self.declare_parameter('d_source_body_part_ownership','disabled',ParameterDescriptor(read_only=True))
        self.declare_parameter('d_atomic_snapshot_wire_format','json',ParameterDescriptor(read_only=True))
        self.declare_parameter('d_pair_fault_diagnostics',False,ParameterDescriptor(read_only=True))
        self.declare_parameter('d_source_support_association','disabled',ParameterDescriptor(read_only=True))
        source_association=self.get_parameter('d_source_support_association').value
        if source_association not in ('disabled',SOURCE_ASSOCIATION_BASIS):raise ValueError('Unsupported D source support association')
        self.pair_fault_diagnostics=self.get_parameter('d_pair_fault_diagnostics').value
        self.last_pair_failure=None;self._pair_fault_log_ns=0
        wire_format=self.get_parameter('d_atomic_snapshot_wire_format').value
        if wire_format not in ('json',WIRE_BASIS):raise ValueError('Unsupported D atomic snapshot wire format')
        time_basis=self.get_parameter('d_kinematic_time_basis').value
        body_parts=self.get_parameter('d_source_body_part_ownership').value
        if time_basis not in ('disabled',KINEMATIC_TIME_BASIS):raise ValueError('Unsupported D kinematic time basis')
        if body_parts not in ('disabled',BODY_PARTS_BASIS):raise ValueError('Unsupported D source body ownership')
        velocity_basis=self.get_parameter('d_relative_ego_velocity_basis').value
        if velocity_basis not in ('RAW_EGO_POSITION_SOURCE_DISPLACEMENT_0_3S',ADAPTIVE_EGO_BASIS):raise ValueError('Unsupported D relative Ego velocity source')
        source_velocity=(lambda stamp:measured_source_velocity(self.raw_ego_positions,stamp,acceleration_std_mps2=self.get_parameter('acceleration_std_mps2').value)) if velocity_basis==ADAPTIVE_EGO_BASIS else (lambda stamp:source_raw_position_velocity(self.raw_ego_positions,stamp))
        self.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',self.raw_ego_position,10)
        if time_basis==KINEMATIC_TIME_BASIS:self.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',self.reported_ego_time,10)
        self.tracker=ViewConsistentTracker.from_existing(self.tracker)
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
        clock=self.kinematic_history.estimate if time_basis==KINEMATIC_TIME_BASIS else None
        self.pub=TaggedPublisher(self.pub,lambda:self.tracker.filter,lambda:self.scene,self.fusion_status,source_velocity,self.atomic_pub,lambda:self.source_main_frame,self.health_pub,clock,body_parts==BODY_PARTS_BASIS,(lambda:self.last_pair_failure)if self.pair_fault_diagnostics else None)
        self.create_subscription(String,'/perception/roof_front_lidar_frame',self.roof_frame,1)
        self.create_subscription(String,'/perception/rear_lidar_frame',self.rear_frame,1)
    def raw_ego_position(self,message):
        source=message.header.stamp.sec*10**9+message.header.stamp.nanosec
        if not -.05<=(self.get_clock().now().nanoseconds-source)/1e9<=.6:return
        self.raw_ego_positions.add(source,(message.position.x,message.position.y,0.),0.)
    def reported_ego_time(self,message):
        source=message.header.stamp.sec*10**9+message.header.stamp.nanosec
        if not -.05<=(self.get_clock().now().nanoseconds-source)/1e9<=.6:return
        self.kinematic_history.add(source,(message.position.x,message.position.y),math.hypot(message.velocity.x,message.velocity.y,message.velocity.z))
    def reset(self,request,response):
        self.source_pairs=SourceTriples();self.scene={};self.source_main_frame=None;self.kinematic_history=KinematicTimeHistory()
        if isinstance(self.pub,TaggedPublisher) and self.pub.kinematic_time_provider is not None:self.pub.kinematic_time_provider=self.kinematic_history.estimate
        return super().reset(request,response)
    def frame(self,msg):
        self.add_source('main',msg,self.main_pair_guard)
    def roof_frame(self,msg):
        self.add_source('roof',msg,self.roof_pair_guard)
    def rear_frame(self,msg):
        self.add_source('rear',msg,self.rear_pair_guard)
    def add_source(self,kind,msg,guard):
        now=self.get_clock().now().nanoseconds;guard.frame(msg.data,now)
        if kind=='main' and guard.reason(now):self.atomic_pub.publish(msg)
        try:
            envelope=json.loads(msg.data)
            if not guard.reason(now) and envelope['status']['state'] in READY:self.source_pairs.add(kind,envelope)
            paired=self.source_pairs.take()
            if paired is not None:
                DynamicTrackingNode.frame(self,String(data=json.dumps(paired,separators=(',',':'))))
        except (ValueError,TypeError,KeyError)as error:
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
