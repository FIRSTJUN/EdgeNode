"""Explicit D tracker adaptation with honest combined implementation identity."""
import json,math
from edgenode_dynamic_tracking.node import DynamicTrackingNode
from edgenode_dynamic_tracking.provenance import implementation_sha256 as c_sha
from edgenode_dynamic_tracking.vehicle_observation import nearest_native
from .road_kinematics import RoadObstacleTracking
from .view_tracker import ViewConsistentTracker
from .provenance import implementation_sha256,manifest
from .shared_view import SourcePairs
from .paired_scene import pair_frame,OrderedAtomicPublisher
from .source_ego_speed import source_raw_position_velocity,apply_source_speed
from edgenode_dynamic_tracking.ego_history import EgoHistory
from morai_ros2_msgs.msg import EgoVehicleStatus
from rcl_interfaces.msg import ParameterDescriptor
from edgenode_planning.sensor_readiness import SensorReadiness,READY
from std_msgs.msg import String
from std_srvs.srv import Trigger
import rclpy

class TaggedPublisher:
    def __init__(self,publisher,filter_provider,scene_provider,fusion_provider=None,ego_speed_provider=None,atomic_publisher=None,frame_provider=None,health_publisher=None):self.health_publisher=health_publisher;self.atomic_publisher=atomic_publisher;self.frame_provider=frame_provider;self.atomic_identity=None;self.publisher=publisher;self.filter_provider=filter_provider;self.scene_provider=scene_provider;self.fusion_provider=fusion_provider;self.ego_speed_provider=ego_speed_provider
    def publish(self,message):
        value=json.loads(message.data);value['base_tracking_files']=value.get('files',{});value['files']=manifest();value.update(base_tracking_implementation_sha256=c_sha(),implementation_sha256=implementation_sha256(),mode='D_ANISOTROPIC_LANE_FOLLOWING_TRACKING',process_assumption=dict(longitudinal_acceleration_std_mps2=1.5,lateral_acceleration_std_mps2=.15,isotropic_when_unaligned=True,visible_face_hypothesis='EGO_VIEW_CONSISTENT_D_PRIOR'))
        for track in value['tracks']:
            track['road_motion_conditioned']=self.filter_provider().process_modes.get(track['id'],False)
            original=self.filter_provider().tracks.get(track['id'])
            track['source_footprints_raw']=original.observation.footprints if original is not None else []
            track['observed_axis_motion_evidence']=getattr(original,'axis_motion_evidence',None)
        if self.ego_speed_provider is not None:apply_source_speed(value,self.ego_speed_provider(value.get('source_stamp_ns')))
        value['observation_scene']=self.scene_provider()
        if self.fusion_provider is not None:
            value['fixed_sensor_fusion']=self.fusion_provider()
            if not value['fixed_sensor_fusion']['ready']:
                value['ready']=False;value['reason']='D_FIXED_SENSOR_SOURCE_PAIR_UNAVAILABLE'
                for track in value['tracks']:track['usable']=False
        message.data=json.dumps(value,allow_nan=False,separators=(',',':'));self.publisher.publish(message)
        if self.health_publisher is not None:
            frame=self.frame_provider()
            health={k:value.get(k) for k in ('source_stamp_ns','tracker_session_id','published_ns','ready','reason','implementation_sha256')}
            health['main_observation_digest']=frame['status']['obstacle_digest'] if frame is not None and frame['status']['source_stamp_ns']==value.get('source_stamp_ns') else None
            self.health_publisher.publish(String(data=json.dumps(health,separators=(',',':'))))
        if self.atomic_publisher is not None and value['ready']:
            frame=self.frame_provider()
            if frame is not None and frame['status']['source_stamp_ns']==value.get('source_stamp_ns'):
                identity=(value['source_stamp_ns'],value['ready'],value.get('reason'))
                if identity!=self.atomic_identity:
                    joined=pair_frame(frame,value)
                    self.atomic_publisher.publish(String(data=json.dumps(joined,allow_nan=False,separators=(',',':'))))
                    self.atomic_identity=identity

class RoadTrackingNode(DynamicTrackingNode):
    def __init__(self):
        self.raw_ego_positions=EgoHistory();self.source_main_frame=None
        self.source_pairs=SourcePairs();self.main_pair_guard=SensorReadiness(allow_transient_history=True);self.roof_pair_guard=SensorReadiness(allow_transient_history=True);self.scene={};self.paired_sources=0
        super().__init__()
        self.declare_parameter('d_relative_ego_velocity_basis','RAW_EGO_POSITION_SOURCE_DISPLACEMENT_0_3S',ParameterDescriptor(read_only=True))
        if self.get_parameter('d_relative_ego_velocity_basis').value!='RAW_EGO_POSITION_SOURCE_DISPLACEMENT_0_3S':raise ValueError('Unsupported D relative Ego velocity source')
        self.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',self.raw_ego_position,10)
        self.tracker=ViewConsistentTracker.from_existing(self.tracker)
        def heading(center):
            row=nearest_native(self.tracker.matcher,center)
            return math.radians(row[1]) if row is not None and row[0]<=2.2 else None
        self.tracker.filter=RoadObstacleTracking(self.get_parameter('measurement_std_m').value,self.get_parameter('acceleration_std_mps2').value,self.get_parameter('max_missed_sec').value,heading_provider=heading)
        self.health_pub=self.create_publisher(String,'/dynamic_overtake/tracking_health',1)
        self.atomic_pub=OrderedAtomicPublisher(self.create_publisher(String,'/dynamic_overtake/tracked_main_frame',1))
        self.scene={};original_update=self.tracker.update
        def update(envelope,ego):
            roof=envelope.get('d_roof_source_frame');main_source=envelope['status']['source_stamp_ns'];roof_source=roof['status']['source_stamp_ns'] if roof is not None else None
            if roof is None:raise ValueError('D fused tracker requires both original fixed sensor frames')
            if abs(roof_source-main_source)>20_000_000:raise ValueError('D sensor source pair exceeds20ms')
            base_variance=self.tracker.filter.measurement_var
            self.tracker.filter.measurement_var=base_variance+(30./3.6*abs(roof_source-main_source)/1e9)**2
            try:result=original_update(envelope,ego)
            finally:self.tracker.filter.measurement_var=base_variance
            self.scene=dict(source_ns=main_source,points=envelope['points']+roof['points'],supplemental_start_index=len(envelope['points']),supplemental_source_ns=roof_source)
            self.source_main_frame=envelope
            self.paired_sources+=1
            return result
        self.tracker.update=update
        self.pub=TaggedPublisher(self.pub,lambda:self.tracker.filter,lambda:self.scene,self.fusion_status,lambda stamp:source_raw_position_velocity(self.raw_ego_positions,stamp),self.atomic_pub,lambda:self.source_main_frame,self.health_pub)
        self.create_subscription(String,'/perception/roof_front_lidar_frame',self.roof_frame,1)
    def raw_ego_position(self,message):
        source=message.header.stamp.sec*10**9+message.header.stamp.nanosec
        if not -.05<=(self.get_clock().now().nanoseconds-source)/1e9<=.6:return
        self.raw_ego_positions.add(source,(message.position.x,message.position.y,0.),0.)
    def reset(self,request,response):
        self.source_pairs=SourcePairs();self.scene={};self.source_main_frame=None
        return super().reset(request,response)
    def frame(self,msg):
        self.add_source('main',msg,self.main_pair_guard)
    def roof_frame(self,msg):
        self.add_source('roof',msg,self.roof_pair_guard)
    def add_source(self,kind,msg,guard):
        now=self.get_clock().now().nanoseconds;guard.frame(msg.data,now)
        if kind=='main' and guard.reason(now):self.atomic_pub.publish(msg)
        try:
            envelope=json.loads(msg.data)
            if not guard.reason(now) and envelope['status']['state'] in READY:self.source_pairs.add(kind,envelope)
            paired=self.source_pairs.take()
            if paired is not None:
                DynamicTrackingNode.frame(self,String(data=json.dumps(paired,separators=(',',':'))))
        except (ValueError,TypeError,KeyError):self.reason='D_FIXED_SENSOR_PAIR_INVALID';self.errors+=1
    def fusion_status(self):
        now=self.get_clock().now().nanoseconds;source=self.scene.get('supplemental_source_ns');age=(now-source)/1e9 if type(source)is int else None
        main_reason=self.main_pair_guard.reason(now);roof_reason=self.roof_pair_guard.reason(now)
        return dict(ready=not main_reason and not roof_reason and age is not None and -.05<=age<=.6,main_reason=main_reason,roof_reason=roof_reason,roof_source_ns=source,roof_source_age_s=age,paired_sources=self.paired_sources,withheld_old_atomic_statuses=self.atomic_pub.withheld,pair_source_tolerance_s=.02,original_sensor_configuration_unchanged=True)

def main(args=None):
    rclpy.init(args=args);node=RoadTrackingNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
