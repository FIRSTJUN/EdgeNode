"""Independent Phase C ROS node; tracking cannot publish vehicle commands."""
from collections import deque
import json,math,time,uuid
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy,qos_profile_sensor_data
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from edgenode_planning.sensor_readiness import SensorReadiness,READY,footprint_digest
from .kinematics import observations_from_frame
from .tracker import TrafficTracker
from .ego_history import EgoHistory
from .provenance import implementation_sha256,manifest

class DynamicTrackingNode(Node):
    def __init__(self):
        super().__init__('dynamic_tracking_node')
        for key,value in [('mgeo_dir','/workspace/local_data/kcity_mgeo'),('hdmap_dir','/workspace/local_data/kcity_hdmap'),('measurement_std_m',.3),('acceleration_std_mps2',1.5),('max_missed_sec',1.2),('vehicle_length_prior_m',4.93),('vehicle_width_prior_m',2.12),('source_sync_tolerance_sec',.2),('lidar_frame_topic','/perception/lidar_frame'),('high_body_observation_topic','')]:self.declare_parameter(key,value)
        source_sync=float(self.get_parameter('source_sync_tolerance_sec').value)
        if not math.isfinite(source_sync) or not 0.<source_sync<=.2:raise ValueError('source sync tolerance must be in (0, 0.2] seconds')
        self.source_sync_ns=int(source_sync*1e9)
        self.lidar_frame_topic=str(self.get_parameter('lidar_frame_topic').value)
        if not self.lidar_frame_topic:raise ValueError('LiDAR frame topic required')
        self.high_body_topic=str(self.get_parameter('high_body_observation_topic').value)
        self.tracker=TrafficTracker(self.get_parameter('mgeo_dir').value,measurement_std_m=self.get_parameter('measurement_std_m').value,
            acceleration_std_mps2=self.get_parameter('acceleration_std_mps2').value,max_missed_s=self.get_parameter('max_missed_sec').value,
            vehicle_length_prior_m=self.get_parameter('vehicle_length_prior_m').value,vehicle_width_prior_m=self.get_parameter('vehicle_width_prior_m').value,
            hdmap_dir=self.get_parameter('hdmap_dir').value)
        self.ego=EgoHistory(max_gap_s=source_sync);self.guard=SensorReadiness(allow_transient_history=True);self.session=uuid.uuid4().hex
        self.pending=deque(maxlen=8);self.high_body_frames={};self.last_ego=None;self.last_source=None;self.last_obstacle_digest=None;self.last_high_body_digest=None;self.last_frame_seq=None;self.reason='WAITING_FOR_LIDAR';self.errors=0
        source_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub=self.create_publisher(String,'/dynamic_tracking/tracks',1)
        self.create_subscription(String,self.lidar_frame_topic,self.frame,source_qos)
        if self.high_body_topic:self.create_subscription(String,self.high_body_topic,self.high_body_frame,source_qos)
        self.create_subscription(Odometry,'/localization/odometry',self.odom,qos_profile_sensor_data)
        self.create_service(Trigger,'/dynamic_tracking/reset',self.reset)
        self.create_timer(.1,self.publish)
    def reset(self,request,response):
        self.tracker.reset();self.session=uuid.uuid4().hex;self.pending.clear();self.high_body_frames={};self.last_source=None;self.last_obstacle_digest=None;self.last_high_body_digest=None;self.last_frame_seq=None;self.last_ego=None
        self.reason='TRACKER_RESET_WAITING_FOR_NEW_SOURCE';response.success=True;response.message='tracker reset; no vehicle control changed';return response
    def odom(self,msg):
        if msg.header.frame_id.lstrip('/')!='map':return
        p=msg.pose.pose;q=p.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if self.ego.add(stamp,(p.position.x,p.position.y,yaw),msg.twist.twist.linear.x):self.reset(None,Trigger.Response())
        self.process()
    def frame(self,msg):
        now=self.get_clock().now().nanoseconds;before=self.guard.session_id
        self.guard.frame(msg.data,now)
        if before is not None and self.guard.session_id!=before:self.reset(None,Trigger.Response())
        try:
            frame=json.loads(msg.data);stamp=frame['status']['source_stamp_ns']
            newest=(self.pending[-1][0]['status']['source_stamp_ns'] if self.pending else self.last_source)
            if frame['status']['state'] in READY and not self.guard.reason(now) and (newest is None or stamp>newest):self.pending.append((frame,time.monotonic_ns(),frame.get('high_body_pair_expected') is True))
        except (ValueError,KeyError,TypeError):self.reason='INVALID_TRACKING_FRAME';self.errors+=1;return
        if self.process():self.publish()
    def high_body_frame(self,msg):
        try:
            if len(msg.data)>262144:raise ValueError('oversized high-body frame')
            frame=json.loads(msg.data);stamp=frame['source_stamp_ns'];points=frame['points']
            if (frame['schema_version']!=1 or frame['frame_id']!='map' or type(stamp) is not int or stamp<=0
                    or len(points)%8 or footprint_digest('map',stamp,points)!=frame['observation_digest']):raise ValueError('invalid high-body identity')
            observations_from_frame(frame,source='high_body')
            self.high_body_frames[stamp]=frame
            while len(self.high_body_frames)>16:del self.high_body_frames[min(self.high_body_frames)]
        except (ValueError,KeyError,TypeError,OverflowError,json.JSONDecodeError):self.errors+=1;return
        if self.process():self.publish()
    def process(self):
        processed=False
        while self.pending:
            frame,received_steady_ns,high_body_pair_expected=self.pending[0];stamp=frame['status']['source_stamp_ns'];now=self.get_clock().now().nanoseconds
            if not -.05<=(now-stamp)/1e9<=.6:self.pending.popleft();continue
            high_body=None
            if self.high_body_topic:
                high_body=self.high_body_frames.get(stamp)
                if high_body_pair_expected and high_body is None and time.monotonic_ns()-received_steady_ns<=self.source_sync_ns:break
            ego=self.ego.sample(stamp)
            if ego is None:self.reason='SOURCE_EGO_POSE_UNPAIRED';break
            try:self.tracker.update(frame,ego[0],high_body)
            except (ValueError,KeyError,TypeError) as error:
                self.reason='INVALID_TRACKING_OBJECTS:'+str(error);self.errors+=1;self.pending.popleft();continue
            self.pending.popleft();self.last_source=stamp;self.last_obstacle_digest=frame['status']['obstacle_digest'];self.last_high_body_digest=None if high_body is None else high_body['observation_digest'];self.last_frame_seq=frame['status']['frame_seq'];self.last_ego=ego;self.reason='';processed=True
            self.high_body_frames={key:value for key,value in self.high_body_frames.items() if key>stamp}
        return processed
    def publish(self):
        self.process()
        now=self.get_clock().now().nanoseconds;reason=self.guard.reason(now) or self.reason
        if self.last_source is None:reason=reason or 'TRACKING_SOURCE_UNAVAILABLE'
        elif not -.05<=(now-self.last_source)/1e9<=.6:reason=reason or 'TRACKING_SOURCE_STALE'
        rows=self.tracker.rows(now,self.last_ego) if self.last_ego is not None else []
        if reason:
            for row in rows:row['usable']=False
        payload=dict(schema_version=1,mode='C_LIDAR_TRACKING_ONLY',tracker_session_id=self.session,ready=not reason,reason=reason,
            source_stamp_ns=self.last_source,published_ns=now,source_age_s=None if self.last_source is None else (now-self.last_source)/1e9,
            source_obstacle_digest=self.last_obstacle_digest,source_frame_seq=self.last_frame_seq,
            source_high_body_digest=self.last_high_body_digest,
            ego_source_pose=self.last_ego,ego_source_stamp_ns=self.last_source,
            ego_speed_source='LOCALIZATION_ODOMETRY_TWIST_INTERPOLATED_AT_LIDAR_SOURCE',
            tracks=rows,nontraffic_components=self.tracker.nontraffic,observation_models=self.tracker.observation_models,
            native_reference_evidence=self.tracker.native_reference_evidence,raw_collision_solids_unchanged=True,implementation_sha256=implementation_sha256(),files=manifest(),errors=self.errors,
            actor_api_used=False,vehicle_commands_published=False)
        self.pub.publish(String(data=json.dumps(payload,allow_nan=False,separators=(',',':'))))

def main(args=None):
    rclpy.init(args=args);node=DynamicTrackingNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
