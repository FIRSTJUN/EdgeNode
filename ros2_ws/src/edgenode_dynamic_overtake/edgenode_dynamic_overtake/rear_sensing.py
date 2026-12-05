"""D-only raw rear evidence worker, separate from the planning callback.

Only real XYZ returns, source IMU and interpolated localization are admitted.
Binary transport retains float64 XYZ exactly; no Actor data or control output.
"""
import base64,json,math,time
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy,qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2,Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from edgenode_dynamic_tracking.ego_history import EgoHistory
from edgenode_perception.lidar_obstacle_node import pointcloud_xyz
from edgenode_perception.lidar_obstacles import gravity_ground_heights
from .coverage import RaySupport
from .auxiliary_frame import AuxiliaryAdmission
from .ray_transport import RayFiles,read as read_ray_file,verify_inline
from .provenance import implementation_sha256
from .fixed_sensor_calibration import sensor_profiles,SNAPSHOT,SNAPSHOT_SHA256
from .raw_cloud_transport import read_cloud,source_stamp
from .imu_transport import attach
from rcl_interfaces.msg import ParameterDescriptor

SENSORS=sensor_profiles()

def decode_scene(value):
    sensors=[]
    for row in value.get('sensors',[]):
        if 'xyz_f64_le' in row:
            encoded=base64.b64decode(row['xyz_f64_le'],validate=True)
            if 'xyz_file' in row:verify_inline(encoded,row['source_ns'],row['xyz_file'])
            raw=np.frombuffer(encoded,dtype='<f8').reshape((-1,3))
        else:raw=read_ray_file(row['xyz_file'],row['source_ns'])
        sensors.append({k:v for k,v in row.items() if k not in ('xyz_f64_le','xyz_file','source_ns','ray_count','azimuth_sorted')}|dict(ray=RaySupport(raw,row['source_ns'],azimuth_sorted=row.get('azimuth_sorted') is True),ray_content_sha256=row.get('xyz_file',{}).get('sha256')))
    return dict(rear_sensors=sensors,auxiliary_ready=value.get('auxiliary_ready',False),auxiliary_source_ns=value.get('auxiliary_source_ns'),auxiliary_groups=value.get('auxiliary_groups',[]),evidence_published_ns=value.get('published_ns'),auxiliary_errors=value.get('errors',0),auxiliary_reason=value.get('auxiliary_reason'),auxiliary_status_state=value.get('auxiliary_status_state'),fixed_sensor_snapshot_sha256=value.get('fixed_sensor_snapshot_sha256'),fixed_sensor_faults=value.get('fixed_sensor_faults',{}))

class RearSensingNode(Node):
    def __init__(self):
        super().__init__('rear_sensing_node');self.ego=EgoHistory();self.attitudes=deque(maxlen=200);self.pending={};self.prepared={};self.frames={};self.auxiliary=AuxiliaryAdmission();self.errors=0
        self.declare_parameter('sensor_snapshot_file',str(SNAPSHOT),ParameterDescriptor(read_only=True))
        self.declare_parameter('sensor_snapshot_sha256',SNAPSHOT_SHA256,ParameterDescriptor(read_only=True))
        self.sensor_profiles=sensor_profiles(self.get_parameter('sensor_snapshot_file').value,self.get_parameter('sensor_snapshot_sha256').value);self.frame_faults={}
        self.on_demand=self.declare_parameter('d_rear_evidence_on_demand',False,
            ParameterDescriptor(read_only=True)).value
        if type(self.on_demand)is not bool:raise ValueError('D_REAR_EVIDENCE_ON_DEMAND_REQUIRES_BOOLEAN')
        self.request_required=not self.on_demand;self.request_received_ns=None;self.request_published_ns=None
        self.main_raw_latest=None;self.roof_reference_latest=None
        self.ray_files=RayFiles()
        self.archive_pub=self.create_publisher(String,'/dynamic_overtake/rear_ray_evidence',QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.pub=self.create_publisher(String,'/dynamic_overtake/rear_scene',QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Odometry,'/localization/odometry',self.odom,qos_profile_sensor_data)
        self.create_subscription(Imu,'/Imu',self.imu,QoSProfile(depth=50,reliability=ReliabilityPolicy.BEST_EFFORT))
        self._d_imu_subscription=attach(self,self.imu)
        main_qos=QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT)
        if self.on_demand:
            self.create_subscription(PointCloud2,'/lidar/points',self.main_raw,
                main_qos,raw=True)
        else:
            self.create_subscription(PointCloud2,'/lidar/points',
                lambda msg:self.cloud('main',msg),main_qos)
        self.create_subscription(String,'/dynamic_overtake/rear_raw_cloud',self.roof_reference,5)
        if self.on_demand:
            self.create_subscription(String,'/dynamic_overtake/rear_evidence_request',self.request,1)
        self.aux_sub=self.create_subscription(String,'/perception/rear_lidar_frame',self.rear_frame,1)
        self.create_timer(.02,self.process);self.create_timer(.1,self.publish)
    def request(self,msg):
        try:
            value=json.loads(msg.data);now=self.get_clock().now().nanoseconds
            published=value['published_ns'];required=value['required']
            if (type(published)is not int or type(required)is not bool or
                    not -.05<=(now-published)/1e9<=.6):raise ValueError('stale rear evidence request')
            self.request_required=required;self.request_received_ns=now;self.request_published_ns=published
            if not required:self.frames.clear();self.prepared.clear()
        except (ValueError,TypeError,KeyError):
            self.errors+=1
    def evidence_active(self,now):
        if not getattr(self,'on_demand',False):return True
        received=getattr(self,'request_received_ns',None);published=getattr(self,'request_published_ns',None)
        return bool(getattr(self,'request_required',False) and
            type(received)is int and 0<=now-received<=600_000_000 and
            type(published)is int and -.05<=(now-published)/1e9<=.6)
    def main_raw(self,raw):
        try:
            ns=source_stamp(raw);now=self.get_clock().now().nanoseconds
            if not -.05<=(now-ns)/1e9<=.6:return
            current=getattr(self,'main_raw_latest',None)
            if current is None or ns>current[0]:self.main_raw_latest=(ns,raw)
        except (ValueError,TypeError):self.errors+=1
    def odom(self,msg):
        if msg.header.frame_id.lstrip('/')!='map':return
        p=msg.pose.pose.position;q=msg.pose.pose.orientation;ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if self.ego.add(ns,(p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))),msg.twist.twist.linear.x):self.pending.clear();self.prepared.clear();self.frames.clear()
    def imu(self,msg):
        q=msg.orientation;norm=math.hypot(q.x,q.y,q.z,q.w);ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if ns<=0 or not math.isfinite(norm) or norm<1e-12 or msg.orientation_covariance[0]==-1:return
        if self.attitudes and ns<=self.attitudes[-1][0]:return
        x,y,z,w=(v/norm for v in (q.x,q.y,q.z,q.w));self.attitudes.append((ns,math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),math.asin(max(-1.,min(1.,2*(w*y-z*x))))))
    def cloud(self,kind,msg):
        profiles=getattr(self,'sensor_profiles',SENSORS)
        if msg.header.frame_id!=profiles[kind]['expected_frame_id']:
            if not hasattr(self,'frame_faults'):self.frame_faults={}
            self.frame_faults[kind]='FIXED_SENSOR_FRAME_MISMATCH';self.frames.pop(kind,None);self.errors+=1;return
        if getattr(self,'frame_faults',{}).get(kind):return
        ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if not -.05<=(self.get_clock().now().nanoseconds-ns)/1e9<=.6:return
        if ns<=self.frames.get(kind,{}).get('source_ns',0):return
        # Keep recent unmatched frames: IMU/odometry can arrive after XYZ.
        if getattr(self,'on_demand',False) and not self.evidence_active(
                self.get_clock().now().nanoseconds):
            for key in [key for key in self.pending if key[0]==kind]:del self.pending[key]
        self.pending[(kind,ns)]=msg
    def roof_reference(self,msg):
        try:
            reference=json.loads(msg.data)
            if getattr(self,'on_demand',False):
                ns=reference['source_ns'];now=self.get_clock().now().nanoseconds
                if type(ns)is not int or not -.05<=(now-ns)/1e9<=.6:return
                current=getattr(self,'roof_reference_latest',None)
                if current is None or ns>current['source_ns']:
                    self.roof_reference_latest=reference
                return
            self.cloud('roof',read_cloud(reference))
        except (ValueError,TypeError,KeyError,OSError):self.errors+=1
    def rear_frame(self,msg):
        if self.auxiliary.accept(msg.data,self.get_clock().now().nanoseconds):self.publish(archive=False,drain=False)
    def process(self):
        if not hasattr(self,'prepared'):self.prepared={}
        now=self.get_clock().now().nanoseconds
        if not self.evidence_active(now):
            self.frames.clear()
            self.prepared.clear()
            latest={}
            for (kind,ns),msg in self.pending.items():
                if ns>latest.get(kind,(0,None))[0]:latest[kind]=(ns,msg)
            self.pending={(kind,ns):msg for kind,(ns,msg) in latest.items()}
            return
        if getattr(self,'on_demand',False):
            main=getattr(self,'main_raw_latest',None);self.main_raw_latest=None
            roof=getattr(self,'roof_reference_latest',None);self.roof_reference_latest=None
            try:
                if main is not None:
                    self.cloud('main',deserialize_message(main[1],PointCloud2))
                if roof is not None:self.cloud('roof',read_cloud(roof))
            except (ValueError,TypeError,KeyError,OSError):self.errors+=1
            # A delayed pose/IMU sample can leave several raw epochs queued.
            # Processing that backlog makes the published ray epoch trail the
            # live tracking source even though a newer complete epoch exists.
            # Keep at most the newest complete frame and the newest newer
            # frame still awaiting its exact pose/attitude, per sensor.
            keep=set();by_kind={}
            for key,msg in self.pending.items():
                by_kind.setdefault(key[0],[]).append((key,msg))
            for rows in by_kind.values():
                rows.sort(key=lambda row:row[0][1],reverse=True)
                chosen=None
                for key,msg in rows:
                    ns=key[1]
                    if not -.05<=(now-ns)/1e9<=.6:continue
                    pose=self.ego.sample(ns)
                    att=min(self.attitudes,key=lambda row:abs(row[0]-ns)) if self.attitudes else None
                    if (pose is not None and att is not None and
                            abs(att[0]-ns)<=50_000_000):
                        chosen=key;break
                if chosen is not None:
                    keep.add(chosen)
                    newer=[key for key,_ in rows if key[1]>chosen[1]]
                    if newer:keep.add(max(newer,key=lambda key:key[1]))
                else:
                    fresh=[key for key,_ in rows
                        if -.05<=(now-key[1])/1e9<=.6]
                    if fresh:keep.add(max(fresh,key=lambda key:key[1]))
            self.pending={key:msg for key,msg in self.pending.items()
                if key in keep}
            self.prepared={key:value for key,value in self.prepared.items()
                if key in self.pending}
        updated=False
        for (kind,ns),msg in sorted(list(self.pending.items()),key=lambda row:row[0][1]):
            key=(kind,ns)
            if not -.05<=(now-ns)/1e9<=.6:
                del self.pending[key];self.prepared.pop(key,None);continue
            pose=self.ego.sample(ns);att=min(self.attitudes,key=lambda row:abs(row[0]-ns)) if self.attitudes else None
            if att is None or abs(att[0]-ns)>50_000_000:continue
            try:
                prepared=self.prepared.get(key)
                if prepared is None:
                    xyz=gravity_ground_heights(pointcloud_xyz(msg),att[1],att[2]);meta=getattr(self,'sensor_profiles',SENSORS)[kind]
                    # This ray work is independent of the exact map pose. Do
                    # it while source-time pose interpolation waits for its
                    # real successor, then attach that unmodified pose below.
                    # Planning validates the declared order before reusing it.
                    xyz=xyz[np.isfinite(xyz).all(axis=1)&(xyz[:,0]<=0.)&(xyz[:,2]<=meta['maximum_belt_z'])]
                    order=np.argsort(np.arctan2(xyz[:,1],xyz[:,0]))
                    xyz=xyz[order]
                    raw=np.asarray(xyz,dtype='<f8').tobytes()
                    row=dict(meta,source_ns=ns,
                        gravity_attitude_source_ns=att[0],
                        gravity_roll_rad=att[1],gravity_pitch_rad=att[2],
                        ray_count=len(xyz),azimuth_sorted=True,
                        xyz_f64_le=base64.b64encode(raw).decode())
                    prepared=(row,raw);self.prepared[key]=prepared
                if pose is None:continue
                row,raw=prepared;row=dict(row,ego_source_pose=pose[0])
                if getattr(self,'ray_files',None) is not None:row['xyz_file']=self.ray_files.write(raw,ns,kind)
                if ns>=self.frames.get(kind,{}).get('source_ns',0):
                    self.frames[kind]=row;updated=True
            except (ValueError,TypeError,OSError):self.errors+=1
            del self.pending[key];self.prepared.pop(key,None)
        # Publish a newly completed ray epoch immediately instead of waiting
        # up to another 100 ms timer phase. The regular timer still carries
        # auxiliary-only changes and no source timestamp is renewed here.
        if (updated and getattr(self,'on_demand',False) and
                getattr(self,'pub',None) is not None):
            self.publish(archive=False,drain=True)
    def publish(self,archive=True,drain=True):
        # Same mutually exclusive group: consume a queued complete source
        # frame before constructing evidence, retaining its original clock.
        if drain:
            with self.aux_sub.handle:taken=self.aux_sub.handle.take_message(self.aux_sub.msg_type,self.aux_sub.raw)
            if taken is not None:self.auxiliary.accept(taken[0].data,self.get_clock().now().nanoseconds)
        now=self.get_clock().now().nanoseconds;active=self.evidence_active(now)
        sensors=([v for v in self.frames.values() if -.05<=(now-v['source_ns'])/1e9<=.6]
            if active else [])
        auxiliary=self.auxiliary.snapshot(now);ns=auxiliary['source_ns']
        ready=bool(active and auxiliary['ready'] and any(row['name']=='d_roof_hdl64' for row in sensors));groups=auxiliary['groups'] if active else []
        faults=getattr(self,'frame_faults',{})
        value=dict(implementation_sha256=implementation_sha256(),actor_api_used=False,published_ns=now,sensors=sensors,auxiliary_ready=ready and not faults,auxiliary_source_ns=ns,auxiliary_reason=(auxiliary['reason'] if active else 'D_REAR_EVIDENCE_NOT_REQUESTED'),auxiliary_status_state=auxiliary['status_state'],auxiliary_groups=groups,errors=self.errors,pending_frames=len(self.pending),on_demand=getattr(self,'on_demand',False),request_active=active,fixed_sensor_snapshot_sha256=SNAPSHOT_SHA256,fixed_sensor_faults=faults)
        small=dict(value,sensors=[{k:v for k,v in row.items() if k!='xyz_f64_le'} for row in sensors])
        self.pub.publish(String(data=json.dumps(small,allow_nan=False,separators=(',',':'))))
        if archive and self.archive_pub.get_subscription_count():self.archive_pub.publish(String(data=json.dumps(value,allow_nan=False,separators=(',',':'))))

def main(args=None):
    rclpy.init(args=args);node=RearSensingNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
