"""Opt-in diagnostic consumer. Has no path or command publisher."""
import json
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Path
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from .lane_bev import GroundBEV
from .lane_path_alignment import align, metric_center, unknown


def matrix(tf):
    v=tf.transform.translation; q=tf.transform.rotation
    quat=np.array([q.x,q.y,q.z,q.w]); norm=np.linalg.norm(quat)
    if not np.isfinite(norm) or abs(norm-1)>1e-5:raise ValueError('INVALID_TF_QUATERNION')
    x,y,z,w=quat
    t=np.eye(4); t[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    t[:3,3]=[v.x,v.y,v.z]
    if not np.all(np.isfinite(t)):raise ValueError('INVALID_TF_TRANSLATION')
    return t


class LanePathAlignmentNode(Node):
    def __init__(self):
        super().__init__('lane_path_alignment_diagnostics')
        self.declare_parameter('calibration_path','')
        self.declare_parameter('max_age_s',.5)
        self.limit=float(self.get_parameter('max_age_s').value)
        if not np.isfinite(self.limit) or not 0<self.limit<=1:raise ValueError('INVALID_MAX_AGE')
        self.projector=GroundBEV(self.get_parameter('calibration_path').value or None)
        self.path=None; self.last=None; self.last_stamp=None
        self.buffer=Buffer(); self.listener=TransformListener(self.buffer,self)
        self.pub=self.create_publisher(String,'/perception/lane_path_alignment',10)
        self.create_subscription(Path,'/planning/local_path',self.receive_path,1)
        self.create_subscription(String,'/perception/lane_geometry',self.receive,1)
        self.create_timer(.1,self.heartbeat)

    def receive_path(self,msg):self.path=msg

    def receive(self,msg):
        stamp=None;ns=None
        try:
            r=json.loads(msg.data); stamp=float(r['source_stamp_s'])
            ns=r.get('source_stamp_ns')
            if ns is not None:
                if type(ns) is not int or ns<=0 or not np.isfinite(stamp) or abs(ns/1e9-stamp)>2*abs(np.spacing(stamp)):
                    raise ValueError('INVALID_OR_INCONSISTENT_IMAGE_NANOSECONDS')
            else:ns=round(stamp*1e9)
            now=self.get_clock().now().nanoseconds*1e-9
            if not r.get('fresh') or not np.isfinite(stamp) or stamp<=0 or not 0<=now-stamp<=self.limit:
                raise ValueError('STALE_IMAGE')
            p=metric_center(r,self.projector)
            path=self.path
            if path is None:raise ValueError('NO_LOCAL_PATH')
            ps=path.header.stamp.sec+path.header.stamp.nanosec*1e-9
            if path.header.frame_id!='map' or ps<=0 or not 0<=now-ps<=self.limit or abs(stamp-ps)>self.limit:
                raise ValueError('INVALID_PATH_FRAME_OR_TIME')
            if any(x.header.frame_id not in ('','map') for x in path.poses):raise ValueError('MIXED_PATH_FRAMES')
            # Exact source time: never fall back to latest TF.
            query=Time(nanoseconds=ns)
            optical=self.buffer.lookup_transform('base_link',self.projector.calibration['optical_frame'],query)
            if not np.allclose(matrix(optical),self.projector.T,atol=1e-5,rtol=0):
                raise ValueError('OPTICAL_TF_CALIBRATION_MISMATCH')
            t=matrix(self.buffer.lookup_transform('map','base_link',query))
            result=align(p,[[x.pose.position.x,x.pose.position.y,x.pose.position.z] for x in path.poses],t)
            result.update(source_stamp_s=stamp,path_stamp_s=ps,tf_query_stamp_s=stamp,
                lane_center_ground_plane_m=((p-self.projector.origin)@np.column_stack((self.projector.forward,self.projector.left))).tolist(),
                source_stamp_ns=ns,tf_query_stamp_ns=ns,
                path_stamp_ns=path.header.stamp.sec*10**9+path.header.stamp.nanosec,
                calibration_sha256=self.projector.fingerprint,
                calibration_max_reprojection_px=self.projector.validation_error_px,
                calibration_control_max_error_m=self.projector.control_metrics['max_ground_error_m'],
                transform_confidence='VERIFIED_CALIBRATION_AND_TIMESTAMPED_TF; UNQUANTIFIED_ERROR',
                center_source=r['lane_reference']['center_source'])
        except Exception as exc:result=unknown(str(exc))
        result.update(measurement_stamp_ns=ns if type(ns) is int and ns>0 else None,
            measurement_stamp_s=stamp if stamp is not None and np.isfinite(stamp) else None,
            input_evidence=dict(calibration_available=self.projector.calibration is not None,
                local_path_available=self.path is not None,
                local_path_frame=None if self.path is None else self.path.header.frame_id,
                local_path_stamp_ns=None if self.path is None else self.path.header.stamp.sec*10**9+self.path.header.stamp.nanosec))
        self.last=result; self.last_stamp=stamp; self.heartbeat()

    def heartbeat(self):
        now=self.get_clock().now().nanoseconds*1e-9
        r=self.last
        if r is not None and r['status']=='VALID':
            path=self.path
            ps=None if path is None else path.header.stamp.sec+path.header.stamp.nanosec*1e-9
            if path is None or path.header.frame_id!='map' or not 0<=now-ps<=self.limit or not 0<=now-r['path_stamp_s']<=self.limit:
                r=unknown('NO_FRESH_LOCAL_PATH');self.last=None
        if self.last_stamp is None or not np.isfinite(self.last_stamp) or not 0<=now-self.last_stamp<=self.limit:
            r=unknown('NO_FRESH_IMAGE'); self.last=None
        self.pub.publish(String(data=json.dumps(r or unknown('WAITING'),allow_nan=False)))


def main(args=None):
    rclpy.init(args=args); node=LanePathAlignmentNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
