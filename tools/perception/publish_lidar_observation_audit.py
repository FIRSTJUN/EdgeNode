#!/usr/bin/env python3
"""Latched record visualization only: no safety, sensor or control publishers."""
import argparse,json,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from visualization_msgs.msg import Marker,MarkerArray
from geometry_msgs.msg import Point
from std_msgs.msg import String,Header
from sensor_msgs.msg import PointCloud2,PointField
from audit_lidar_occlusion import read_capture

TOPIC='/diagnostics/lidar_observation_audit'


def build(capture,raw,result):
    p=capture['packet'];stamp=p['stamp_s'];matrix=np.asarray(p['matrix_base_from_lidar'])
    if stamp!=result['source_stamp_s'] or capture['raw_metadata']['raw_sha256']!=result['raw_sha256']:
        raise ValueError('RECORD_AUDIT_IDENTITY_MISMATCH')
    header=Header(frame_id='base_link');header.stamp.sec,header.stamp.nanosec=divmod(round(stamp*1e9),10**9)
    base=np.asarray(raw)@matrix[:3,:3].T+matrix[:3,3]
    cloud=PointCloud2(header=header,height=1,width=len(base),is_bigendian=False,
        fields=[PointField(name=n,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,n in enumerate('xyz')],
        point_step=12,row_step=12*len(base),is_dense=True,data=np.asarray(base,dtype='<f4').tobytes())
    array=MarkerArray()
    def add(name,kind,color):
        m=Marker(header=header,ns=name,id=len(array.markers),type=kind,action=Marker.ADD)
        m.pose.orientation.w=1.;m.color.r,m.color.g,m.color.b,m.color.a=color;array.markers.append(m);return m
    colors=dict(NO_GROUND_RETURN=(.5,.5,.5,.35),GROUND_SUPPORT_LT4=(1.,1.,0.,.8),
        MODEL_SHADOW_CANDIDATE=(.7,0.,1.,.7),RETAINED_SUPPORT_UNQUALIFIED=(0.,1.,0.,1.),
        TF_INVALID=(1.,0.,0.,1.),SOURCE_TIME_INVALID=(1.,0.,0.,1.),PATH_CONTEXT_INVALID=(1.,0.,0.,1.),
        MODEL_FOV_REJECTED=(1.,.5,0.,.8))
    for reason,color in colors.items():
        rows=[r for r in result['cells'] if r['primary_reason']==reason]
        if not rows:continue
        m=add(reason,Marker.CUBE_LIST,color);m.scale.x=m.scale.y=.46;m.scale.z=.025
        m.points=[Point(x=float(r['center_base_xy_m'][0]),y=float(r['center_base_xy_m'][1]),z=-.32) for r in rows]
    m=add('occupied_original_NOT_REMOVED',Marker.CUBE_LIST,(1.,0.,0.,.7));size=capture['source']['spatial_occupancy']['voxel_size_m'];m.scale.x=m.scale.y=m.scale.z=size
    m.points=[Point(x=float((x+.5)*size),y=float((y+.5)*size),z=float((z+.5)*size)) for x,y,z in result['original_occupied_voxels']]
    m=add('near_four_UNKNOWN_identity_retained',Marker.CUBE_LIST,(1.,.6,0.,1.));m.scale.x=m.scale.y=m.scale.z=size*1.05
    targets={(8,-2,1),(8,-1,1),(8,0,1),(8,1,1)}
    m.points=[Point(x=float((x+.5)*size),y=float((y+.5)*size),z=float((z+.5)*size)) for x,y,z in result['original_occupied_voxels'] if (x,y,z) in targets]
    m=add('existing_trial_swept_body_UNVERIFIED',Marker.LINE_LIST,(0.,.8,1.,.8));m.scale.x=.03
    for rect in result['footprints_base']:
        for i in range(4):
            for a in [rect[i],rect[(i+1)%4]]:m.points.append(Point(x=float(a[0]),y=float(a[1]),z=0.))
    m=add('recorded_local_path',Marker.LINE_STRIP,(.1,.6,1.,1.));m.scale.x=.06
    m.points=[Point(x=float(x),y=float(y),z=0.) for x,y in result['path_base_xy']]
    m=add('MODEL_shadow_is_NOT_physical_occlusion_truth',Marker.TEXT_VIEW_FACING,(1.,1.,1.,1.));m.pose.position.x=7.;m.pose.position.y=5.;m.pose.position.z=2.;m.scale.z=.4
    m.text=(f"RECORDED {stamp:.3f} / NOT LIVE SAFETY\n"
        f"required {result['required_cell_count']} / supported {result['support_required_count']} / retained {result['retained_required_count']}\n"
        "gray=no ground; yellow=<4; purple=MODEL shadow; green=support only\n"
        "red=occupied; orange=near four RETAINED / PATH_UNKNOWN / NO EXECUTION")
    return cloud,array


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--capture-dir',type=Path,required=True);parser.add_argument('--audit',type=Path,required=True);args=parser.parse_args()
    c,raw=read_capture(args.capture_dir);r=json.loads(args.audit.read_text());cloud,markers=build(c,raw,r)
    rclpy.init(args=[]);n=Node('lidar_observation_audit_snapshot')
    until=time.monotonic()+1.5
    while time.monotonic()<until:rclpy.spin_once(n,timeout_sec=.05)
    topics=[TOPIC+'/points',TOPIC+'/markers',TOPIC+'/summary']
    if any(n.count_publishers(t) for t in topics):n.destroy_node();rclpy.shutdown();raise RuntimeError('AUDIT_TOPIC_ALREADY_OWNED')
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    cloud_pub=n.create_publisher(PointCloud2,topics[0],qos);marker_pub=n.create_publisher(MarkerArray,topics[1],qos);summary=n.create_publisher(String,topics[2],qos)
    cloud_pub.publish(cloud);marker_pub.publish(markers)
    summary.publish(String(data=json.dumps({k:v for k,v in r.items() if k not in ['cells','footprints_base','observed_cells','original_occupied_voxels']},allow_nan=False)))
    try:rclpy.spin(n)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:n.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
