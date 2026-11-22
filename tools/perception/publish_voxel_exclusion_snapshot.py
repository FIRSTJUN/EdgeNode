#!/usr/bin/env python3
"""Publish a labeled historical counterfactual to diagnostic-only RViz topics."""
import argparse,json,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker,MarkerArray
from std_msgs.msg import String
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from voxel_exclusion_trial import digest,SCOPE

TOPIC='/diagnostics/voxel_exclusion_trial/markers'
STATUS='/diagnostics/voxel_exclusion_trial/comparison'


def build(record,result):
    source=record['source'];stamp=result['stamp_s'];size=source['spatial_occupancy']['voxel_size_m']
    if result.get('scope')!=SCOPE or digest(source)!=result.get('original_source_sha256'):
        raise ValueError('RECORD_RESULT_IDENTITY_MISMATCH')
    tf=record['tf']['map<-base_link']
    if tf['requested_stamp_s']!=stamp:raise ValueError('EXACT_RECORDED_TF_REQUIRED')
    rotation=Rotation.from_quat(tf['quaternion']).as_matrix();translation=np.array(tf['translation'])
    output=MarkerArray()
    def add(name,kind,color):
        m=Marker();m.header.frame_id='map';m.header.stamp.sec,m.header.stamp.nanosec=divmod(round(stamp*1e9),10**9)
        m.ns=name;m.id=len(output.markers);m.type=kind;m.action=Marker.ADD;m.pose.orientation.w=1.
        m.color.r,m.color.g,m.color.b,m.color.a=color;output.markers.append(m);return m
    def points(base):
        a=np.asarray(base,float).reshape(-1,3)@rotation.T+translation
        return [Point(x=float(p[0]),y=float(p[1]),z=float(p[2])) for p in a]
    original=source['spatial_occupied_voxels'];excluded=result['excluded_voxels'];selected=set(map(tuple,excluded))
    retained=[c for c in original if tuple(c) not in selected]
    for name,cells,color,scale in [('original_occupied_gray',original,(.6,.6,.6,.3),size),
        ('trial_retained_cyan',retained,(0.,1.,1.,.8),size*.7),
        ('counterfactual_excluded_magenta_NOT_FILTER_RULE',excluded,(1.,0.,1.,1.),size*.95)]:
        m=add(name,Marker.CUBE_LIST,color);m.scale.x=m.scale.y=m.scale.z=scale
        m.points=points((np.asarray(cells).reshape(-1,3)+.5)*size)
    envelope=add('trial_swept_footprint',Marker.LINE_LIST,(1.,.7,0.,.8));envelope.scale.x=.035
    for rectangle in result['original'].get('footprints_base_m',[]):
        for i in range(4):
            a,b=rectangle[i],rectangle[(i+1)%4]
            envelope.points.extend(points([[*a,0.],[*b,0.]]))
    from edgenode_planning.current_path_occupancy import map_to_base
    path=add('recorded_operational_local_path',Marker.LINE_STRIP,(.2,.4,1.,1.));path.scale.x=.1
    xy=map_to_base(source['local_points_xyz'],source['ego_map']);path.points=points(np.c_[xy,np.zeros(len(xy))])
    text=add('COUNTERFACTUAL_RECORD_NOT_LIVE_SAFETY',Marker.TEXT_VIEW_FACING,(1.,1.,1.,1.));text.scale.z=.45
    text.pose.position.x=float(translation[0]);text.pose.position.y=float(translation[1]);text.pose.position.z=float(translation[2]+4.)
    text.text=(f"RECORDED TRIAL {stamp:.3f} / NOT LIVE SAFETY\n"
        f"Original: {result['original']['status']} hits={result['original_intersection_count']}\n"
        f"Exclude 4 only: {result['trial']['status']} hits={result['trial_intersection_count']}\n"
        "Magenta=excluded in trial only / Cyan=retained\nSTOP / EXECUTION_NOT_AUTHORIZED")
    return output


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--record',required=True);p.add_argument('--result',required=True);args=p.parse_args()
    record=json.loads(Path(args.record).read_text());result=json.loads(Path(args.result).read_text());array=build(record,result)
    rclpy.init(args=[]);node=Node('voxel_exclusion_trial_snapshot')
    end=time.monotonic()+1.5
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
    if node.count_publishers(TOPIC) or node.count_publishers(STATUS):
        node.destroy_node();rclpy.shutdown();raise RuntimeError('DIAGNOSTIC_TOPIC_ALREADY_OWNED')
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    markers=node.create_publisher(MarkerArray,TOPIC,qos);summary=node.create_publisher(String,STATUS,qos)
    markers.publish(array);summary.publish(String(data=json.dumps(result,allow_nan=False)))
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
