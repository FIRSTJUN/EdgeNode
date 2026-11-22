#!/usr/bin/env python3
"""Operator-triggered bounded raw/TF/status capture only; never moves actors."""
import argparse,fcntl,hashlib,json,time
from collections import deque
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosidl_runtime_py.convert import message_to_ordereddict as convert
from sensor_msgs.msg import PointCloud2,CompressedImage
from std_msgs.msg import Float32,String
from morai_ros2_msgs.msg import CtrlCmd,GPSMessage
from nav_msgs.msg import Odometry,Path as RosPath
from morai_ros2_msgs.msg import EgoVehicleStatus,ObjectStatusList
from tf2_ros import Buffer,TransformListener,TransformException


def ns(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--duration-s',type=float,default=8.)
    p.add_argument('--audit-topics',action='store_true');args=p.parse_args()
    if not 4<=args.duration_s<=10:raise ValueError('BOUNDED_DURATION_4_TO_10_SECONDS_REQUIRED')
    args.output.mkdir(parents=True,exist_ok=False)
    lock=open('/tmp/edgenode_near_return_capture.lock','w')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise RuntimeError('EXISTING_NEAR_RETURN_CAPTURE_RUNNING')
    rclpy.init();node=Node('near_return_bounded_capture');buffer=Buffer();listener=TransformListener(buffer,node)
    samples={k:deque(maxlen=80 if k=='lidar' else 2000) for k in ('lidar','odom','ego','npc','global','local')}
    for key,topic,kind in [('lidar','/lidar/points',PointCloud2),('odom','/localization/odometry',Odometry),
        ('ego','/ego_vehicle_status',EgoVehicleStatus),('npc','/object_status',ObjectStatusList),
        ('global','/planning/global_path',RosPath),('local','/planning/local_path',RosPath)]:
        node.create_subscription(kind,topic,lambda msg,k=key:samples[k].append((ns(msg),msg)),qos_profile_sensor_data)
    audit={}
    if args.audit_topics:
        def note(topic,msg):
            item=audit.setdefault(topic,dict(count=0))
            item['count']+=1
            item['receipt_ros_s']=node.get_clock().now().nanoseconds/1e9
            item['source_stamp_ns']=ns(msg) if hasattr(msg,'header') else None
            item['stamp_basis']='SOURCE_HEADER' if hasattr(msg,'header') else 'RECEIPT_ONLY'
            if hasattr(msg,'header'):item['frame_id']=msg.header.frame_id
            if isinstance(msg,CompressedImage):item['compressed_bytes']=len(msg.data)
            elif isinstance(msg,CtrlCmd):item.update(accel=msg.accel,brake=msg.brake,steer=msg.front_steer)
            elif isinstance(msg,(String,Float32)):item['value']=msg.data
            else:item['sample']=convert(msg)
        for topic,kind in [('/camera/image/compressed',CompressedImage),('/gps',GPSMessage),
                ('/localization/status',String),('/planning/target_speed',Float32),
                ('/planning/lane_structure',String),('/planning/state',String),
                ('/planning/map_match_status',String),('/planning/drive_status',String),
                ('/ctrl_cmd',CtrlCmd)]:
            audit[topic]=dict(count=0)
            node.create_subscription(kind,topic,lambda msg,t=topic:note(t,msg),qos_profile_sensor_data)
    end=time.monotonic()+args.duration_s
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
    manifest=dict(audit=audit,collection_end_ros_s=node.get_clock().now().nanoseconds/1e9,
        graph_nodes=node.get_node_names(),
        command_owners={t:[e.node_name for e in node.get_publishers_info_by_topic(t)] for t in ('/planning/target_speed','/ctrl_cmd')},
        latest_inputs={k:dict(stamp_ns=v[-1][0],sample=convert(v[-1][1])) for k,v in samples.items() if v and k!='lidar'},
        latest_lidar_stamp_ns=samples['lidar'][-1][0] if samples['lidar'] else None,
        scope='OPERATOR_INVOKED_READ_ONLY_CAPTURE_NO_ACTOR_MOVEMENT',counts={k:len(v) for k,v in samples.items()},
        max_pair_skew_ns=50_000_000,use_sim_time=node.get_parameter('use_sim_time').value,pairs=[])
    for stamp,cloud in list(samples['lidar'])[-32:-2]:
        row=dict(lidar_stamp_ns=stamp,inputs={},tf={},context={},paired=False)
        selected={}
        for key in ('ego','npc','global','local'):
            if samples[key]:
                t,msg=min(samples[key],key=lambda v:abs(v[0]-stamp));selected[key]=msg
                row['inputs'][key]=dict(stamp_ns=t,skew_ns=t-stamp)
        before=[x for x in samples['odom'] if x[0]<=stamp];after=[x for x in samples['odom'] if x[0]>=stamp]
        if before and after:
            a=max(before,key=lambda v:v[0]);b=min(after,key=lambda v:v[0])
            row['odometry_bracket_ns']=[a[0],b[0]];row['odometry_bracket']=[convert(a[1]),convert(b[1])]
        try:
            for target,source in [('base_link',cloud.header.frame_id.lstrip('/')),('map','base_link')]:
                row['tf'][target+'__'+source]=convert(buffer.lookup_transform(target,source,Time(nanoseconds=stamp)))
            row['tf_status']='EXACT_REQUESTED_TIMES'
        except TransformException as exc:row.update(tf_status='UNKNOWN',tf_error=str(exc))
        row['paired']=bool(stamp>0 and len(selected)==4 and row.get('odometry_bracket_ns')
            and row['odometry_bracket_ns'][1]-row['odometry_bracket_ns'][0]<=100_000_000
            and max(abs(v['skew_ns']) for v in row['inputs'].values())<=50_000_000
            and row['tf_status']=='EXACT_REQUESTED_TIMES')
        if row['paired']:
            row['context']={k:convert(v) for k,v in selected.items()}
            row['lidar_layout']=dict(header=convert(cloud.header),fields=[convert(f) for f in cloud.fields],height=cloud.height,width=cloud.width,
                point_step=cloud.point_step,row_step=cloud.row_step,is_bigendian=cloud.is_bigendian,is_dense=cloud.is_dense,
                sha256=hashlib.sha256(cloud.data).hexdigest())
            np.savez_compressed(args.output/(str(stamp)+'.npz'),data=np.frombuffer(bytes(cloud.data),dtype=np.uint8))
        manifest['pairs'].append(row)
    (args.output/'manifest.json').write_text(json.dumps(manifest,indent=2))
    print('Complete exact-time pairs:',sum(r['paired'] for r in manifest['pairs']))
    node.destroy_node();rclpy.shutdown();lock.close()


if __name__=='__main__':main()
