#!/usr/bin/env python3
"""Bounded, subscription-only snapshot of live YOLO/route evidence. No commands."""
import argparse,hashlib,json,math,time
from collections import Counter
from pathlib import Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import String,Float32,Float64
from nav_msgs.msg import Path as RosPath,Odometry
from sensor_msgs.msg import CompressedImage,CameraInfo
from morai_ros2_msgs.msg import GetTrafficLightStatus
from rosidl_runtime_py.convert import message_to_ordereddict
from rclpy.qos import qos_profile_sensor_data


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',required=True,type=Path);p.add_argument('--duration',type=float,default=8.);p.add_argument('--save-camera',action='store_true',help='Save at most one original compressed frame per second');a=p.parse_args()
    if not 0<a.duration<=120:raise SystemExit('duration must be 0..120s')
    a.output.mkdir(parents=True,exist_ok=False);rclpy.init();node=Node('edgenode_traffic_evidence_snapshot');counts=Counter();states=Counter();routes={};signals=[]
    f=(a.output/'events.jsonl').open('x');start=time.monotonic()
    def save(topic,payload):
        counts[topic]+=1;f.write(json.dumps(dict(t_s=time.monotonic()-start,receive_ns=node.get_clock().now().nanoseconds,topic=topic,payload=payload),allow_nan=False)+'\n')
    def signal(msg):
        try:v=json.loads(msg.data)
        except ValueError:v=dict(error='INVALID_JSON')
        if not isinstance(v,dict):v=dict(error='INVALID_SCHEMA')
        signals.append(v);states[v.get('state','UNKNOWN')]+=1;save('/perception/traffic_light_detections',v)
    def route(msg):
        pts=[[p.pose.position.x,p.pose.position.y,p.pose.position.z] for p in msg.poses]
        key=hashlib.sha256(json.dumps(pts,separators=(',',':')).encode()).hexdigest()
        if key not in routes:routes[key]=dict(points=pts,frame_id=msg.header.frame_id)
        save('/planning/global_path',dict(route_sha256=key))
    def odom(msg):
        p=msg.pose.pose.position;q=msg.pose.pose.orientation
        save('/localization/odometry',dict(x=p.x,y=p.y,yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),source_stamp_ns=msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec))
    last_camera=[-1.]
    def camera(msg):
        t=time.monotonic()-start
        if t-last_camera[0]<1.:return
        last_camera[0]=t
        stamp=msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        filename=f'camera_{stamp}_{round(t*1000)}.compressed'
        (a.output/filename).write_bytes(bytes(msg.data))
        save('/camera/image/compressed',dict(source_stamp_ns=stamp,frame_id=msg.header.frame_id,format=msg.format,file=filename))
    subs=[node.create_subscription(String,'/perception/traffic_light_detections',signal,10),node.create_subscription(RosPath,'/planning/global_path',route,10),node.create_subscription(Odometry,'/localization/odometry',odom,10)]
    for topic,kind in [('/camera/image/compressed/info',CameraInfo),('/traffic_light_status',GetTrafficLightStatus)]:
        subs.append(node.create_subscription(kind,topic,lambda msg,n=topic:save(n,message_to_ordereddict(msg)),qos_profile_sensor_data))
    if a.save_camera:subs.append(node.create_subscription(CompressedImage,'/camera/image/compressed',camera,qos_profile_sensor_data))
    for name,kind in [('/planning/current_link',String),('/planning/local_path_progress_m',Float64),('/localization/gps_speed',Float32),('/planning/target_speed',Float32),('/planning/fsm_state',String)]:
        subs.append(node.create_subscription(kind,name,lambda msg,n=name:save(n,msg.data if isinstance(msg.data,str) or math.isfinite(msg.data) else None),qos_profile_sensor_data if kind!=String else 10))
    try:
        while time.monotonic()-start<a.duration:rclpy.spin_once(node,timeout_sec=.05)
    finally:node.destroy_node();rclpy.shutdown();f.close()
    (a.output/'routes.json').write_text(json.dumps(routes)+'\n')
    summary=dict(duration_s=time.monotonic()-start,counts=dict(counts),image_states=dict(states),route_versions=len(routes),
        last_detection=signals[-1] if signals else None,route_association_verified=False)
    (a.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps({k:v for k,v in summary.items() if k!='last_detection'},indent=2))


if __name__=='__main__':main()
