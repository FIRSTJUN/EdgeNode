#!/usr/bin/env python3
"""Read-only camera DDS endpoints, clocks and parked-vehicle evidence."""
import argparse
import json
import os
import time
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage,CameraInfo
from rosgraph_msgs.msg import Clock
from morai_ros2_msgs.msg import EgoVehicleStatus


def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--seconds',type=float,default=5); ap.add_argument('--output',required=True); a=ap.parse_args()
    out=Path(a.output); out.mkdir(parents=True,exist_ok=False)
    rclpy.init(); node=rclpy.create_node('camera_transport_audit'); images=[]; infos=[]; ego=[]; clocks=[]
    def image(m):
        im=cv2.imdecode(np.frombuffer(m.data,np.uint8),1)
        images.append(dict(stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,frame=m.header.frame_id,
            receive_monotonic_ns=time.monotonic_ns(),
            shape=None if im is None else list(im.shape)))
        if len(images)==1:(out/'camera.jpg').write_bytes(bytes(m.data))
    def vehicle(m):
        ego.append(dict(stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,
            position=[m.position.x,m.position.y,m.position.z],velocity=[m.velocity.x,m.velocity.y,m.velocity.z]))
    node.create_subscription(CompressedImage,'/camera/image/compressed',image,qos_profile_sensor_data)
    node.create_subscription(CameraInfo,'/camera/image/compressed/info',lambda m:infos.append(dict(k=list(m.k),d=list(m.d),width=m.width,height=m.height)),qos_profile_sensor_data)
    node.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',vehicle,qos_profile_sensor_data)
    node.create_subscription(Clock,'/clock',lambda m:clocks.append(m.clock.sec*10**9+m.clock.nanosec),qos_profile_sensor_data)
    start=time.monotonic()
    while time.monotonic()-start<a.seconds:rclpy.spin_once(node,timeout_sec=.05)
    endpoints={}
    for topic in ('/camera/image/compressed','/camera/image/compressed/info','/ctrl_cmd','/localization/odometry','/planning/local_path','/clock'):
        endpoints[topic]=[dict(node=x.node_name,namespace=x.node_namespace,type=x.topic_type,
            reliability=str(x.qos_profile.reliability),durability=str(x.qos_profile.durability),
            history=str(x.qos_profile.history),depth=x.qos_profile.depth) for x in node.get_publishers_info_by_topic(topic)]
    stamps=[m['stamp_ns'] for m in images]
    duration=(stamps[-1]-stamps[0])/1e9 if len(stamps)>1 else 0
    result=dict(environment={k:os.environ.get(k) for k in ('ROS_DOMAIN_ID','RMW_IMPLEMENTATION','ROS_LOCALHOST_ONLY')},
        use_sim_time=node.get_parameter('use_sim_time').value,camera_messages=len(images),camera_info_messages=len(infos),
        camera_stamp_rate_hz=(len(images)-1)/duration if duration>0 else None,
        image_stamps_strictly_increasing=all(b>a for a,b in zip(stamps,stamps[1:])) if len(stamps)>1 else None,
        clock_messages=len(clocks),publishers=endpoints,ego_messages=len(ego),
        max_abs_velocity_component=None if not ego else float(np.max(np.abs([x['velocity'] for x in ego]))),
        max_position_displacement_m=None if not ego else float(np.max(np.linalg.norm(np.array([x['position'] for x in ego])-ego[0]['position'],axis=1))),
        vehicle_command_messages_published=0,vehicle_driving_enabled_by_probe=False)
    (out/'samples.json').write_text(json.dumps(dict(images=images,infos=infos,ego=ego),indent=2))
    (out/'summary.json').write_text(json.dumps(result,indent=2)); print(json.dumps(result,indent=2))
    node.destroy_node(); rclpy.shutdown()
    if not images:raise SystemExit('CAMERA_NOT_RECEIVED')


if __name__=='__main__':main()
