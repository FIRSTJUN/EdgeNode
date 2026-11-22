#!/usr/bin/env python3
"""Bounded, read-only MORAI candidate/selection audit. No actuator publishers."""
import argparse
from collections import Counter
import json
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Path as RosPath, Odometry
from std_msgs.msg import String
from morai_ros2_msgs.msg import EgoVehicleStatus, ObjectStatusList, CtrlCmd
from sensor_msgs.msg import PointCloud2
from rosidl_runtime_py.convert import message_to_ordereddict


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--duration-s',type=float,default=8.)
    args=parser.parse_args()
    if not 2<=args.duration_s<=30:raise ValueError('DURATION_2_TO_30_SECONDS_REQUIRED')
    rclpy.init();node=Node('morai_overtake_read_only_audit')
    latest={};counts=Counter();states=Counter();candidate_counts=[];selected_counts=[]
    topics={
        '/planning/avoidance_shadow':String,'/planning/avoidance_input_diagnostics':String,
        '/planning/morai_overtake_selection':String,'/planning/function_test_obstacle':String,
        '/planning/simulation_drive_status':String,'/control/morai_selected_path_status':String,
        '/planning/lane_structure':String,'/planning/local_path_context':String,
        '/planning/corner_speed_profile':String,'/perception/lane_occupancy':String,
        '/planning/global_path':RosPath,'/planning/local_path':RosPath,
        '/control/selected_path':RosPath,'/localization/odometry':Odometry,
        '/ego_vehicle_status':EgoVehicleStatus,'/object_status':ObjectStatusList,
        '/lidar/points':PointCloud2,'/ctrl_cmd':CtrlCmd}
    def receive(topic,msg):
        counts[topic]+=1
        if isinstance(msg,String):
            try:value=json.loads(msg.data)
            except ValueError:value=msg.data
        elif isinstance(msg,RosPath):
            value=dict(stamp_s=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
                frame_id=msg.header.frame_id,points=[[p.pose.position.x,p.pose.position.y,p.pose.position.z] for p in msg.poses])
        elif isinstance(msg,PointCloud2):
            value=dict(stamp_s=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
                frame_id=msg.header.frame_id,point_count=msg.width*msg.height)
        else:value=message_to_ordereddict(msg)
        latest[topic]=dict(received_ros_s=node.get_clock().now().nanoseconds/1e9,data=value)
        if topic=='/planning/avoidance_shadow' and isinstance(value,dict):
            candidate_counts.append(len((value.get('source') or {}).get('candidate_points_xyz') or []))
        if topic=='/planning/morai_overtake_selection' and isinstance(value,dict):
            states[(str(value.get('state')),str(value.get('reasons')))]+=1
        if topic=='/control/selected_path':selected_counts.append(len(msg.poses))
    subscriptions=[node.create_subscription(kind,topic,lambda msg,t=topic:receive(t,msg),qos_profile_sensor_data)
        for topic,kind in topics.items()]
    end=time.monotonic()+args.duration_s
    try:
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
        report=dict(scope='LIVE_ROS_READ_ONLY_NO_VEHICLE_COMMANDS',duration_s=args.duration_s,
            counts=dict(counts),graph_nodes=node.get_node_names(),latest=latest,
            owners={topic:[dict(name=e.node_name,namespace=e.node_namespace) for e in node.get_publishers_info_by_topic(topic)] for topic in topics},
            candidate_point_counts=sorted(set(candidate_counts)),selected_path_point_counts=sorted(set(selected_counts)),
            overtake_transitions=[dict(state=k[0],reasons=k[1],count=v) for k,v in states.items()])
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
        print(json.dumps({k:v for k,v in report.items() if k not in ('latest','owners')},ensure_ascii=False))
    finally:
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
