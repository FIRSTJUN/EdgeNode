#!/usr/bin/env python3
"""Short independent live lane diagnostic, all outputs remapped away from existing nodes."""
import argparse
import json
import time
from pathlib import Path
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from edgenode_perception.lane_detection_node import LaneDetectionNode


def main():
    p=argparse.ArgumentParser();p.add_argument('--duration',type=float,default=10.)
    p.add_argument('--output',required=True);args=p.parse_args()
    if not 0<args.duration<=60:p.error('duration must be in (0,60]')
    out=Path(args.output);out.mkdir(parents=True,exist_ok=False)
    maps={k:'/perception/lane_validation/'+v for k,v in {
        '/perception/lane_error':'lane_error','/perception/lane_confidence':'lane_confidence',
        '/perception/lane_geometry':'lane_geometry','/perception/lane_detection_mode':'mode',
        '/perception/debug/lane_image/compressed':'debug/compressed'}.items()}
    remaps=['--ros-args','-r','lane_detection_node:__node:=lane_validation_node']
    for a,b in maps.items():remaps+=['-r',a+':='+b]
    rclpy.init(args=remaps)
    lane=LaneDetectionNode();lane.set_parameters([Parameter('enabled',value=True)])
    observer=rclpy.create_node('lane_record_only');rows=[];last=[0.];counts=[0];captures=[]
    observer.create_subscription(String,'/perception/lane_validation/lane_geometry',lambda m:rows.append(json.loads(m.data)),10)
    def camera(msg):
        counts[0]+=1
        if time.monotonic()-last[0]>.2 and counts[0]<=1800:
            name=f'camera_{counts[0]:04d}.bin';(out/name).write_bytes(bytes(msg.data));last[0]=time.monotonic()
            captures.append(dict(image_path=str(out/name),source_stamp_s=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,frame_id=msg.header.frame_id))
    observer.create_subscription(CompressedImage,'/camera/image/compressed',camera,qos_profile_sensor_data)
    executor=SingleThreadedExecutor();executor.add_node(lane);executor.add_node(observer)
    started=time.monotonic()
    try:
        while time.monotonic()-started<args.duration:executor.spin_once(timeout_sec=.02)
        summary=dict(source='CURRENT_ROS_LANE_SHADOW',duration_s=args.duration,raw_images=lane.raw_count,
                     valid_images=lane.valid_count,observer_images=counts[0],diagnostics=len(rows),
                     fresh_diagnostics=sum(r['fresh'] for r in rows),
                     actual_actuation_enabled=False,scene_accuracy_status='UNVERIFIED_WITHOUT_SCENE_AND_LABELS')
        (out/'captures.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in captures))
        (out/'status.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
        (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2))
    finally:
        executor.shutdown();lane.destroy_node();observer.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
