#!/usr/bin/env python3
"""Bounded read-only ROS camera/clock probe; never publishes vehicle commands."""
import argparse,json,time
from pathlib import Path
import cv2,numpy as np,rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage,CameraInfo
from rosgraph_msgs.msg import Clock

def main():
 p=argparse.ArgumentParser();p.add_argument('--seconds',type=float,default=12);p.add_argument('--output',required=True);a=p.parse_args()
 out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
 rclpy.init();node=rclpy.create_node('lane_camera_readonly_probe');rows=[];clocks=[];camera_info=[]
 def receive(m):
  wall=time.time();stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
  im=cv2.imdecode(np.frombuffer(m.data,np.uint8),1)
  row=dict(stamp_s=stamp,wall_s=wall,wall_age_s=wall-stamp,frame_id=m.header.frame_id,bytes=len(m.data),decoded=im is not None)
  if im is not None:
   row['shape']=list(im.shape);row['image_path']=str(out/f'camera_{len(rows):05d}.jpg');Path(row['image_path']).write_bytes(bytes(m.data))
  rows.append(row)
 node.create_subscription(CompressedImage,'/camera/image/compressed',receive,qos_profile_sensor_data)
 node.create_subscription(CameraInfo,'/camera/image/compressed/info',lambda m:camera_info.append(dict(width=m.width,height=m.height,k=list(m.k),d=list(m.d),distortion_model=m.distortion_model,frame_id=m.header.frame_id,stamp_s=m.header.stamp.sec+m.header.stamp.nanosec*1e-9)),qos_profile_sensor_data)
 node.create_subscription(Clock,'/clock',lambda m:clocks.append(m.clock.sec+m.clock.nanosec*1e-9),qos_profile_sensor_data)
 start=time.monotonic()
 while time.monotonic()-start<a.seconds:rclpy.spin_once(node,timeout_sec=.1)
 report=dict(camera_info_messages=len(camera_info),camera_info_sample=camera_info[-1] if camera_info else None,duration_s=time.monotonic()-start,camera_topic='/camera/image/compressed',qos='BEST_EFFORT VOLATILE',use_sim_time=node.get_parameter('use_sim_time').value,clock_messages=len(clocks),clock_first=clocks[0] if clocks else None,clock_last=clocks[-1] if clocks else None,frames=len(rows),decoded=sum(x['decoded'] for x in rows),monotonic_stamps=all(b['stamp_s']>a['stamp_s'] for a,b in zip(rows,rows[1:])),samples=rows)
 (out/'probe.json').write_text(json.dumps(report,indent=2));(out/'manifest.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in rows if x['decoded']));print(json.dumps({k:v for k,v in report.items() if k!='samples'},indent=2));node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
