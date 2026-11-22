#!/usr/bin/env python3
"""Read-only persistent sensor observer for native publisher disconnect diagnosis.

No command publishers, resets, parameter changes or automatic process restarts.
Counters are bounded; only the first image bytes and latest status are stored.
"""
import argparse
import json
import os
import time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage,CameraInfo,Imu,PointCloud2
from morai_ros2_msgs.msg import EgoVehicleStatus,GPSMessage


def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--output',required=True); a=ap.parse_args()
    out=Path(a.output); out.mkdir(parents=True,exist_ok=False)
    rclpy.init(); node=rclpy.create_node('camera_reception_observer')
    start=time.monotonic(); counts={}; last=None
    def receive(m,topic):
        nonlocal last
        counts[topic]=counts.get(topic,0)+1
        if topic=='/camera/image/compressed':
            last=m.header.stamp.sec*10**9+m.header.stamp.nanosec
            if counts[topic]==1:(out/'first_camera.jpg').write_bytes(bytes(m.data))
    for cls,topic in [(CompressedImage,'/camera/image/compressed'),(CameraInfo,'/camera/image/compressed/info'),
                      (Imu,'/Imu'),(PointCloud2,'/lidar/points'),(EgoVehicleStatus,'/ego_vehicle_status'),(GPSMessage,'/gps')]:
        node.create_subscription(cls,topic,lambda m,t=topic:receive(m,t),qos_profile_sensor_data)
    def status():
        result=dict(pid=os.getpid(),node=node.get_name(),elapsed_s=time.monotonic()-start,counts=counts,
            last_camera_stamp_ns=last,source_age_s=None if last is None else (node.get_clock().now().nanoseconds-last)/1e9,
            vehicle_command_publishers=0,calibration_verified=False,read_only=True)
        temporary=out/'status.tmp'; temporary.write_text(json.dumps(result,indent=2)); temporary.replace(out/'status.json')
    node.create_timer(1.,status); status()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        status(); node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
