"""Opt-in actual-model transport smoke test, synthetic camera only.
Run in an unused ROS_DOMAIN_ID with ROS_LOCALHOST_ONLY=1.
"""
import os
if os.environ.get('ROS_DOMAIN_ID', '0') == '0' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    raise RuntimeError('Use an isolated nonzero ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1')
import time,json
import cv2,numpy as np,rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from edgenode_perception.traffic_light_detector import TrafficLightDetector
import torch
from ultralytics import YOLO
torch.cuda.init()
rclpy.init(args=['--ros-args','-p','backend:=yolo','-p','yolo_model_path:=/workspace/models/traffic_light_left_turn/train_v1/weights/best.pt'])
n=TrafficLightDetector();peer=Node('intersection_offline_camera');ex=SingleThreadedExecutor();ex.add_node(n);ex.add_node(peer)
seen=[]
sub=peer.create_subscription(String,'/perception/traffic_light/detections',lambda m:seen.append(json.loads(m.data)),10)
pub=peer.create_publisher(CompressedImage,'/camera/image/compressed',qos_profile_sensor_data)
_,data=cv2.imencode('.jpg',np.zeros((480,640,3),np.uint8))
try:
    deadline=time.monotonic()+60
    next_frame=0.
    while time.monotonic()<deadline and not any('stamp' in p for p in seen):
        msg=CompressedImage();msg.header.stamp=peer.get_clock().now().to_msg();msg.header.frame_id='Camera-1';msg.format='jpeg';msg.data=data.tobytes()
        if time.monotonic() >= next_frame:
            pub.publish(msg)
            next_frame=time.monotonic()+.1
        ex.spin_once(timeout_sec=.01)
        time.sleep(.001)
    assert n.yolo_model is not None, 'model not loaded'
    assert any('stamp' in p and p['image_width']==640 for p in seen), 'no inference payload over ROS'
    print('YOLO26 actual-model /camera/image/compressed -> /perception/traffic_light/detections PASS')
finally:
    ex.remove_node(n);ex.remove_node(peer);n.destroy_node();peer.destroy_node();ex.shutdown();rclpy.shutdown()
