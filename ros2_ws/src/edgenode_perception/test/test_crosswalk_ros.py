"""Synthetic compressed camera on an isolated test ROS domain; no control nodes."""
import json,time
import cv2,numpy as np,rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool,Float32,String
from edgenode_perception.crosswalk_detector import CrosswalkDetector
from test_crosswalk_logic import image


def test_compressed_camera_status_debug_and_stale_fallback():
    rclpy.init();detector=CrosswalkDetector();peer=Node('crosswalk_test_camera')
    ex=SingleThreadedExecutor();ex.add_node(detector);ex.add_node(peer)
    statuses=[];booleans=[];distances=[];debug=[]
    subs=[peer.create_subscription(String,'/perception/crosswalk/status',lambda m:statuses.append(json.loads(m.data)),10),
        peer.create_subscription(Bool,'/perception/crosswalk/detected',lambda m:booleans.append(m.data),10),
        peer.create_subscription(Float32,'/perception/crosswalk/distance',lambda m:distances.append(m.data),10),
        peer.create_subscription(CompressedImage,'/perception/crosswalk/debug/compressed',debug.append,10)]
    pub=peer.create_publisher(CompressedImage,'/camera/image/compressed',qos_profile_sensor_data)
    ok,encoded=cv2.imencode('.jpg',image());assert ok
    try:
        deadline=time.monotonic()+3.
        while time.monotonic()<deadline and not any(p.get('stable') for p in statuses):
            msg=CompressedImage();msg.header.stamp=peer.get_clock().now().to_msg();msg.header.frame_id='Camera-1';msg.format='jpeg';msg.data=encoded.tobytes()
            pub.publish(msg);ex.spin_once(timeout_sec=.03)
        assert any(p.get('stable') and p.get('distance_m') is not None for p in statuses)
        assert True in booleans and any(np.isfinite(d) for d in distances) and debug
        assert debug[-1].header.frame_id=='Camera-1'
        # Re-enabling cannot resurrect stable evidence from before disable.
        detector.set_parameters([Parameter('crosswalk_enabled',value=False)])
        deadline=time.monotonic()+.2
        while time.monotonic()<deadline:ex.spin_once(timeout_sec=.02)
        assert statuses[-1]['stable'] is False
        detector.set_parameters([Parameter('crosswalk_enabled',value=True)])
        deadline=time.monotonic()+.15
        while time.monotonic()<deadline:ex.spin_once(timeout_sec=.02)
        assert statuses[-1]['stable'] is False
        deadline=time.monotonic()+1.
        while time.monotonic()<deadline:ex.spin_once(timeout_sec=.03)
        assert statuses[-1]['detected'] is False and statuses[-1]['stable'] is False
        assert statuses[-1]['distance_m'] is None
    finally:
        ex.remove_node(detector);ex.remove_node(peer);detector.destroy_node();peer.destroy_node();ex.shutdown();rclpy.shutdown()
