"""ROS debug header, UNCALIBRATED state and stale metric invalidation."""
import json
import time
from unittest.mock import Mock
import cv2
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage
from edgenode_perception.lane_detection_node import LaneDetectionNode


def test_live_style_bev_debug_is_uncalibrated_and_expires_with_input():
    rclpy.init(args=['--ros-args','-p','bev_enabled:=true','-p','bev_debug_mosaic:=true','-p','stabilization_enabled:=true'])
    node=LaneDetectionNode()
    try:
        for name in ('error_pub','conf_pub','mode_pub','geometry_pub','debug_pub','bev_debug_pub'):
            setattr(node,name,Mock())
        node.set_parameters([Parameter('enabled',value=True)])
        image=np.full((480,640,3),60,np.uint8)
        msg=CompressedImage();msg.header.stamp=node.get_clock().now().to_msg();msg.header.frame_id='Camera-1'
        msg.data=cv2.imencode('.jpg',image)[1].tobytes();node.receive(msg)
        r=json.loads(node.geometry_pub.publish.call_args.args[0].data)
        assert r['fresh'] and r['bev_status']=='UNCALIBRATED'
        assert r['lane_width_m'] is None and r['center_error_m'] is None and not r['ground_boundaries_base_m']
        debug=node.bev_debug_pub.publish.call_args.args[0]
        assert debug.header==msg.header
        assert cv2.imdecode(np.frombuffer(debug.data,np.uint8),1).shape==(480,640,3)
        composite=node.debug_pub.publish.call_args.args[0]
        assert cv2.imdecode(np.frombuffer(composite.data,np.uint8),1).shape==(960,1280,3)
        node.last_receive=time.monotonic()-2;node.heartbeat()
        stale=json.loads(node.geometry_pub.publish.call_args.args[0].data)
        assert not stale['fresh'] and stale['bev']['reason']=='NO_FRESH_IMAGE'
        assert not stale['calibration_verified'] and not stale['ground_boundaries_base_m']
        assert node.pipeline.last_bev_debug is None
    finally:
        node.destroy_node();rclpy.shutdown()
