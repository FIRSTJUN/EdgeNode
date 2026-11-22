"""Source-stamped reference diagnostics expire with ROS input freshness."""
import json,time
from unittest.mock import Mock
import cv2,numpy as np,rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage
from edgenode_perception.lane_detection_node import LaneDetectionNode


def test_reference_width_and_virtual_geometry_are_cleared_on_stale_input():
    rclpy.init(args=['--ros-args','-p','lane_reference_enabled:=true','-p','lane_edlines_enabled:=true',
        '-p','lane_geometry_validation_enabled:=true','-p','edlines_roi_only:=true'])
    node=LaneDetectionNode()
    try:
        for name in ('error_pub','conf_pub','mode_pub','geometry_pub','debug_pub','bev_debug_pub'):setattr(node,name,Mock())
        node.set_parameters([Parameter('enabled',value=True)])
        im=np.full((480,640,3),65,np.uint8)
        cv2.line(im,(240,210),(240,325),(20,200,230),9);cv2.line(im,(360,210),(360,325),(240,240,240),9)
        for _ in range(3):
            m=CompressedImage();m.header.stamp=node.get_clock().now().to_msg();m.header.frame_id='Camera-1';m.data=cv2.imencode('.jpg',im)[1].tobytes();node.receive(m)
        fresh=json.loads(node.geometry_pub.publish.call_args.args[0].data)
        assert fresh['fresh'] and fresh['lane_reference']['width']['status']=='VALID'
        assert fresh['lane_reference']['width']['clock_source']=='IMAGE_STAMP'
        node.last_receive=time.monotonic()-2;node.heartbeat()
        stale=json.loads(node.geometry_pub.publish.call_args.args[0].data)
        assert not stale['fresh'] and stale['lane_reference']['state']=='UNKNOWN'
        assert stale['lane_reference']['virtual_boundary'] is None
        assert node.pipeline.reference_builder.model is None
    finally:node.destroy_node();rclpy.shutdown()
