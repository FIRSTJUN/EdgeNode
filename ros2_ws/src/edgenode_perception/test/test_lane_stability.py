"""Regression: current evidence only, stale invalidation and diagnostics."""
import json
import time
from unittest.mock import Mock
import cv2
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage
from edgenode_perception.lane_detection_node import LaneDetectionNode
from edgenode_perception.lane_pipeline import LanePipeline,KCITY


def road():
    im=np.full((480,640,3),45,np.uint8)
    cv2.line(im,(220,215),(140,340),(20,220,240),7)
    cv2.line(im,(420,215),(500,340),(230,230,230),7)
    return im


def test_track_memory_never_becomes_observed_geometry_and_expires():
    p=LanePipeline();r,_=p.process(road());tid=r['right']['track_id']
    again,_=p.process(road());assert again['right']['track_id']==tid
    blank=np.zeros_like(road())
    for _ in range(6):
        missing,_=p.process(blank)
        assert missing['left'] is None and missing['right'] is None
        assert missing['lane_status']=='UNKNOWN'
    recovered,_=p.process(road());assert recovered['right']['track_id']!=tid
    assert recovered['right']['observation_age_frames']==0
    json.dumps(recovered,allow_nan=False)


def test_partial_ridge_rejects_one_sided_pavement_and_transverse_marks():
    for style in ['pavement','crosswalk']:
        im=np.full((480,640,3),45,np.uint8)
        if style=='pavement':cv2.rectangle(im,(420,210),(639,345),(230,230,230),-1)
        else:
            for y in [230,260,290]:cv2.rectangle(im,(10,y),(630,y+8),(230,230,230),-1)
        r,_=LanePipeline().process(im)
        assert r['lane_status']=='UNKNOWN'
        assert r['stage_counts']['raw_row_runs']>=r['stage_counts']['eligible_row_runs']


@pytest.fixture
def node():
    rclpy.init();n=LaneDetectionNode()
    for name in ['error_pub','conf_pub','mode_pub','geometry_pub','debug_pub']:setattr(n,name,Mock())
    n.set_parameters([Parameter('enabled',value=True)])
    try:yield n
    finally:n.destroy_node();rclpy.shutdown()


def last(n):return json.loads(n.geometry_pub.publish.call_args.args[0].data)

def feed(n):
    m=CompressedImage();m.header.stamp=n.get_clock().now().to_msg();m.data=cv2.imencode('.jpg',road())[1].tobytes();n.receive(m)


def test_waiting_is_distinct_from_expired_observation(node):
    node.heartbeat();assert last(node)['freshness_status']=='WAITING'
    feed(node);assert last(node)['fresh'] and last(node)['confidence_valid']
    assert last(node)['processing_ms']>=0
    node.last_receive=time.monotonic()-1
    node.heartbeat();r=last(node)
    assert r['freshness_reason']=='RECEIVE_TIMEOUT'
    assert r['left'] is None and r['right'] is None and r['confidence']==0
    assert node.last_report is None
    # A clock correction cannot resurrect an expired result.
    node.last_receive=time.monotonic();node.source=node.get_clock().now().nanoseconds*1e-9
    node.heartbeat();assert not last(node)['fresh']


def test_source_age_and_processing_age_have_distinct_reasons(node):
    feed(node);node.source-=1;node.heartbeat()
    assert last(node)['freshness_reason']=='SOURCE_TIMEOUT'
    feed(node);node.last_receive=time.monotonic()-1;node.processing_ms=600;node.heartbeat()
    assert last(node)['freshness_reason']=='PROCESSING_TIMEOUT'


def test_latest_image_queue_is_bounded(node):
    assert node.sub.qos_profile.depth==1
