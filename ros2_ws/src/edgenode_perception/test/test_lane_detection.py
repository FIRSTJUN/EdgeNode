import json
import time
from unittest.mock import Mock
import cv2
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage
from edgenode_perception.lane_pipeline import LanePipeline,BASELINE,KCITY
from edgenode_perception.lane_detection_node import LaneDetectionNode


def image(left=True,right=True,bend=0.):
    out=np.full((480,640,3),45,np.uint8)
    y=np.arange(220,341)
    for enabled,x in [(left,220-.6*(y-220)+bend*(y-280)**2),(right,420+.6*(y-220)+bend*(y-280)**2)]:
        if enabled:cv2.polylines(out,[np.c_[x,y].astype(np.int32)],False,(230,230,230),7)
    return out


def test_pair_outputs_supported_pixel_geometry_only():
    r,_=LanePipeline().process(image())
    assert r['detection_mode']=='PAIR' and abs(r['center_error_px'])<2
    assert r['left']['observed'] and r['right']['observed'] and r['centerline_px']
    assert r['center_error_m'] is None and r['geometry_units']=='PIXELS'
    assert not r['road_boundary_verified'] and not r['lane_change_allowed'] and not r['actuation_enabled']
    assert not r['adjacent_lane_centers'] and r['adjacent_lane_status']=='NOT_IMPLEMENTED'


def test_single_does_not_invent_observed_second_boundary_or_centerline():
    r,_=LanePipeline().process(image(right=False))
    assert r['detection_mode']=='SINGLE_INFERRED_CENTER'
    assert r['right'] is None and r['centerline_px']==[] and r['confidence']<=.55


def test_observation_loss_removes_geometry_immediately():
    p=LanePipeline();p.process(image())
    r,_=p.process(np.zeros((480,640,3),np.uint8))
    assert r['detection_mode']=='LOST' and r['confidence']==0
    assert r['left'] is None and r['right'] is None and not r['centerline_px']


def test_curved_lane_and_resolution_change_reset_priors():
    p=LanePipeline();r,_=p.process(image(bend=.001))
    assert r['detection_mode']=='PAIR'
    old=p.tracker
    r,_=p.process(cv2.resize(image(),(1280,960)))
    assert p.tracker is not old and r['image_size']==[1280,960]
    assert abs(r['lane_error_normalized'])<.05


def test_horizontal_stopline_suppression_is_optional_and_nonsemantic():
    p=LanePipeline(dict(KCITY,suppress_transverse_marks=True))
    im=np.full((480,640,3),45,np.uint8)
    for y in (230,270,310):cv2.rectangle(im,(20,y),(620,y+7),(255,255,255),-1)
    r,_=p.process(im)
    assert r['suppressed_transverse_pixels']>0
    assert r['confidence']==0 and r['lane_change_permission']=='UNKNOWN'


def test_blue_paint_does_not_approve_bus_lane_or_adjacent_lane():
    im=image();im[:,:,0]=255
    r,_=LanePipeline().process(im)
    assert r['bus_lane_status']=='UNKNOWN' and not r['lane_change_allowed']


@pytest.mark.parametrize('params',[dict(KCITY,roi_top_y_ratio=.8),dict(KCITY,geometry_tolerance_ratio=0.),dict(KCITY,lane_max_candidates=100)])
def test_invalid_config(params):
    with pytest.raises(ValueError):LanePipeline(params)


@pytest.fixture
def node():
    rclpy.init()
    n=LaneDetectionNode()
    for name in ('error_pub','conf_pub','mode_pub','geometry_pub','debug_pub'):setattr(n,name,Mock())
    try:yield n
    finally:n.destroy_node();rclpy.shutdown()


def message(node,im=None):
    msg=CompressedImage();msg.header.stamp=node.get_clock().now().to_msg();msg.header.frame_id='Camera-1'
    if im is not None:msg.data=cv2.imencode('.jpg',im)[1].tobytes()
    return msg


def test_default_disabled(node):
    node.receive(message(node,image()));node.heartbeat()
    node.geometry_pub.publish.assert_not_called()


def test_ros_header_counts_invalid_decode_and_sensor_loss(node):
    node.set_parameters([Parameter('enabled',value=True)])
    msg=message(node,image());node.receive(msg)
    r=json.loads(node.geometry_pub.publish.call_args.args[0].data)
    assert r['fresh'] and r['image_frame_id']=='Camera-1' and r['valid_image_counts']==1
    assert node.debug_pub.publish.call_args.args[0].header==msg.header
    node.last_receive=time.monotonic()-2
    node.heartbeat()
    r=json.loads(node.geometry_pub.publish.call_args.args[0].data)
    assert not r['fresh'] and r['confidence']==0 and r['center_error_m'] is None
    bad=message(node);node.receive(bad)
    r=json.loads(node.geometry_pub.publish.call_args.args[0].data)
    assert r['raw_image_counts']==2 and r['valid_image_counts']==1 and not r['fresh']


def test_repeat_timestamp_never_refreshes_valid_input(node):
    node.set_parameters([Parameter('enabled',value=True)])
    msg=message(node,image());node.receive(msg);node.receive(msg)
    r=json.loads(node.geometry_pub.publish.call_args.args[0].data)
    assert r['valid_image_counts']==1 and 'NON_MONOTONIC' in r['reason'] and not r['fresh']


def test_no_lane_is_distinct_from_missing_sensor(node):
    node.set_parameters([Parameter('enabled',value=True)])
    node.receive(message(node,np.zeros((480,640,3),np.uint8)))
    r=json.loads(node.geometry_pub.publish.call_args.args[0].data)
    assert r['fresh'] and r['detection_mode']=='LOST' and r['confidence']==0


def test_no_control_or_map_geometry_publishers(node):
    pubs=node.get_publisher_names_and_types_by_node(node.get_name(),'/')
    assert all(t.startswith('/perception/') or t in ('/rosout','/parameter_events') for t,_ in pubs)
    assert all(kind==['std_msgs/msg/String'] or 'lane_geometry' not in t for t,kind in pubs)
    assert not node.set_parameters([Parameter('roi_top_y_ratio',value=.1)])[0].successful
