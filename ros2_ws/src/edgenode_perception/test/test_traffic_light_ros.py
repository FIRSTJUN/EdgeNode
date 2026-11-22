"""Real ROS transport on test domain only; synthetic model, no driving nodes."""
import concurrent.futures,json,time
from types import SimpleNamespace
from unittest.mock import patch
import cv2,numpy as np,pytest,rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from edgenode_perception.traffic_light_node import TrafficLightNode


class FakeModel:
    names={0:'green',1:'red',2:'yellow'};task='detect'
    def predict(self,frame,**kw):
        def tensor(v):return SimpleNamespace(cpu=lambda:SimpleNamespace(tolist=lambda:v))
        return [SimpleNamespace(boxes=SimpleNamespace(xyxy=tensor([[20.,20.,35.,35.]]),cls=tensor([0.]),conf=tensor([.9])))]


@pytest.fixture
def environment():
    rclpy.init()
    with patch('ultralytics.YOLO',return_value=FakeModel()),patch('edgenode_perception.traffic_light_node.Path.is_file',return_value=True):
        node=TrafficLightNode()
    peer=Node('traffic_test_camera');executor=SingleThreadedExecutor();executor.add_node(node);executor.add_node(peer)
    try:yield node,peer,executor
    finally:
        executor.remove_node(node);executor.remove_node(peer);node.destroy_node();peer.destroy_node();executor.shutdown();rclpy.shutdown()


def test_compressed_camera_detection_debug_and_stale_unknown_over_ros(environment):
    node,peer,executor=environment;received=[];debug=[]
    sub=peer.create_subscription(String,'/perception/traffic_light_detections',lambda m:received.append(json.loads(m.data)),10)
    ds=peer.create_subscription(CompressedImage,'/perception/traffic_light/debug/compressed',debug.append,10)
    pub=peer.create_publisher(CompressedImage,'/camera/image/compressed',qos_profile_sensor_data)
    ok,data=cv2.imencode('.jpg',np.zeros((120,160,3),np.uint8));assert ok
    deadline=time.monotonic()+3
    while time.monotonic()<deadline and not any(p['state']=='GREEN' for p in received):
        msg=CompressedImage();msg.header.stamp=peer.get_clock().now().to_msg();msg.header.frame_id='Camera-1';msg.format='jpeg';msg.data=data.tobytes();pub.publish(msg)
        executor.spin_once(timeout_sec=.04)
    assert any(p['state']=='GREEN' and p['detections'][0]['class_name']=='green' for p in received)
    deadline=time.monotonic()+1.2
    while time.monotonic()<deadline:
        executor.spin_once(timeout_sec=.03)
    assert debug and debug[0].header.frame_id=='Camera-1'
    assert received[-1]['state']=='UNKNOWN' and received[-1]['status']=='STALE_OR_MISSING_IMAGE'
    assert received[-1]['source_stamp_ns']>0 and received[-1]['image_age_ms']>500
    assert all(not p['route_association_verified'] for p in received)


def test_hung_inference_cannot_block_unknown_heartbeat(environment):
    node,peer,executor=environment;now=node.get_clock().now().nanoseconds
    node.latest=dict(source_stamp_ns=now-600_000_000,receive_stamp_ns=now-600_000_000,detections=[],state='GREEN',status='OK')
    node.future=concurrent.futures.Future()
    received=[];sub=peer.create_subscription(String,'/perception/traffic_light_detections',lambda m:received.append(json.loads(m.data)),10)
    deadline=time.monotonic()+1
    while time.monotonic()<deadline and not received:executor.spin_once(timeout_sec=.03)
    assert received and received[-1]['state']=='UNKNOWN'
    assert not node.future.done()


def test_missing_model_is_unknown_and_has_no_control_publisher(environment):
    node,peer,executor=environment;node.model=None;node.model_error='MODEL_FILE_MISSING';received=[]
    sub=peer.create_subscription(String,'/perception/traffic_light_detections',lambda m:received.append(json.loads(m.data)),10)
    deadline=time.monotonic()+1
    while time.monotonic()<deadline and not received:executor.spin_once(timeout_sec=.03)
    assert received[-1]['state']=='UNKNOWN' and received[-1]['status']=='MODEL_UNAVAILABLE'
    assert node.future is None
    assert all(topic not in ['/ctrl_cmd','/planning/target_speed'] for topic,types in node.get_publisher_names_and_types_by_node('traffic_light_node','/'))


def test_decode_error_publishes_unknown_with_reason(environment):
    node,peer,executor=environment;received=[]
    sub=peer.create_subscription(String,'/perception/traffic_light_detections',lambda m:received.append(json.loads(m.data)),10)
    pub=peer.create_publisher(CompressedImage,'/camera/image/compressed',qos_profile_sensor_data)
    deadline=time.monotonic()+2
    while time.monotonic()<deadline and not any(p['status']=='INFERENCE_ERROR' for p in received):
        msg=CompressedImage();msg.header.stamp=peer.get_clock().now().to_msg();msg.format='jpeg';msg.data=b'invalid JPEG';pub.publish(msg)
        executor.spin_once(timeout_sec=.03)
    errors=[p for p in received if p['status']=='INFERENCE_ERROR']
    assert errors and all(p['state']=='UNKNOWN' and not p['detections'] for p in errors)
