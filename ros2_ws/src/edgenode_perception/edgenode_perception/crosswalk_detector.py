"""OpenCV camera-only auxiliary detector: never publishes vehicle commands."""
import json
import math
from dataclasses import fields
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool,Float32,String
from .crosswalk_logic import CrosswalkConfig,CrosswalkStability,detect_crosswalk,render_crosswalk_debug


class CrosswalkDetector(Node):
    def __init__(self):
        super().__init__('crosswalk_detector')
        defaults=CrosswalkConfig()
        for f in fields(defaults):
            value=getattr(defaults,f.name)
            self.declare_parameter(f.name,list(value) if isinstance(value,tuple) else value)
        for name,value in [('crosswalk_enabled',True),('camera_topic','/camera/image/compressed'),
            ('detection_hz',10.),('max_image_age_sec',.5),('publish_debug',True)]:self.declare_parameter(name,value)
        self.config=CrosswalkConfig(**{f.name:self.get_parameter(f.name).value for f in fields(defaults)})
        self.config.validate()
        hz=self.get_parameter('detection_hz').value
        if not math.isfinite(hz) or hz<=0:raise ValueError('INVALID_DETECTION_HZ')
        age=self.get_parameter('max_image_age_sec').value
        if not math.isfinite(age) or age<=0:raise ValueError('INVALID_IMAGE_TIMEOUT')
        self.detected_pub=self.create_publisher(Bool,'/perception/crosswalk/detected',10)
        self.distance_pub=self.create_publisher(Float32,'/perception/crosswalk/distance',10)
        self.y_pub=self.create_publisher(Float32,'/perception/crosswalk/nearest_stripe_y',10)
        self.status_pub=self.create_publisher(String,'/perception/crosswalk/status',10)
        self.debug_pub=self.create_publisher(CompressedImage,'/perception/crosswalk/debug/compressed',1)
        self.sub=self.create_subscription(CompressedImage,self.get_parameter('camera_topic').value,self.receive,qos_profile_sensor_data)
        self.pending=None;self.last_source=0;self.last_result=None;self.stability=CrosswalkStability()
        self.timer=self.create_timer(1/hz,self.tick)

    def receive(self,msg):self.pending=(msg,self.get_clock().now().nanoseconds)

    def tick(self):
        now=self.get_clock().now().nanoseconds;sample=self.pending
        reason='WAITING_FOR_IMAGE';fresh=False
        if sample:
            msg,received=sample;source=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            age=self.get_parameter('max_image_age_sec').value
            fresh=source>0 and 0<=now-source<=age*1e9 and 0<=now-received<=age*1e9
            reason='CAMERA_STALE'
        if fresh and source<self.last_source:
            fresh=False;reason='UNORDERED_CAMERA_FRAME';self.last_source=0
        if not self.get_parameter('crosswalk_enabled').value:fresh=False;reason='DISABLED'
        if fresh and source>self.last_source:
            self.last_source=source
            frame=cv2.imdecode(np.frombuffer(msg.data,np.uint8),cv2.IMREAD_COLOR)
            if frame is not None:
                result=detect_crosswalk(frame,self.config)
                result.update(stable=self.stability.update(result,source,self.config),source_stamp_ns=source,
                    schema=1,frame_id=msg.header.frame_id,source_topic=self.get_parameter('camera_topic').value)
                self.last_result=result
                if self.get_parameter('publish_debug').value:
                    ok,encoded=cv2.imencode('.jpg',render_crosswalk_debug(frame,result))
                    if ok:self.debug_pub.publish(CompressedImage(header=msg.header,format='jpeg',data=encoded.tobytes()))
            else:self.last_result=None;fresh=False;reason='IMAGE_DECODE_FAILED'
        result=dict(self.last_result or {})
        if not fresh or not result:
            self.stability.reset();self.last_result=None
            result.update(detected=False,stable=False,distance_m=None,nearest_stripe_y=None,reason=reason,
                score=0.,stripes=[],candidates=[],pattern_type=None,
                diagnostics=dict(processed=False,reason=reason))
        result.update(schema=1,publish_stamp_ns=now,source_stamp_ns=result.get('source_stamp_ns',0))
        self.detected_pub.publish(Bool(data=result['detected']))
        self.distance_pub.publish(Float32(data=float(result['distance_m']) if result.get('distance_m') is not None else math.nan))
        self.y_pub.publish(Float32(data=float(result['nearest_stripe_y']) if result.get('nearest_stripe_y') is not None else math.nan))
        self.status_pub.publish(String(data=json.dumps(result,allow_nan=False)))


def main(args=None):
    rclpy.init(args=args);node=CrosswalkDetector()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
