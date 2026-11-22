"""Independent camera-only diagnostic node. No road-frame or control outputs."""
import json
import hashlib
import math
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Float32, String
from .lane_pipeline import LanePipeline, KCITY
from .lane_reference import empty_reference


class LaneDetectionNode(Node):
    def __init__(self):
        super().__init__('lane_detection_node')
        for key,value in dict(KCITY,enabled=False,camera_topic='/camera/image/compressed',
                              input_timeout_s=.5,publish_debug=True,compare_baseline_debug=False,bev_calibration_path="").items():
            self.declare_parameter(key,value)
        self.pipeline=LanePipeline({key:self.get_parameter(key).value for key in KCITY},
                                   calibration=self.get_parameter("bev_calibration_path").value or None)
        self.baseline=LanePipeline(dict(KCITY))
        self.baseline_debug_pub=self.create_publisher(CompressedImage,
            '/perception/debug/lane_baseline/compressed',3)
        self.bev_debug_pub=self.create_publisher(CompressedImage,
            "/perception/debug/lane_bev/compressed",3)
        self.timeout=float(self.get_parameter('input_timeout_s').value)
        if not math.isfinite(self.timeout) or not 0<self.timeout<=1.:
            raise ValueError('INVALID_INPUT_TIMEOUT')
        self.add_on_set_parameters_callback(self.validate_parameters)
        self.error_pub=self.create_publisher(Float32,'/perception/lane_error',10)
        self.conf_pub=self.create_publisher(Float32,'/perception/lane_confidence',10)
        self.mode_pub=self.create_publisher(String,'/perception/lane_detection_mode',10)
        self.geometry_pub=self.create_publisher(String,'/perception/lane_geometry',10)
        self.debug_pub=self.create_publisher(CompressedImage,'/perception/debug/lane_image/compressed',3)
        self.sub=self.create_subscription(CompressedImage,self.get_parameter('camera_topic').value,
                                          self.receive,QoSProfile(depth=1,history=HistoryPolicy.KEEP_LAST,
                                              reliability=ReliabilityPolicy.BEST_EFFORT))
        self.ingress_source_age=None
        self.processing_ms=None
        self.last_receive=None
        self.raw_receive=None
        self.source=None
        self.source_ns=None
        self.raw_count=0
        self.valid_count=0
        self.last_report=None
        self.failure='WAITING_FOR_IMAGE'
        self.create_timer(.1,self.heartbeat)

    def validate_parameters(self,parameters):
        return SetParametersResult(successful=all(p.name=='enabled' for p in parameters),
                                   reason='Image pipeline configuration is fixed at startup')

    def receive(self,msg):
        callback_started=time.monotonic()
        self.raw_count+=1
        self.raw_receive=time.monotonic()
        if not self.get_parameter('enabled').value:return
        stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        stamp=stamp_ns/1e9
        now=self.get_clock().now().nanoseconds*1e-9
        self.ingress_source_age=now-stamp
        try:
            if stamp<=0 or not 0<=now-stamp<=self.timeout:
                raise ValueError('INVALID_OR_STALE_SOURCE_STAMP')
            if self.source is not None and now<self.source-self.timeout:
                self.pipeline.reset();self.baseline.reset();self.source=None;self.last_receive=None
            if self.source is not None and stamp<=self.source:
                raise ValueError('NON_MONOTONIC_IMAGE_STAMP')
            if self.last_receive is not None and time.monotonic()-self.last_receive>self.timeout:
                self.pipeline.reset();self.baseline.reset()
            if len(msg.data)>12*1024*1024:raise ValueError('COMPRESSED_IMAGE_BUDGET')
            image=cv2.imdecode(np.frombuffer(msg.data,dtype=np.uint8),cv2.IMREAD_COLOR)
            digest=hashlib.sha256(bytes(msg.data)).hexdigest()
            report,debug=self.pipeline.process(image,self.get_parameter('publish_debug').value,frame_id=msg.header.frame_id,timestamp_s=stamp,source_image_sha256=digest)
            if self.get_parameter('compare_baseline_debug').value:
                baseline,before=self.baseline.process(image,True)
                report['baseline_comparison']={key:baseline[key] for key in
                    ('confidence','detection_mode','center_x_px','processing_ms')}
                ok,jpeg=cv2.imencode('.jpg',before,[int(cv2.IMWRITE_JPEG_QUALITY),80])
                if ok:
                    out=CompressedImage();out.header=msg.header;out.format='jpeg';out.data=jpeg.tobytes()
                    self.baseline_debug_pub.publish(out)
            if self.pipeline.last_bev_debug is not None:
                ok,jpeg=cv2.imencode('.jpg',self.pipeline.last_bev_debug,[int(cv2.IMWRITE_JPEG_QUALITY),80])
                if ok:
                    out=CompressedImage();out.header=msg.header;out.format='jpeg';out.data=jpeg.tobytes()
                    self.bev_debug_pub.publish(out)
            report['image_frame_id']=msg.header.frame_id
            report['source_image_sha256']=digest
            self.last_receive=callback_started;self.source=stamp;self.valid_count+=1
            self.source_ns=stamp_ns
            self.failure='';self.last_report=report
            if debug is not None:
                ok,jpeg=cv2.imencode('.jpg',debug,[int(cv2.IMWRITE_JPEG_QUALITY),80])
                if ok:
                    out=CompressedImage();out.header=msg.header;out.format='jpeg';out.data=jpeg.tobytes()
                    self.debug_pub.publish(out)
        except Exception as exc:
            self.pipeline.reset();self.baseline.reset();self.last_report=None;self.failure=str(exc)
        self.processing_ms=(time.monotonic()-callback_started)*1000
        self.heartbeat()

    def heartbeat(self):
        if not self.get_parameter('enabled').value:return
        receive_age=None if self.last_receive is None else time.monotonic()-self.last_receive
        source_age=None if self.source is None else self.get_clock().now().nanoseconds*1e-9-self.source
        fresh=(self.last_report is not None and receive_age is not None and source_age is not None
               and 0<=receive_age<=self.timeout and 0<=source_age<=self.timeout)
        if fresh:
            freshness_reason='FRESH'
            report=dict(self.last_report)
        else:
            if self.failure:
                freshness_reason=self.failure
            elif source_age is not None and source_age<0:
                freshness_reason='CLOCK_ROLLBACK'
            elif self.processing_ms is not None and self.processing_ms>self.timeout*1000:
                freshness_reason='PROCESSING_TIMEOUT'
            elif receive_age is not None and receive_age>self.timeout:
                freshness_reason='RECEIVE_TIMEOUT'
            else:
                freshness_reason='SOURCE_TIMEOUT'
            self.pipeline.reset();self.baseline.reset()
            self.last_report=None
            report=dict(mode='SHADOW_ONLY',actuation_enabled=False,geometry_units='PIXELS',
                        lane_error_normalized=0.,confidence=0.,detection_mode='UNKNOWN',left=None,right=None,
                        center_x_px=None,center_error_px=None,center_error_m=None,centerline_px=[],
                        adjacent_lane_centers=[],adjacent_lane_status='NOT_IMPLEMENTED',
                        lane_change_allowed=False,lane_change_permission='UNKNOWN',
                        calibration_verified=False,road_boundary_verified=False,
                        reason=freshness_reason,lane_status='UNKNOWN',center_source='NONE',
                        observed_center_x_px=None,inferred_center_x_px=None,bev_status='UNCALIBRATED',
                        bev=dict(status='UNCALIBRATED',reason='NO_FRESH_IMAGE',calibration_verified=False,units=None),
                        lane_width_m=None,ground_boundaries_base_m={})
        if not fresh and self.pipeline.params.get('lane_reference_enabled',False):report['lane_reference']=empty_reference('NO_FRESH_IMAGE')
        report.update(freshness_status='FRESH' if fresh else ('WAITING' if freshness_reason=='WAITING_FOR_IMAGE' else 'INVALID'),
                      freshness_reason=freshness_reason,processing_ms=self.processing_ms,
                      ingress_source_age_s=self.ingress_source_age,
                      confidence_valid=fresh,fresh=fresh,valid_image_counts=self.valid_count,raw_image_counts=self.raw_count,
                      source_stamp_s=self.source,receive_age_s=receive_age,source_age_s=source_age,
                      source_stamp_ns=getattr(self,'source_ns',None),
                      raw_receive_age_s=None if self.raw_receive is None else time.monotonic()-self.raw_receive)
        self.error_pub.publish(Float32(data=float(report['lane_error_normalized'])))
        self.conf_pub.publish(Float32(data=float(report['confidence'])))
        self.mode_pub.publish(String(data=report['detection_mode']))
        self.geometry_pub.publish(String(data=json.dumps(report,allow_nan=False)))


def main(args=None):
    rclpy.init(args=args)
    node=LaneDetectionNode()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
