"""COCO detector with a person-only default and optional diagnostic classes. One worker."""
from collections import deque
import concurrent.futures
import hashlib
import json
from pathlib import Path
import time
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from .person_postprocess import suppress_duplicates


class PersonDetectorNode(Node):
    def __init__(self):
        super().__init__('person_detector_node')
        for key, value in dict(model_path='', camera_topic='/camera/image/compressed',
                               detections_topic='/perception/person_detections',
                               debug_topic='/perception/person/debug/compressed',
                               confidence=.35, post_nms_iou=.5, class_ids=[0], comparison_roi_xyxy=[0,0,0,0], full_frame_interval_s=0., comparison_roi_image_size=0, inference_hz=8., image_size=640,
                               device='cpu', max_age_sec=.5, publish_debug=True).items():
            self.declare_parameter(key, value)
        self.pub = self.create_publisher(String, self.p('detections_topic'), 10)
        self.debug = self.create_publisher(CompressedImage, self.p('debug_topic'), 10)
        self.model = None
        self.model_error = ''
        self.model_sha256 = ''
        try:
            path = Path(self.p('model_path'))
            if not self.p('model_path') or not path.is_file():
                raise ValueError('PERSON_MODEL_FILE_MISSING')
            self.model_sha256 = hashlib.sha256(path.read_bytes()).hexdigest()
            import torch
            torch.set_num_threads(1)
            from ultralytics import YOLO
            model = YOLO(str(path))
            if model.task != 'detect' or model.names.get(0) != 'person':
                raise ValueError('PERSON_MODEL_CLASS_SCHEMA_INVALID')
            self.model = model
        except Exception as exc:
            self.model_error = type(exc).__name__+': '+str(exc)
            self.get_logger().error(self.model_error)
        self.last_full_frame_stamp_ns = None
        self.image_receipts = deque(maxlen=120)
        self.pending = None
        self.future = None
        self.latest = None
        self.received = 0
        self.dropped = 0
        self.completed = 0
        self.last_stamp_ns = 0
        self.last_submit = 0.
        self.pool = concurrent.futures.ThreadPoolExecutor(max_workers=1)
        self.sub = self.create_subscription(CompressedImage, self.p('camera_topic'), self.camera, qos_profile_sensor_data)
        self.timer = self.create_timer(.05, self.tick)

    def p(self, key):
        return self.get_parameter(key).value

    def camera(self, msg):
        self.received += 1
        if self.pending is not None:
            self.dropped += 1
        self.pending = (msg, time.monotonic())
        self.last_image_receipt_ros_s = self.get_clock().now().nanoseconds*1e-9
        self.image_receipts.append((msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                                    self.last_image_receipt_ros_s))

    def infer(self, msg, receive_time):
        start = time.monotonic()
        frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise ValueError('PERSON_IMAGE_DECODE_FAILED')
        h, w = frame.shape[:2]
        def predict(view, offset, source):
            result = self.model.predict(view,
                classes=None if self.p('class_ids') == [-1] else self.p('class_ids'),
                conf=self.p('confidence'), imgsz=(self.p('comparison_roi_image_size') or self.p('image_size'))
                    if source == 'COMPARISON_ROI' else self.p('image_size'),
                device=self.p('device'), verbose=False, save=False)[0]
            detections = []
            for rectangle, confidence, class_id in zip(result.boxes.xyxy.cpu().tolist(),
                    result.boxes.conf.cpu().tolist(), result.boxes.cls.cpu().tolist()):
                x1, y1, x2, y2 = rectangle
                rectangle = [max(0., min(w, x1+offset[0])), max(0., min(h, y1+offset[1])),
                             max(0., min(w, x2+offset[0])), max(0., min(h, y2+offset[1]))]
                if rectangle[2] > rectangle[0] and rectangle[3] > rectangle[1]:
                    detections.append(dict(class_id=int(class_id),
                        class_name=self.model.names[int(class_id)], box_xyxy=rectangle,
                        confidence=float(confidence), detector_view=source))
            return detections

        source_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        roi = list(self.p('comparison_roi_xyxy'))
        interval=float(self.p('full_frame_interval_s'))
        if not np.isfinite(interval) or interval < 0:
            raise ValueError('INVALID_FULL_FRAME_INTERVAL')
        full_due=(not any(roi) or interval == 0 or self.last_full_frame_stamp_ns is None
                  or source_ns < self.last_full_frame_stamp_ns
                  or (source_ns-self.last_full_frame_stamp_ns)*1e-9 >= interval)
        full = predict(frame, (0,0), 'FULL_FRAME') if full_due else []
        if full_due:
            self.last_full_frame_stamp_ns=source_ns
        roi_boxes = []
        if any(roi):
            if len(roi) != 4 or not (0 <= roi[0] < roi[2] <= w and 0 <= roi[1] < roi[3] <= h):
                raise ValueError('INVALID_COMPARISON_ROI')
            roi_boxes = predict(frame[roi[1]:roi[3],roi[0]:roi[2]], roi[:2], 'COMPARISON_ROI')
        boxes = full + roi_boxes
        raw_boxes = boxes
        boxes, suppressed = suppress_duplicates(raw_boxes, self.p('post_nms_iou'))
        source_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        receipt_ros=next((received for stamp,received in reversed(tuple(self.image_receipts))
                          if stamp==source_ns),None)
        data = dict(source_image_receipt_ros_s=receipt_ros,
                    source_to_receipt_ms=(receipt_ros-source_ns*1e-9)*1000 if receipt_ros is not None else None,
                    full_frame_input_size=self.p('image_size'),
                    comparison_roi_input_size=self.p('comparison_roi_image_size') or self.p('image_size'),
                    full_frame_status='EVALUATED' if full_due else 'NOT_RUN_THIS_FRAME',
                    evaluated_regions_px=[[0,0,w,h]] if full_due else [roi],
                    full_frame_interval_s=interval,
                    full_frame_raw_detections=full, comparison_roi_raw_detections=roi_boxes,
                    comparison_roi_xyxy=roi,
                    raw_detections=raw_boxes, suppressed_duplicates=suppressed,
                    post_nms_iou=self.p('post_nms_iou'), confidence_threshold=self.p('confidence'),
                    requested_class_ids=list(self.p('class_ids')),
                    model_end2end=bool(getattr(self.model.model, 'end2end', False)),
                    source_stamp_ns=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec,
                    frame_id=msg.header.frame_id, image_size=[w, h], detections=boxes,
                    receive_monotonic=receive_time,
                    image_receipt_to_worker_ms=(start-receive_time)*1000,
                    worker_start_monotonic_s=start, worker_done_monotonic_s=time.monotonic(),
                    inference_ms=(time.monotonic()-start)*1000,
                    status='OK' if boxes else 'NO_DETECTIONS')
        debug = None
        if self.p('publish_debug'):
            for box in boxes:
                a, b, c, d = map(int, box['box_xyxy'])
                cv2.rectangle(frame, (a, b), (c, d), (0, 255, 255), 1)
                cv2.putText(frame, f"{box['class_name']} {box['confidence']:.2f}", (a, max(12, b-3)), cv2.FONT_HERSHEY_SIMPLEX, .4, (0, 255, 255), 1)
            ok, raw = cv2.imencode('.jpg', frame)
            if ok:
                debug = CompressedImage(header=msg.header, format='jpeg', data=raw.tobytes())
        return data, debug

    def tick(self):
        now_ns = self.get_clock().now().nanoseconds
        clock = time.monotonic()
        debug = None
        if self.future is not None and self.future.done():
            try:
                self.latest, debug = self.future.result()
                self.completed += 1
            except Exception as exc:
                self.latest = dict(status='INFERENCE_ERROR', error=type(exc).__name__+': '+str(exc),
                                   source_stamp_ns=0, receive_monotonic=clock, detections=[])
                self.get_logger().error(self.latest['error'])
            self.future = None
        payload = dict(self.latest or dict(status='WAITING_FOR_IMAGE', source_stamp_ns=0, detections=[]))
        age = (now_ns-payload['source_stamp_ns'])*1e-9
        receive_age = clock-payload.get('receive_monotonic', clock)
        fresh = payload['source_stamp_ns'] > 0 and 0 <= age <= self.p('max_age_sec') and 0 <= receive_age <= self.p('max_age_sec')
        if self.model is None:
            payload.update(status='MODEL_UNAVAILABLE', error=self.model_error, detections=[])
        elif not fresh:
            if payload['status'] != 'INFERENCE_ERROR':
                payload['status'] = 'STALE_OR_MISSING_IMAGE'
            payload['detections'] = []
        payload.pop('receive_monotonic', None)
        payload.update(schema=1, publish_stamp_ns=now_ns, stamp_s=now_ns*1e-9,
                       model_connected=self.model is not None, model_path=self.p('model_path'),
                       model_sha256=self.model_sha256, device=self.p('device'),
                       latest_image_receipt_ros_s=getattr(self,'last_image_receipt_ros_s',None),
                       worker_done_to_publish_ms=(time.monotonic()-payload['worker_done_monotonic_s'])*1000
                           if 'worker_done_monotonic_s' in payload else None,
                       source_age_s=age if payload['source_stamp_ns'] else None,
                       received_frames=self.received, completed_inferences=self.completed,
                       dropped_pending_frames=self.dropped, inference_pending=self.future is not None,
                       mode='SHADOW_ONLY', actuation_enabled=False)
        self.pub.publish(String(data=json.dumps(payload, allow_nan=False)))
        if debug is not None and fresh:
            self.debug.publish(debug)
        hz = self.p('inference_hz')
        if self.model is not None and self.future is None and self.pending is not None and hz > 0 and clock-self.last_submit >= 1/hz:
            msg, receipt = self.pending
            self.pending = None
            stamp_ns = msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
            if 0 <= (now_ns-stamp_ns)*1e-9 <= self.p('max_age_sec') and stamp_ns > self.last_stamp_ns:
                self.last_stamp_ns = stamp_ns
                self.last_submit = clock
                self.future = self.pool.submit(self.infer, msg, receipt)

    def destroy_node(self):
        self.pool.shutdown(wait=False, cancel_futures=True)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PersonDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as exc:
        # Humble may race message conversion against SIGINT context shutdown.
        # Never hide executor errors while the ROS context is still active.
        if rclpy.ok():
            node.get_logger().error('ROS_EXECUTOR_FAILED: '+str(exc))
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
