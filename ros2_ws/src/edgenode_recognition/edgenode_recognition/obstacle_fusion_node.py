"""Independent MORAI obstacle observer with annotated camera output."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR
from sensor_msgs.msg import CompressedImage, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String

from .lidar_transform import canonical_frame, validate_cloud
from .obstacle_fusion import associate, clusters, is_ego_hood, project


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class ObstacleFusion(Node):
    def __init__(self):
        super().__init__('obstacle_fusion')
        defaults = {
            'weights': '', 'device': '0', 'camera_topic': '/camera/image/compressed',
            'lidar_topic': '/lidar/points', 'image_size': [640,480],
            'intrinsic': [320.,320.,320.,240.], 'camera_mount_m': [1.85,0.,.98],
            'camera_pitch_down_deg': 8.55, 'lidar_mount_m': [1.19,0.,1.11],
            'inference_hz': 8.,
        }
        for name,value in defaults.items():
            self.declare_parameter(name,value)
        self.cfg = {name:self.get_parameter(name).value for name in defaults}
        from ultralytics import YOLO
        if not Path(self.cfg['weights']).is_file():
            raise ValueError('weights must reference an existing local checkpoint')
        self.model = YOLO(self.cfg['weights'])
        wanted = {'person','car','bus','truck','bicycle','motorcycle'}
        self.classes = [key for key,value in self.model.names.items() if value in wanted]
        if len(self.classes)!=len(wanted):
            raise ValueError('model does not contain all configured classes')
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.future = None
        self.image = None
        self.last_image = 0.
        self.last_scan = 0.
        self.scans = deque(maxlen=8)
        self.status = None
        self.image_count = self.scan_count = self.ignored_lidar_frames = 0
        self.lidar_ms = None
        self.start = time.monotonic()
        self.last_camera_result = self.start
        self.last_heartbeat = self.start
        self.publisher = self.create_publisher(String,'/perception/obstacle_fusion',10)
        self.viewer = self.create_publisher(CompressedImage,'/perception/obstacle_fusion/debug/compressed',SENSOR)
        self.create_subscription(CompressedImage,self.cfg['camera_topic'],lambda msg:setattr(self,'image',msg),SENSOR)
        self.create_subscription(PointCloud2,self.cfg['lidar_topic'],self.scan,SENSOR)
        self.create_timer(1/self.cfg['inference_hz'],self.submit_frame)
        self.create_timer(.01, self.collect_frame)

    def scan(self,msg):
        source = stamp(msg)
        try:
            if canonical_frame(msg.header.frame_id) != 'lidar':
                self.ignored_lidar_frames += 1
                return
        except ValueError:
            self.ignored_lidar_frames += 1
            return
        if source <= self.last_scan or source <= 0:
            return
        self.last_scan = source
        began = time.perf_counter()
        try:
            validate_cloud(msg)
            xyz = point_cloud2.read_points(msg,field_names=('x','y','z'),skip_nans=True)
            points = np.column_stack([xyz[k] for k in ('x','y','z')])
            groups = clusters(points + self.cfg['lidar_mount_m'])
            self.status = 'OK'
        except (TypeError,ValueError,IndexError) as exc:
            groups = []
            self.status = str(exc)
        self.scan_count += 1
        self.lidar_ms = 1000*(time.perf_counter()-began)
        self.scans.append((source,groups,self.status,self.lidar_ms))

    def infer(self,msg):
        began = time.perf_counter()
        image = cv2.imdecode(np.frombuffer(msg.data,dtype=np.uint8),cv2.IMREAD_COLOR)
        if image is None or list(image.shape[:2][::-1])!=self.cfg['image_size'] or msg.header.frame_id!='Camera-1':
            raise ValueError('camera frame or size mismatch')
        result = self.model.predict(image,imgsz=640,classes=self.classes,device=self.cfg['device'],
                                    conf=.30,max_det=24,verbose=False)[0]
        boxes = [dict(label=result.names[int(row[5])],confidence=float(row[4]),box=row[:4].tolist())
                 for row in result.boxes.data.cpu().numpy()]
        boxes = [box for box in boxes if not is_ego_hood(box, self.cfg['image_size'])]
        return msg,image,boxes,1000*(time.perf_counter()-began)

    def submit_frame(self):
        if self.future is not None or self.image is None:
            return
        source = stamp(self.image)
        now = self.get_clock().now().nanoseconds * 1e-9
        if source > self.last_image and 0 <= now - source <= .5:
            self.last_image = source
            self.future = self.pool.submit(self.infer, self.image)

    def collect_frame(self):
        if self.future is not None and self.future.done():
            future, self.future = self.future, None
            try:
                completed = future.result()
            except (ValueError, RuntimeError) as exc:
                self.get_logger().error(str(exc), throttle_duration_sec=2.)
            else:
                now = self.get_clock().now().nanoseconds * 1e-9
                if 0 <= now - stamp(completed[0]) <= .5:
                    self.last_camera_result = time.monotonic()
                    self.image_count += 1
                    self.publish(completed)
                    return
        now = time.monotonic()
        if now - self.last_camera_result > .5 and now - self.last_heartbeat > .5:
            self.last_heartbeat = now
            self.publish(None)

    def publish(self,completed):
        now = self.get_clock().now().nanoseconds*1e-9
        msg,image,detections,latency = completed or (None,None,[],None)
        source = stamp(msg) if msg else None
        fresh_scans = [scan for scan in self.scans if 0 <= now - scan[0] <= .5]
        scan = fresh_scans[-1] if fresh_scans else None
        skew = None
        if source is not None and fresh_scans:
            nearest = min(fresh_scans, key=lambda sample: abs(sample[0] - source))
            scan = nearest if abs(nearest[0] - source) <= .075 else scan
            skew = abs(scan[0] - source)
        paired = skew is not None and skew <= .075 and scan[2] == 'OK'
        projected = []
        groups = scan[1] if scan else []
        if paired:
            projected = [project(g,self.cfg['camera_mount_m'],self.cfg['camera_pitch_down_deg'],
                                 self.cfg['intrinsic']) for g in groups]
        objects = associate(detections,groups,projected)
        elapsed = time.monotonic()-self.start
        packet = dict(stamp_s=now,camera_stamp_s=source,lidar_stamp_s=scan[0] if scan else None,
                      lidar_status=scan[2] if scan else 'NO_FRESH_SCAN',
                      time_delta_ms=1000 * skew if skew is not None else None,
                      sensors_paired=paired,
                      calibration='MORAI_SONATA_PRESET',frame='base_link',
                      camera_to_output_ms=1000 * (now - source) if source is not None else None,
                      yolo_ms=latency,lidar_ms=scan[3] if scan else None,yolo_frames=self.image_count,
                      lidar_frames=self.scan_count,ignored_lidar_frames=self.ignored_lidar_frames,yolo_fps=self.image_count/elapsed,lidar_hz=self.scan_count/elapsed,
                      objects=objects)
        self.publisher.publish(String(data=json.dumps(packet,allow_nan=False)))
        if image is None or not self.viewer.get_subscription_count():
            return
        unmatched = 0
        for row in objects:
            distance = row['range_m']
            if row.get('box') is None:
                unmatched += 1
                cv2.putText(image,f'LiDAR {distance:.1f}m', (8,24+unmatched*19),0,.46,(0,200,255),1)
                continue
            x,y,u,v = np.array(row['box'],dtype=int)
            color = (0,220,0) if distance is not None else (0,180,255)
            cv2.rectangle(image,(x,y),(u,v),color,2)
            distance_label = f'{distance:.1f}m' if distance is not None else 'camera'
            cv2.putText(image,f"{row['label']} {distance_label}",(x,max(12,y-4)),0,.48,color,1)
        ok, encoded = cv2.imencode('.jpg',image)
        if ok:
            self.viewer.publish(CompressedImage(header=msg.header,format='jpeg',data=encoded.tobytes()))


def main():
    rclpy.init()
    node = ObstacleFusion()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pool.shutdown(wait=True,cancel_futures=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
