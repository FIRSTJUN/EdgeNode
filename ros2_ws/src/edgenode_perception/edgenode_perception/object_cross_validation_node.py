"""Read-only camera/occupied-voxel association worker outside Planning."""
from collections import deque
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException

from .lidar_transform import transform_matrix
from .object_cross_validation import associate_voxels, select_source_pair


class ObjectCrossValidation(Node):
    def __init__(self):
        super().__init__('object_cross_validation')
        self.declare_parameter('candidate_calibration_path','')
        self.camera=deque(maxlen=40)
        self.lidar=deque(maxlen=40)
        self.source_counts=dict(camera=0,lidar=0)
        self.last_source_stamps=dict(camera=None,lidar=None)
        self.buffer=Buffer()
        self.listener=TransformListener(self.buffer,self)
        self.pub=self.create_publisher(String,'/perception/object_cross_validation',5)
        self.create_subscription(String,'/perception/object_detections',
                                 lambda msg:self.receive(msg,True),qos_profile_sensor_data)
        self.create_subscription(String,'/perception/lane_occupancy',
                                 lambda msg:self.receive(msg,False),qos_profile_sensor_data)
        self.configuration=None
        self.configuration_error='EXPLICIT_CANDIDATE_CALIBRATION_MISSING'
        path=self.get_parameter('candidate_calibration_path').value
        try:
            self.configuration=json.loads(Path(path).read_text())
            self.configuration_error=''
        except (OSError,ValueError):
            pass
        self.create_timer(.1,self.tick)

    def receive(self,msg,camera):
        try:
            value=json.loads(msg.data)
            item=(value,time.monotonic())
            source=value.get('source_stamp_ns') if camera else value.get('spatial_occupancy',{}).get('stamp_s')
            key='camera' if camera else 'lidar'
            if source and source != self.last_source_stamps[key]:
                self.source_counts[key]+=1
                self.last_source_stamps[key]=source
            if camera:self.camera.append(item)
            else:self.lidar.append(item)
        except ValueError:
            if camera:self.camera.clear()
            else:self.lidar.clear()

    def tick(self):
        now=self.get_clock().now().nanoseconds*1e-9
        result=dict(status='UNOBSERVED',reason=self.configuration_error or 'INPUT_MISSING',
                    execution_status='EXECUTION_NOT_AUTHORIZED',calibration_verified=False)
        started=time.perf_counter()
        try:
            if self.configuration is None or not self.lidar or not self.camera:
                raise ValueError(result['reason'])
            lidar_pair,camera_pair=select_source_pair(self.lidar,self.camera,
                now_s=now,receipt_now=time.monotonic())
            packet,receipt=lidar_pair
            camera,received=camera_pair
            spatial=packet.get('spatial_occupancy',{})
            stamp=spatial.get('stamp_s',0.)
            if not stamp:
                raise ValueError('LIDAR_SPATIAL_PACKET_MISSING')
            if time.monotonic()-min(receipt,received)>.5:
                raise ValueError('INPUT_RECEIPT_STALE')
            cfg=self.configuration
            if camera.get('status') not in ('OK','NO_DETECTIONS'):
                raise ValueError('CAMERA_DETECTOR_NOT_READY')
            if camera['frame_id']!=cfg['camera_frame'] or camera['image_size']!=[cfg['image_width'],cfg['image_height']]:
                raise ValueError('CAMERA_FRAME_OR_RESOLUTION_MISMATCH')
            image_stamp=camera['source_stamp_ns']
            # Full transform compensates measured ego motion across the two
            # source times. It cannot compensate unknown obstacle motion.
            tf=self.buffer.lookup_transform_full(camera['frame_id'],Time(nanoseconds=image_stamp),
                'base_link',Time(nanoseconds=round(stamp*1e9)),'map')
            camera_from_base=transform_matrix(tf,camera['frame_id'],'base_link')
            optical=np.eye(4)
            optical[:3,:3]=np.asarray(cfg['optical_from_camera'])
            if any(abs(v)>0 for v in cfg.get('distortion',[])):
                raise ValueError('DISTORTED_CANDIDATE_NOT_SUPPORTED')
            result=associate_voxels(spatial,camera,optical@camera_from_base,cfg['intrinsic'],now_s=now)
            result.update(source_raw_sha256=spatial.get('raw_payload_sha256'),map_hash=spatial.get('map_hash'),
                          tf_status='EXACT_REQUESTED_SOURCE_TIMES',
                          dynamic_correspondence='UNKNOWN',camera_model_sha256=camera.get('model_sha256'),
                          candidate_calibration_scope='UNVERIFIED_SAVED_PARAMETERS',
                          newest_received_lidar_stamp_s=self.lidar[-1][0].get('spatial_occupancy',{}).get('stamp_s'),
                          selected_pair_scope='NEWEST_ELIGIBLE_SOURCE_PAIR_NOT_LATEST_SCAN_APPROVAL',
                          camera_source_age_s=now-image_stamp*1e-9)
        except (ValueError,KeyError,TypeError,TransformException) as exc:
            result.update(status='UNOBSERVED',reason=str(exc))
        finish=self.get_clock().now().nanoseconds*1e-9
        if result.get('valid_until_s') is not None and finish > result['valid_until_s']:
            result.update(status='UNOBSERVED',reason='RESULT_EXPIRED_BEFORE_PUBLISH')
        result.update(received_source_counts=dict(self.source_counts),stamp_s=finish,processing_ms=(time.perf_counter()-started)*1000)
        self.pub.publish(String(data=json.dumps(result,allow_nan=False)))


def main():
    rclpy.init()
    node=ObjectCrossValidation()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
