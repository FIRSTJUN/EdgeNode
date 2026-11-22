"""Opt-in person fusion; inherits exact-stamp LiDAR TF and shadow diagnostics."""
from collections import deque
import json
import math
from pathlib import Path
import time
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from .pedestrian_node import PedestrianNode
from .validation_evidence import load_evidence
from .lidar_transform import canonical_frame, transform_matrix
from .person_fusion import (validate_detections, validate_calibration, ground_clusters,
                            associate_clusters, pedestrian_risk, fit_velocity)


class PedestrianFusionNode(PedestrianNode):
    def __init__(self):
        super().__init__('pedestrian_fusion_shadow_node', '/perception/pedestrian_fusion_diagnostics')
        for key, value in dict(person_detections_topic='/perception/person_detections',
                               camera_info_topic='/camera/image/compressed/info',
                               camera_calibration_path='', validation_evidence_path='').items():
            self.declare_parameter(key, value)
        self.person_frames = deque(maxlen=40)
        self.cloud_frames = deque(maxlen=30)
        self.odom_frames = deque(maxlen=150)
        self.last_paired_camera_ns = 0
        self.selected_person_frame = None
        self.unpaired_clouds = 0
        self.paired_clouds = 0
        self.pairing_status = 'WAITING_FOR_INPUTS'
        self.pairing_delta_s = None
        self.person_latest = None
        self.person_error = 'WAITING_FOR_PERSON_DETECTOR'
        self.calibration = None
        self.calibration_error = 'CALIBRATION_MISSING'
        self.ground_detail = dict(status='GROUND_UNKNOWN')
        self.matches = []
        self.fusion_candidates = []
        self.fusion_detail = {}
        self.track_metadata = {}
        self.velocity_history = {}
        self.camera_info_status = 'MISSING'
        path = self.p('camera_calibration_path')
        if path:
            try:
                self.calibration = json.loads(Path(path).read_text())
                validate_calibration(self.calibration)
                self.calibration_error = ''
            except Exception as exc:
                self.calibration = None
                self.calibration_error = str(exc)
                self.get_logger().error('PERSON_CALIBRATION_UNAVAILABLE: '+str(exc))
        self.validation = load_evidence(self.p('validation_evidence_path'), path)
        self.subs.extend([
            self.create_subscription(String, self.p('person_detections_topic'), self.person_callback, 10),
            self.create_subscription(CameraInfo, self.p('camera_info_topic'), self.camera_info, qos_profile_sensor_data)])

    def camera(self, msg):
        # Images belong to the independent detector. Never run another model here.
        self.observe('camera', msg)
        self.save('camera', msg, observe=False)

    def camera_info(self, msg):
        self.observe('camera_info', msg)
        self.camera_info_status = ('VALID_NUMERIC_INTRINSICS' if msg.width > 0 and msg.height > 0
                                   and msg.k[0] > 0 and msg.k[4] > 0 else 'INVALID_ZERO_INTRINSICS')
        # Never silently substitute invalid CameraInfo or assume a camera convention.

    def person_callback(self, msg):
        self.observe('person_detections', msg)
        try:
            data = json.loads(msg.data)
            self.person_latest = data
            validate_detections(data)
            now = self.get_clock().now().nanoseconds
            if not 0 <= (now-data['source_stamp_ns'])*1e-9 <= self.p('freshness_sec'):
                raise ValueError('PERSON_DETECTIONS_STALE')
            canonical_frame(data['frame_id'])
            if not self.person_frames or self.person_frames[-1]['source_stamp_ns'] != data['source_stamp_ns']:
                self.person_frames.append(dict(data, receive_monotonic=time.monotonic()))
            self.person_error = ''
            self.try_pair()
        except Exception as exc:
            self.person_error = str(exc)

    def save(self, key, msg, observe=True):
        super().save(key, msg, observe)
        if key == 'odom' and hasattr(self, 'odom_frames'):
            self.odom_frames.append(msg)

    def lidar(self, msg):
        self.observe('lidar', msg)
        if len(self.cloud_frames) == self.cloud_frames.maxlen:
            self.unpaired_clouds += 1
        self.cloud_frames.append((msg, time.monotonic()))
        self.try_pair()

    def try_pair(self):
        if self.pending_lidar is not None:
            self.pairing_status = 'WAITING_FOR_TF'
            return
        if self.person_error or not self.cloud_frames:
            self.pairing_status = 'PERSON_DETECTOR_UNAVAILABLE' if self.person_error else 'WAITING_FOR_LIDAR'
            return
        now = self.get_clock().now().nanoseconds*1e-9
        frames = [d for d in self.person_frames if d['source_stamp_ns'] > self.last_paired_camera_ns
                  and 0 <= now-d['source_stamp_ns']*1e-9 <= self.p('freshness_sec')]
        last = self.tracker.last_stamp
        clouds = [(m, receipt) for m, receipt in self.cloud_frames
                  if 0 <= now-(m.header.stamp.sec+m.header.stamp.nanosec*1e-9) <= self.p('freshness_sec')
                  and (last is None or m.header.stamp.sec+m.header.stamp.nanosec*1e-9 > last)]
        choices = [(abs(d['source_stamp_ns']*1e-9-m.header.stamp.sec-m.header.stamp.nanosec*1e-9), d, m)
                   for d in frames for m, _ in clouds]
        if not choices:
            self.pairing_status = 'WAITING_FOR_FRESH_TIME_PAIR'
            return
        delta, frame, cloud = min(choices, key=lambda value: value[0])
        self.pairing_delta_s = delta
        if delta > self.p('sync_tolerance_sec'):
            self.pairing_status = 'CAMERA_LIDAR_UNSYNCHRONIZED'
            return
        self.pairing_status = 'PAIR_SELECTED'
        self.selected_person_frame = frame
        self.pending_lidar = cloud
        self.process_pending_lidar()

    def process_pending_lidar(self):
        cloud = self.pending_lidar
        if cloud is None:
            return
        stamp = cloud.header.stamp.sec+cloud.header.stamp.nanosec*1e-9
        latest_odom = self.inputs.get('odom')
        receipt = next((r for m, r in self.cloud_frames if m is cloud), self.raw_received.get('lidar'))
        if self.odom_frames:
            self.inputs['odom'] = min(self.odom_frames, key=lambda m: abs(m.header.stamp.sec+m.header.stamp.nanosec*1e-9-stamp))
        try:
            super().process_pending_lidar()
            if self.pending_lidar is None:
                if not self.error:
                    self.received['lidar'] = receipt
                    self.last_paired_camera_ns = self.selected_person_frame['source_stamp_ns']
                    self.paired_clouds += 1
                    self.pairing_status = 'PAIRED'
                else:
                    self.pairing_status = 'PAIR_REJECTED'
                removed = {id(m) for m, _ in self.cloud_frames if m.header.stamp.sec+m.header.stamp.nanosec*1e-9 <= stamp}
                self.unpaired_clouds += max(0, len(removed)-1)
                self.cloud_frames = deque(((m, r) for m, r in self.cloud_frames if id(m) not in removed), maxlen=30)
        finally:
            if latest_odom is not None:
                self.inputs['odom'] = latest_odom
            else:
                self.inputs.pop('odom', None)

    def tick(self):
        self.try_pair()
        super().tick()

    def extract_objects(self, points):
        objects, self.ground_detail = ground_clusters(points)
        return objects

    def associate(self, objects, lidar_stamp):
        self.matches, self.fusion_candidates, self.fusion_detail = [], [], {}
        labels = [False]*len(objects)
        try:
            if self.person_error:
                raise ValueError(self.person_error)
            now = self.get_clock().now().nanoseconds*1e-9
            candidates = [d for d in self.person_frames
                          if 0 <= now-d['source_stamp_ns']*1e-9 <= self.p('freshness_sec')
                          and time.monotonic()-d['receive_monotonic'] <= self.p('freshness_sec')]
            if not candidates:
                raise ValueError('PERSON_DETECTIONS_STALE_OR_MISSING')
            frame = (self.selected_person_frame if self.pending_lidar is not None and self.selected_person_frame is not None
                     else min(candidates, key=lambda d: abs(d['source_stamp_ns']*1e-9-lidar_stamp)))
            delta = frame['source_stamp_ns']*1e-9-lidar_stamp
            self.fusion_detail.update(camera_stamp_ns=frame['source_stamp_ns'], lidar_stamp_s=lidar_stamp,
                                      matched_stamp_delta_s=delta)
            if abs(delta) > self.p('sync_tolerance_sec'):
                raise ValueError('CAMERA_LIDAR_UNSYNCHRONIZED')
            if self.calibration is None:
                raise ValueError(self.calibration_error)
            calibration = self.calibration
            intrinsic, optical = validate_calibration(calibration)
            if (frame['image_size'] != [calibration['image_width'], calibration['image_height']]
                    or canonical_frame(frame['frame_id']) != canonical_frame(calibration['camera_frame'])):
                raise ValueError('CALIBRATION_IMAGE_OR_FRAME_MISMATCH')
            camera_time = Time(nanoseconds=frame['source_stamp_ns'])
            cloud_time = (Time.from_msg(self.pending_lidar.header.stamp) if self.pending_lidar is not None
                          else Time(nanoseconds=round(lidar_stamp*1e9)))
            camera_frame = canonical_frame(calibration['camera_frame'])
            # Account for ego motion between LiDAR and exposure, using exact TF times.
            transform = self.tf_buffer.lookup_transform_full(camera_frame, camera_time,
                                                              'base_link', cloud_time, 'map')
            matrix = transform_matrix(transform, camera_frame, 'base_link')
            optical_from_base = np.eye(4)
            optical_from_base[:3] = optical @ matrix[:3]
            self.fusion_detail.update(camera_from_base=matrix.tolist(),
                                      optical_from_base=optical_from_base.tolist(), calibration_evidence=calibration['evidence'])
            self.matches, projected = associate_clusters(objects, frame['detections'], optical_from_base, intrinsic)
            verified = bool(self.p('calibration_verified') and calibration.get('verified') is True
                            and self.validation['checks']['calibration']['status'] == 'VERIFIED'
                            and self.ground_detail['status'] == 'PLANE_ESTIMATED')
            for match in self.matches:
                i = match['cluster_index']
                p = objects[i]['center']
                self.fusion_candidates.append(dict(match, relative_xyz_m=p, distance_m=math.hypot(*p[:2]),
                                                   camera_box=frame['detections'][match['box_index']],
                                                   confirmed=verified))
                labels[i] = verified
            self.fusion_detail.update(projected_cluster_boxes=projected, matched_candidates=len(self.matches))
            if not verified:
                raise ValueError('CALIBRATION_UNVERIFIED')
            self.fusion_status = ('MATCHED' if any(labels) else 'GROUND_UNKNOWN' if self.ground_detail['status'] != 'PLANE_ESTIMATED'
                                  else 'NO_LIDAR_PERSON_CLUSTERS' if not objects else
                                  'NO_CAMERA_PERSON' if not frame['detections'] else 'UNMATCHED_OR_AMBIGUOUS')
        except Exception as exc:
            self.fusion_status = str(exc) if isinstance(exc, ValueError) else 'CAMERA_TF_UNAVAILABLE'
            self.fusion_detail['error'] = str(exc)
        return labels

    def after_tracking(self, objects, labels, cloud_stamp):
        # Tracker emits updated detections first, then retained hypotheses.
        for i, track in enumerate(self.tracks[:len(objects)]):
            match = next((m for m in self.matches if m['cluster_index'] == i), None)
            history = self.velocity_history.setdefault(track.id, deque(maxlen=8))
            history.append((cloud_stamp, track.x, track.y))
            velocity = fit_velocity(history)
            if velocity['valid']:
                track.vx, track.vy = velocity['map_velocity_mps']
            else:
                track.uncertainty = max(.6, track.uncertainty)
            self.track_metadata[track.id] = dict(association=match, confirmed=labels[i], stamp_s=cloud_stamp, velocity_filter=velocity)
        ids = {t.id for t in self.tracks}
        self.track_metadata = {key: value for key, value in self.track_metadata.items() if key in ids}
        self.velocity_history = {key: value for key, value in self.velocity_history.items() if key in ids}

    def enrich_diagnostics(self, result, odom, path, now, freshness):
        # This method also runs only after subclass construction, during ROS spin.
        person_age = None if self.person_latest is None else now-self.person_latest.get('source_stamp_ns', 0)*1e-9
        person_ready = (not self.person_error and person_age is not None and 0 <= person_age <= self.p('freshness_sec'))
        kinematics_ready = self.validation['kinematics_ready']
        evidence_ready = self.validation['risk_ready']
        overall_valid = (person_ready and self.fusion_status in ('MATCHED', 'NO_LIDAR_PERSON_CLUSTERS', 'NO_CAMERA_PERSON', 'UNMATCHED_OR_AMBIGUOUS')
                         and result['risk_valid'] and self.p('calibration_verified')
                         and self.validation['checks']['calibration']['status']=='VERIFIED' and self.calibration is not None and self.calibration.get('verified') is True)
        result.update(schema=3, validation=self.validation,
                      validation_blockers=[k.upper()+'_UNVERIFIED' for k,v in self.validation['checks'].items() if v['status']!='VERIFIED'], camera_model_connected=bool(self.person_latest and self.person_latest.get('model_connected')),
                      camera_error=self.person_error, camera_model_error=self.person_latest.get('error', '') if self.person_latest else 'WAITING_FOR_PERSON_DETECTOR',
                      camera_person_boxes=len(self.person_latest.get('detections', [])) if self.person_latest else 0,
                      person_detector_status=self.person_latest.get('status') if self.person_latest else 'MISSING',
                      person_source_age_s=person_age, calibration_verified=bool(self.p('calibration_verified') and self.calibration and self.calibration.get('verified') is True
                      and self.validation['checks']['calibration']['status']=='VERIFIED'),
                      camera_info_status=self.camera_info_status,
                      camera_info_received_count=self.input_counts.get('camera_info', 0),
                      camera_info_numeric_valid=self.camera_info_status == 'VALID_NUMERIC_INTRINSICS', pairing=dict(status=self.pairing_status,
                      last_best_stamp_delta_s=self.pairing_delta_s, paired_clouds=self.paired_clouds,
                      unpaired_clouds=self.unpaired_clouds, buffered_clouds=len(self.cloud_frames)), fusion_detail=self.fusion_detail,
                      fusion_candidates=self.fusion_candidates, ground_plane=self.ground_detail)
        info = self.raw_inputs.get('camera_info')
        result['calibration_sources'] = dict(
            camera_info=dict(received=info is not None,received_count=self.input_counts.get('camera_info',0),
                             status=self.camera_info_status,frame_id=info.header.frame_id if info else None,
                             stamp_ns=info.header.stamp.sec*1000000000+info.header.stamp.nanosec if info else None,
                             width=info.width if info else None,height=info.height if info else None,
                             K=list(info.k) if info else None,D=list(info.d) if info else None,
                             R=list(info.r) if info else None,P=list(info.p) if info else None),
            projection_configuration=dict(source='FILE_ARTIFACT' if self.calibration else 'MISSING',
                path=self.p('camera_calibration_path'),image_size=[self.calibration['image_width'],self.calibration['image_height']] if self.calibration else None,
                intrinsic=self.calibration.get('intrinsic') if self.calibration else None,
                distortion=self.calibration.get('distortion') if self.calibration else None,
                optical_from_camera=self.calibration.get('optical_from_camera') if self.calibration else None,
                declared_verified=bool(self.calibration and self.calibration.get('verified') is True),
                requested_verification_flag=bool(self.p('calibration_verified')),
                usage='VERIFIED_REGISTRATION' if result['calibration_verified'] else 'CANDIDATE_PROJECTION',evidence_status=self.validation['checks']['calibration']['status']))
        by_id = {t.id: t for t in self.tracks}
        assessments = []
        for item in result['tracks']:
            track = by_id[item['id']]
            item['fusion'] = self.track_metadata.get(track.id)
            item['distance_accuracy_validated'] = self.validation['checks']['distance']['status']=='VERIFIED'
            item['velocity_accuracy_validated'] = self.validation['checks']['velocity']['status']=='VERIFIED'
            if odom:
                q = odom.pose.pose.orientation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                risk = pedestrian_risk(track, (odom.pose.pose.position.x, odom.pose.pose.position.y), yaw,
                                       (odom.twist.twist.linear.x, odom.twist.twist.linear.y), odom.twist.twist.angular.z,
                                       [(p.pose.position.x, p.pose.position.y) for p in path.poses] if path else [], now,
                                       bool(overall_valid and kinematics_ready and item['measurement_valid']))
            else:
                risk = dict(status='UNKNOWN', ttc_s=None, motion='UNKNOWN', path_conflict=None)
            if not evidence_ready:
                risk = dict(status='UNKNOWN',ttc_s=None,motion=risk.get('motion','UNKNOWN'),
                            path_conflict=risk.get('path_conflict'),ttc_candidate_s=risk.get('ttc_s'),
                            reason='REFERENCE_ACCURACY_UNVERIFIED')
            item['pedestrian_risk'] = risk
            assessments.append(risk)
        result['pedestrian_risk_evaluation_status'] = ('UNKNOWN' if not overall_valid or not evidence_ready or any(a['status'] == 'UNKNOWN' for a in assessments)
                                                      else 'VALID')
        result['legacy_obstacle_assessment'] = dict(risk=result.get('risk'), hazards=result.get('hazards', []))
        result['ttc_method'] = 'RELATIVE_TRANSLATION_EXPANDED_FOOTPRINT'
        result['hazards'] = [dict(id=item['id'], **item['pedestrian_risk']) for item in result['tracks']
                             if item['pedestrian_risk']['status'] == 'COLLISION_RISK']
        result['risk'] = (None if result['pedestrian_risk_evaluation_status'] == 'UNKNOWN' else bool(result['hazards']))
        if result['pedestrian_risk_evaluation_status'] == 'UNKNOWN':
            result['risk_evaluation_status'] = 'UNKNOWN'
            result['risk_valid'] = False
        return result


def main(args=None):
    rclpy.init(args=args)
    node = PedestrianFusionNode()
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
