"""Opt-in shadow diagnostics; deliberately has no command/path/speed publishers."""
import json
import copy
import math
import time
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, LookupException, ConnectivityException, ExtrapolationException
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import PointCloud2, CompressedImage
from sensor_msgs_py import point_cloud2
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String, Float32
from .pedestrian_logic import clusters, Tracker, SafetyGate
from .lidar_transform import canonical_frame, transform_matrix, validate_cloud, rigid_points


def stamp(msg):
    return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9


class PedestrianNode(Node):
    def __init__(self, node_name='pedestrian_shadow_node', diagnostics_topic='/perception/pedestrian_diagnostics'):
        super().__init__(node_name)
        defaults = dict(lidar_topic='/lidar/points', camera_topic='/camera/image/compressed',
                        odometry_topic='/localization/odometry', path_topic='/planning/local_path',
                        target_speed_topic='/planning/target_speed',
                        diagnostics_topic=diagnostics_topic,
                        camera_model_path='', calibration_verified=False,
                        base_to_optical_json='', intrinsic_json='',
                        lidar_frame_verified=False, lidar_base_frame='base_link',
                        ground_z_m=-1.3, braking_decel_mps2=0.,
                        freshness_sec=.5, sync_tolerance_sec=.1)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.tracker, self.gate = Tracker(), SafetyGate()
        self.inputs, self.received = {}, {}
        self.raw_inputs, self.input_counts = {}, {}
        self.raw_received, self.valid_input_counts = {}, {}
        self.lidar_rejected_count = 0
        self.tf_ingest_counts = dict(accepted=0, rejected=0)
        self.tf_ingest_error = ''
        self.tf_buffer = Buffer()
        self.pending_lidar = None
        self.lidar_processing = dict(status='WAITING_FOR_INPUT')
        self.fusion_status = 'NOT_EVALUATED'
        self.boxes = []
        self.tracks = []
        self.error = 'WAITING_FOR_INPUT'
        self.camera_error = 'CAMERA_MODEL_DISABLED'
        self.model = None
        self.model_error = 'CAMERA_MODEL_DISABLED'
        model_path = self.p('camera_model_path')
        if model_path:
            # Local weights only, with a known class schema. Failure stays diagnostic.
            try:
                from pathlib import Path as FilePath
                if not FilePath(model_path).is_file():
                    raise ValueError('CAMERA_MODEL_FILE_MISSING')
                from ultralytics import YOLO
                model = YOLO(model_path)
                if model.task != 'detect' or str(model.names.get(0, '')).lower() != 'person':
                    raise ValueError('CAMERA_MODEL_PERSON_CLASS_INVALID')
                self.model = model
                self.model_error = ''
            except Exception as exc:
                self.model_error = str(exc)
                self.get_logger().error(self.model_error)
        self.camera_error = self.model_error
        self.pub = self.create_publisher(String, self.p('diagnostics_topic'), 10)
        self.subs = [
            self.create_subscription(PointCloud2, self.p('lidar_topic'), self.lidar, qos_profile_sensor_data),
            self.create_subscription(CompressedImage, self.p('camera_topic'), self.camera, qos_profile_sensor_data),
            self.create_subscription(Odometry, self.p('odometry_topic'), lambda m: self.save('odom', m), qos_profile_sensor_data),
            self.create_subscription(Path, self.p('path_topic'), lambda m: self.save('path', m), 10),
            self.create_subscription(Float32, self.p('target_speed_topic'), lambda m: self.save('speed', m), 10)]
        # Normalize incoming MORAI TF names locally; never republish or change /tf.
        self.subs.extend([
            self.create_subscription(TFMessage, '/tf', lambda m: self.ingest_tf(m, False), qos_profile_sensor_data),
            self.create_subscription(TFMessage, '/tf_static', lambda m: self.ingest_tf(m, True),
                                     QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                                reliability=ReliabilityPolicy.RELIABLE))])
        self.timer = self.create_timer(.1, self.tick)

    def p(self, key):
        return self.get_parameter(key).value

    def observe(self, key, msg):
        self.raw_inputs[key] = msg
        self.raw_received[key] = time.monotonic()
        self.input_counts[key] = self.input_counts.get(key, 0)+1

    def save(self, key, msg, observe=True):
        if observe:
            self.observe(key, msg)
        self.valid_input_counts[key] = self.valid_input_counts.get(key, 0)+1
        self.inputs[key] = msg
        self.received[key] = time.monotonic()

    def camera(self, msg):
        self.observe('camera', msg)
        self.boxes = []
        self.camera_error = self.model_error
        try:
            frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                raise ValueError('CAMERA_DECODE_FAILED')
            if self.model is not None:
                result = self.model.predict(frame, classes=[0], conf=.5, verbose=False)[0]
                self.boxes = result.boxes.xyxy.cpu().numpy().tolist()
                self.camera_error = ''
            self.save('camera', msg, observe=False)
        except Exception as exc:
            self.camera_error = str(exc)
            self.received.pop('camera', None)

    def associate(self, objects, lidar_stamp):
        labels = [False]*len(objects)
        cam = self.inputs.get('camera')
        if cam is None or self.camera_error:
            self.fusion_status = self.camera_error or 'CAMERA_MISSING'
            return labels
        if not self.p('calibration_verified'):
            self.fusion_status = 'CALIBRATION_UNVERIFIED'
            return labels
        if abs(stamp(cam)-lidar_stamp) > self.p('sync_tolerance_sec'):
            self.fusion_status = 'CAMERA_LIDAR_UNSYNCHRONIZED'
            return labels
        self.fusion_status = 'INVALID_CALIBRATION'
        try:
            transform = np.asarray(json.loads(self.p('base_to_optical_json')), dtype=float).reshape(4, 4)
            intrinsic = np.asarray(json.loads(self.p('intrinsic_json')), dtype=float).reshape(3, 3)
            if (not np.isfinite(transform).all() or not np.isfinite(intrinsic).all()
                    or not np.allclose(transform[3], [0, 0, 0, 1])
                    or not np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-4)
                    or not np.isclose(np.linalg.det(transform[:3, :3]), 1.)
                    or intrinsic[0, 0] <= 0 or intrinsic[1, 1] <= 0):
                return labels
            matches = []
            for index, obj in enumerate(objects):
                q = transform @ np.r_[obj['center'], 1.]
                if q[2] <= 0:
                    continue
                uv = intrinsic @ q[:3]
                u, v = uv[:2]/uv[2]
                boxes = [j for j, (x1, y1, x2, y2) in enumerate(self.boxes)
                         if x1 <= u <= x2 and y1 <= v <= y2]
                if len(boxes) == 1:
                    matches.append((index, boxes[0]))
            for index, box in matches:
                if sum(other == box for _, other in matches) == 1:
                    labels[index] = True
            self.fusion_status = ('MATCHED' if any(labels) else
                                  'NO_LIDAR_CLUSTERS' if not objects else
                                  'NO_CAMERA_PERSON' if not self.boxes else 'UNMATCHED_OR_AMBIGUOUS')
        except (ValueError, TypeError, json.JSONDecodeError):
            self.fusion_status = 'INVALID_CALIBRATION'
        return labels

    def ingest_tf(self, msg, static):
        for original in msg.transforms:
            try:
                transform = copy.deepcopy(original)
                transform.header.frame_id = canonical_frame(original.header.frame_id)
                transform.child_frame_id = canonical_frame(original.child_frame_id)
                if transform.header.frame_id == transform.child_frame_id:
                    raise ValueError('TF_SELF_TRANSFORM')
                transform_matrix(transform, transform.header.frame_id, transform.child_frame_id)
                if static:
                    self.tf_buffer.set_transform_static(transform, 'morai_normalized_tf_static')
                else:
                    self.tf_buffer.set_transform(transform, 'morai_normalized_tf')
                self.tf_ingest_counts['accepted'] += 1
            except Exception as exc:
                self.tf_ingest_counts['rejected'] += 1
                self.tf_ingest_error = str(exc)
        # Dynamic MORAI mounting TF can arrive milliseconds after its cloud.
        # Retry as soon as /tf is serviced, instead of dropping it at next cloud.
        if self.pending_lidar is not None:
            self.process_pending_lidar()

    def lidar(self, msg):
        self.observe('lidar', msg)
        if self.pending_lidar is not None:
            self.lidar_rejected_count += 1  # newer cloud replaces an unresolved one
        self.pending_lidar = msg
        self.process_pending_lidar()

    def extract_objects(self, points):
        return clusters(points, ground_z=self.p('ground_z_m'))

    def after_tracking(self, objects, labels, cloud_stamp):
        pass

    def enrich_diagnostics(self, result, odom, path, now, freshness):
        return result

    def process_pending_lidar(self):
        msg = self.pending_lidar
        if msg is None:
            return
        self.fusion_status = 'LIDAR_REJECTED'
        detail = dict(status='REJECTED', raw_frame_id=msg.header.frame_id,
                      stamp_sec=msg.header.stamp.sec, stamp_nanosec=msg.header.stamp.nanosec,
                      width=msg.width, height=msg.height,
                      fields=[dict(name=f.name, datatype=f.datatype, count=f.count, offset=f.offset) for f in msg.fields])
        retry = False
        try:
            source = canonical_frame(msg.header.frame_id)
            target = canonical_frame(self.p('lidar_base_frame'))
            if target != 'base_link':
                raise ValueError('LIDAR_TARGET_MUST_BE_BASE_LINK')
            detail.update(source_frame=source, target_frame=target)
            if stamp(msg) <= 0:
                raise ValueError('INVALID_LIDAR_STAMP')
            age = self.get_clock().now().nanoseconds*1e-9-stamp(msg)
            if not 0 <= age <= self.p('freshness_sec'):
                raise ValueError('LIDAR_STALE_OR_FUTURE_STAMP')
            validate_cloud(msg)
            if source == target:
                matrix = np.eye(4)
                detail.update(tf_status='IDENTITY_FRAME', tf_stamp_s=stamp(msg))
            else:
                # Exact message time, zero wait: callbacks must keep servicing /tf.
                # No Time(0), latest-transform fallback, or configured offset.
                transform = self.tf_buffer.lookup_transform(target, source, Time.from_msg(msg.header.stamp))
                matrix = transform_matrix(transform, target, source)
                detail.update(tf_status='EXACT_STAMP', tf_stamp_s=stamp(transform))
            detail['matrix_base_from_sensor'] = matrix.tolist()
            odom = self.inputs.get('odom')
            if odom is None or abs(stamp(odom)-stamp(msg)) > self.p('sync_tolerance_sec'):
                raise ValueError('ODOMETRY_LIDAR_UNSYNCHRONIZED')
            if not odom.header.frame_id or canonical_frame(odom.child_frame_id) != 'base_link':
                raise ValueError('ODOMETRY_FRAME_INVALID')
            pose = odom.pose.pose
            q = pose.orientation
            norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
            if (not math.isfinite(norm) or abs(norm-1.) > .01
                    or not all(math.isfinite(v) for v in (pose.position.x, pose.position.y, pose.position.z))):
                raise ValueError('INVALID_ODOMETRY_POSE')
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            raw = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=False)
            # Use named fields when Humble returns a structured array.
            if getattr(getattr(raw, 'dtype', None), 'names', None):
                points = np.column_stack([raw[name].reshape(-1) for name in ('x', 'y', 'z')])
            else:
                points = [(float(p[0]), float(p[1]), float(p[2])) for p in raw]
            sensor, base = rigid_points(points, matrix)
            detail.update(finite_points=len(base), sensor_sample_xyz=sensor[:3].tolist(),
                          base_sample_xyz=base[:3].tolist(),
                          base_min_xyz=base.min(axis=0).tolist(), base_max_xyz=base.max(axis=0).tolist())
            objects = self.extract_objects(base)
            labels = self.associate(objects, stamp(msg))
            c, s = math.cos(yaw), math.sin(yaw)
            detections = []
            for obj, label in zip(objects, labels):
                x, y, _ = obj['center']
                detections.append((pose.position.x+c*x-s*y, pose.position.y+s*x+c*y, obj['radius'], label))
            self.tracks = self.tracker.update(detections, stamp(msg))
            self.after_tracking(objects, labels, stamp(msg))
            self.save('lidar', msg, observe=False)
            # Freshness receipt is original arrival, not delayed retry completion.
            self.received['lidar'] = self.raw_received['lidar']
            self.error = ''
            detail.update(status='VALID', cluster_count=len(objects), track_count=len(self.tracks))
        except TransformException as exc:
            category = ('TF_EXTRAPOLATION' if isinstance(exc, ExtrapolationException) else
                        'TF_CONNECTIVITY' if isinstance(exc, ConnectivityException) else
                        'TF_LOOKUP_FAILED' if isinstance(exc, LookupException) else 'TF_ERROR')
            self.error = category
            detail.update(error=category, tf_error=str(exc))
            retry = True
        except Exception as exc:
            self.error = str(exc)
            detail['error'] = self.error
        self.lidar_processing = detail
        if detail['status'] == 'VALID':
            self.pending_lidar = None
        elif not retry:
            self.lidar_rejected_count += 1
            self.pending_lidar = None
        # A failed newest input invalidates freshness even if an older cloud succeeded.

    def tick(self):
        self.process_pending_lidar()
        now = self.get_clock().now().nanoseconds*1e-9
        monotonic = time.monotonic()
        freshness = {}
        for key in ('lidar', 'camera', 'odom', 'path', 'speed'):
            message = self.inputs.get(key)
            age = monotonic-self.received[key] if key in self.received else None
            source_age = now-stamp(message) if message is not None and key != 'speed' else age
            freshness[key] = dict(receive_age_s=age, source_age_s=source_age,
                                  fresh=age is not None and 0 <= age <= self.p('freshness_sec')
                                  and source_age is not None and 0 <= source_age <= self.p('freshness_sec')
                                  and (key != 'lidar' or not self.error),
                                  raw_receive_age_s=monotonic-self.raw_received[key] if key in self.raw_received else None)
        odom, path = self.inputs.get('odom'), self.inputs.get('path')
        geometry_ok = odom is not None and path is not None and bool(path.header.frame_id) and path.header.frame_id == odom.header.frame_id
        points = [(p.pose.position.x, p.pose.position.y) for p in path.poses] if geometry_ok else []
        ego = (odom.pose.pose.position.x, odom.pose.pose.position.y) if odom else (0., 0.)
        speed = abs(odom.twist.twist.linear.x) if odom else 0.
        requested = self.inputs['speed'].data/3.6 if 'speed' in self.inputs else 0.
        result = self.gate.evaluate(self.tracks, points, ego, speed, requested, now,
                                   fresh=all(v['fresh'] for v in freshness.values()) and geometry_ok and not self.error,
                                   braking_decel=self.p('braking_decel_mps2') or None)
        evaluation_valid = all(v['fresh'] for v in freshness.values()) and geometry_ok and not self.error
        result['risk_evaluation_status'] = 'VALID' if evaluation_valid else 'UNKNOWN'
        result['vehicle_stopped'] = result['vehicle_stopped'] if freshness['odom']['fresh'] else None
        # A stale retained hypothesis is not a measured current collision risk.
        result['risk_valid'] = bool(evaluation_valid)
        sync = {}
        for left, right in (('camera', 'lidar'), ('odom', 'lidar')):
            a, b = self.raw_inputs.get(left), self.raw_inputs.get(right)
            delta = stamp(a)-stamp(b) if a is not None and b is not None else None
            sync[left+'_'+right] = dict(latest_stamp_delta_s=delta,
                                       within_tolerance=delta is not None and abs(delta) <= self.p('sync_tolerance_sec'))
        tracks = []
        if odom:
            q = odom.pose.pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            c, s = math.cos(yaw), math.sin(yaw)
            for t in self.tracks:
                dx, dy = t.x-ego[0], t.y-ego[1]
                relative_vx = c*t.vx+s*t.vy-odom.twist.twist.linear.x
                relative_vy = -s*t.vx+c*t.vy-odom.twist.twist.linear.y
                relative_x, relative_y = c*dx+s*dy, -s*dx+c*dy
                distance = math.hypot(dx, dy)
                closing = -(relative_x*relative_vx+relative_y*relative_vy)/distance if distance > 1e-6 else None
                tracks.append(dict(id=t.id, pedestrian=t.pedestrian, distance_m=distance,
                                   observed_map_xy_m=[t.x, t.y],
                                   velocity_valid=bool(t.hits >= 3 and t.uncertainty <= .5 and freshness['odom']['fresh'] and freshness['lidar']['fresh'] and 0 <= now-t.seen <= self.p('freshness_sec')),
                                   relative_velocity_mps=[relative_vx, relative_vy], closing_speed_mps=closing,
                                   measurement_valid=bool(freshness['odom']['fresh'] and freshness['lidar']['fresh'] and 0 <= now-t.seen <= self.p('freshness_sec')),
                                   relative_xy_m=[c*dx+s*dy, -s*dx+c*dy],
                                   map_velocity_mps=[t.vx, t.vy], age_s=max(0., now-t.seen),
                                   uncertainty_m=t.uncertainty))
        result.update(schema=2, mode='SHADOW_ONLY', stamp_s=now,
                      pedestrian_count=sum(t.pedestrian for t in self.tracks), tracks=tracks,
                      freshness=freshness, input_counts=self.input_counts, valid_input_counts=self.valid_input_counts, sync=sync,
                      lidar_rejected_count=self.lidar_rejected_count, lidar_pending=self.pending_lidar is not None,
                      lidar_processing=self.lidar_processing, tf_ingest_counts=self.tf_ingest_counts, tf_ingest_error=self.tf_ingest_error,
                      fusion_status=self.fusion_status, camera_model_connected=self.model is not None, camera_model_error=self.model_error,
                      camera_person_boxes=len(self.boxes),
                      confirmed_fresh_pedestrian_count=sum(t['pedestrian'] and t['measurement_valid'] for t in tracks),
                      perception_error=self.error, camera_error=self.camera_error,
                      avoidance_generated=False, avoidance_reason='DRIVABLE_CORRIDOR_UNVERIFIED',
                      actuation_enabled=False)
        result = self.enrich_diagnostics(result, odom, path, now, freshness)
        # Never emit NaN/Infinity in diagnostic JSON.
        try:
            self.pub.publish(String(data=json.dumps(result, allow_nan=False)))
        except ValueError:
            self.pub.publish(String(data=json.dumps(dict(mode='SHADOW_ONLY', reason='NONFINITE_INPUT', actuation_enabled=False))))


def main(args=None):
    rclpy.init(args=args)
    node = PedestrianNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
