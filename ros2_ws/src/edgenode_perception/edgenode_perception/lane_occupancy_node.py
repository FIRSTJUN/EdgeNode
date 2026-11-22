"""Operational LiDAR occupancy input for existing APF; never publishes controls.

Fresh measurements are reported even while calibration/coverage qualification is
missing. UNKNOWN never becomes CLEAR from an empty detections array.
"""
import copy
import hashlib
import json
import math
from pathlib import Path
import resource
import time
import yaml
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException
from .lidar_transform import canonical_frame, transform_matrix, validate_cloud, rigid_points
from .lane_maneuver_context import LaneMapContext, fresh
from .lane_occupancy import OccupancyMeasurements, lane_states
from .apf_simple_evidence import load_simple_evidence,evidence_identity,runtime_evidence_errors
from .occupancy_tracking import aligned_pose


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def xyz_points(msg):
    values = point_cloud2.read_points(msg, field_names=('x','y','z'), skip_nans=False)
    if isinstance(values, np.ndarray) and values.dtype.names:
        return np.column_stack([values[name].reshape(-1) for name in ('x','y','z')]).astype(float)
    return np.asarray(list(values), dtype=float).reshape(-1, 3)


class LaneOccupancyNode(Node):
    def __init__(self):
        super().__init__('lane_occupancy_node')
        for key, value in dict(map_dir='', lidar_topic='/lidar/points',
                odometry_topic='/localization/odometry',
                fusion_topic='/perception/pedestrian_fusion_diagnostics',
                output_topic='/perception/lane_occupancy', simple_evidence_path='', budget_capture_file='',
                morai_function_test_mode=False,simulation_self_filter_config='').items():
            self.declare_parameter(key, value, ParameterDescriptor(read_only=True))
        self.buffer = Buffer(cache_time=Duration(seconds=3.))
        self.odom = deque(maxlen=150)
        self.scan_stamps=deque(maxlen=30)
        self.latest = None
        self.cloud_received = None
        self.fusion = None
        self.fusion_received = None
        self.result = None
        self.processed = None
        self.captured_budget = False
        self.spatial_packet = None
        self.budget_rejected_scan = None
        self.last_ros_now = None
        self.error = 'WAITING_FOR_LIDAR'
        self.map_error = ''
        self.core = OccupancyMeasurements()
        self.simple_evidence,self.simple_evidence_errors=load_simple_evidence(self.p('simple_evidence_path'))
        self.evidence_identity=evidence_identity(self.p('simple_evidence_path'))
        self.core=OccupancyMeasurements(self.simple_evidence)
        self.function_filter_config=None
        if self.p('morai_function_test_mode'):
            self.function_filter_config=yaml.safe_load(Path(self.p('simulation_self_filter_config')).read_text())
        self.map_context = None
        try:
            self.map_context = LaneMapContext(self.p('map_dir'))
        except (OSError, ValueError, KeyError) as exc:
            self.map_error = str(exc)
        self.pub = self.create_publisher(String, self.p('output_topic'), 5)
        self.create_subscription(PointCloud2, self.p('lidar_topic'), self.cloud, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.p('odometry_topic'), self.odometry, qos_profile_sensor_data)
        self.create_subscription(String, self.p('fusion_topic'), self.fused, 5)
        self.create_subscription(TFMessage, '/tf', lambda m:self.transforms(m, False), qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/tf_static', lambda m:self.transforms(m, True),
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(.1, self.tick)

    def p(self, key):
        return self.get_parameter(key).value

    def cloud(self, msg):
        if not self.scan_stamps or stamp(msg)>self.scan_stamps[-1]:self.scan_stamps.append(stamp(msg))
        # Retain an unresolved scan until its exact-stamp TF arrives. Replacing
        # it with every newer scan can starve processing when MORAI TF lags.
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.latest is not None and self.processed != stamp(self.latest) and self.latest is not self.budget_rejected_scan and fresh(stamp(self.latest), now):
            return
        self.latest = msg
        self.cloud_received = time.monotonic()
        self.cloud_received_ros = now

    def odometry(self, msg):
        self.odom.append((msg, time.monotonic()))

    def fused(self, msg):
        self.fusion = None
        try:
            value = json.loads(msg.data, parse_constant=lambda _: (_ for _ in ()).throw(ValueError('NONFINITE_FUSION')))
            if not isinstance(value, dict):
                raise ValueError('FUSION_OBJECT_REQUIRED')
            self.fusion = value
            self.fusion_received = time.monotonic()
        except (ValueError, TypeError):
            self.fusion_received = None

    def transforms(self, msg, static):
        for original in msg.transforms:
            try:
                transform = copy.deepcopy(original)
                transform.header.frame_id = canonical_frame(transform.header.frame_id)
                transform.child_frame_id = canonical_frame(transform.child_frame_id)
                transform_matrix(transform, transform.header.frame_id, transform.child_frame_id)
                if static:
                    self.buffer.set_transform_static(transform, 'occupancy_tf')
                else:
                    self.buffer.set_transform(transform, 'occupancy_tf')
            except (ValueError, TransformException):
                self.error = 'INVALID_OCCUPANCY_TF'

    def measure(self, now):
        msg = self.latest
        if msg is None or not fresh(stamp(msg), now) or self.cloud_received is None or not 0 <= time.monotonic()-self.cloud_received <= .5:
            raise ValueError('OCCUPANCY_LIDAR_STALE_OR_MISSING')
        if msg is self.budget_rejected_scan:
            raise ValueError("OCCUPANCY_OBSTACLE_BUDGET")
        if not self.odom:
            raise ValueError('OCCUPANCY_ODOMETRY_MISSING')
        alignment_started = time.monotonic()
        aligned, received, alignment=aligned_pose(self.odom,stamp(msg))
        odom, _ = min(self.odom, key=lambda entry:abs(stamp(entry[0])-stamp(msg)))
        if not fresh(stamp(odom), now) or not 0 <= time.monotonic()-received <= .5 or abs(stamp(odom)-stamp(msg)) > .1:
            raise ValueError('OCCUPANCY_ODOMETRY_TIME_SKEW')
        if odom.header.frame_id != 'map' or odom.child_frame_id != 'base_link':
            raise ValueError('OCCUPANCY_ODOMETRY_FRAME')
        pose = odom.pose.pose
        q = pose.orientation
        if not all(math.isfinite(v) for v in (q.x,q.y,q.z,q.w,pose.position.x,pose.position.y)) or abs(sum(v*v for v in (q.x,q.y,q.z,q.w))-1) > .01:
            raise ValueError('OCCUPANCY_ODOMETRY_POSE')
        # This implementation is planar; reject unmodelled vehicle tilt.
        if abs(q.x) > .02 or abs(q.y) > .02:
            raise ValueError('OCCUPANCY_NONPLANAR_POSE')
        ego = [pose.position.x, pose.position.y,
               math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
        ego=aligned
        if self.processed == stamp(msg):
            return self.result, ego
        validate_cloud(msg)
        source = canonical_frame(msg.header.frame_id)
        matrix = np.eye(4) if source == 'base_link' else transform_matrix(
            self.buffer.lookup_transform('base_link', source, Time.from_msg(msg.header.stamp)), 'base_link', source)
        aligned_at = time.monotonic()
        raw = xyz_points(msg)
        if not np.isfinite(raw).all():
            raise ValueError('OCCUPANCY_NONFINITE_RETURNS')
        _, points = rigid_points(raw, matrix)
        filter_diagnostic=None
        if getattr(self,'function_filter_config',None) is not None:
            from .vehicle_self_filter import compare_body_filter
            trial=compare_body_filter(raw,matrix,self.function_filter_config,
                source_stamp_s=stamp(msg),transform_stamp_s=stamp(msg),tf_status='EXACT_STAMP')
            filter_diagnostic={k:v for k,v in trial.items() if not isinstance(v,np.ndarray)}
            filter_diagnostic.update(applied_to_detection=False,self_identity='UNKNOWN',
                detection_removed_count=0)
        alignment['observed_scan_period_s']=float(np.median(np.diff(self.scan_stamps))) if len(self.scan_stamps)>=6 else 0.
        self.spatial_packet = None
        process_started = time.monotonic()
        try:
            result = self.core.process(points, ego, stamp(msg), alignment, matrix)
        except ValueError as exc:
            if str(exc) == 'OCCUPANCY_OBSTACLE_BUDGET':
                # This scan completed clustering. New TF cannot change its count.
                self.budget_rejected_scan = msg
            if str(exc) == 'OCCUPANCY_OBSTACLE_BUDGET' and self.p('budget_capture_file') and not self.captured_budget:
                self.captured_budget = True
                try:
                    with Path(self.p('budget_capture_file')).open('xb') as stream:
                        np.savez_compressed(stream, points=points, ego=ego, stamp=stamp(msg), matrix=matrix,
                            model=json.dumps(self.simple_evidence), alignment=json.dumps(alignment))
                except OSError as capture_error:
                    self.get_logger().warning(str(capture_error))
            raise
        finally:
            spatial = self.core.spatial_occupancy
            if spatial is not None and time.monotonic() - process_started <= .4:
                self.spatial_packet = dict(spatial, source_frame=source, tf_status='EXACT_STAMP',
                    point_count=len(points),simulation_self_filter_diagnostics=filter_diagnostic,
                    raw_payload_sha256=hashlib.sha256(msg.data).hexdigest(), ego_map=ego,
                    map_hash=self.map_context.map_hash if self.map_context else None,
                    producer_timing=dict(cloud_receipt_ros_s=self.cloud_received_ros,
                        cloud_receipt_monotonic_s=self.cloud_received,
                        alignment_start_monotonic_s=alignment_started,
                        alignment_done_monotonic_s=aligned_at,
                        processing_start_monotonic_s=process_started,
                        voxel_packet_ready_monotonic_s=time.monotonic()))
        result.update(source_stamp_s=stamp(msg), lidar_frame=source, tf_status='EXACT_STAMP',
                      matrix_base_from_lidar=matrix.tolist(),
                      odometry_alignment=alignment,
                      point_count=len(points), ego_map=ego,
                      lanes=lane_states(self.map_context, ego, result['tracks']))
        self.processed, self.result = stamp(msg), result
        return result, ego

    def wait_for_odometry_bracket(self, now, wall):
        """Bounded scheduling wait, never publish a partial scan as a measurement.

        The next odometry sample may arrive after the LiDAR callback. Retain
        that scan for exact interpolation; never substitute a nearest pose.
        Existing consumers still expire their last completed sample normally.
        """
        if not self.p('morai_function_test_mode') or self.latest is None or not self.odom:
            return False
        target=stamp(self.latest)
        times=[stamp(m) for m,_ in self.odom
               if m.header.frame_id=='map' and m.child_frame_id=='base_link']
        if (not times or max(times)>=target or not fresh(target,now)
                or self.cloud_received is None or not 0<=wall-self.cloud_received<=.5):
            return False
        return LaneOccupancyNode.wait_for_scan_alignment(self,now,wall)

    def wait_for_scan_alignment(self, now, wall):
        if not self.p('morai_function_test_mode') or self.latest is None:
            return False
        target=stamp(self.latest)
        if (not fresh(target,now) or self.cloud_received is None
                or not 0<=wall-self.cloud_received<=.5):
            return False
        waiting=getattr(self,'scan_alignment_wait',None)
        if waiting is None or waiting[0]!=target:
            waiting=(target,wall)
            self.scan_alignment_wait=waiting
        return 0<=wall-waiting[1]<.1

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        wall = time.monotonic()
        result = {}
        errors = ['OCCUPANCY_DISTANCE_VELOCITY_UNVERIFIED',
                  'OCCUPANCY_VISIBILITY_MODEL_UNVERIFIED', 'OCCUPANCY_PREDICTION_UNVERIFIED']
        try:
            if self.last_ros_now is not None and now < self.last_ros_now:
                self.core = OccupancyMeasurements(self.simple_evidence)
                self.scan_stamps.clear()
                self.result = self.processed = None
                self.budget_rejected_scan = None
                self.spatial_packet = None
                raise ValueError('OCCUPANCY_CLOCK_REWIND')
            result, ego = self.measure(now)
            self.error = ''
        except (ValueError, TypeError, KeyError, TransformException) as exc:
            self.error = str(exc)
            if (self.error=='OCCUPANCY_ODOMETRY_BRACKET_MISSING'
                    and self.wait_for_odometry_bracket(now,wall)
                    or isinstance(exc,TransformException)
                    and self.error.startswith('Lookup would require extrapolation into the future.')
                    and LaneOccupancyNode.wait_for_scan_alignment(self,now,wall)):
                # No invented empty occupancy and no replay with a new stamp.
                # Retry the retained raw scan for exact TF/odometry. If it cannot
                # align within 100 ms, publish the real error as before.
                self.last_ros_now=now
                return
            errors.append(self.error)
        self.last_ros_now = now
        if self.map_context is None:
            errors.append('OCCUPANCY_MAP_UNAVAILABLE')
        topics = [self.p(k) for k in ('lidar_topic','odometry_topic','fusion_topic','output_topic')]
        errors += [t+': PRODUCER_NOT_EXCLUSIVE' for t in topics if self.count_publishers(t) != 1]
        fusion = self.fusion or {}
        if not fresh(fusion.get('stamp_s'), now) or self.fusion_received is None or not 0 <= wall-self.fusion_received <= .5:
            errors.append('OCCUPANCY_FUSION_STALE_OR_MISSING')
        elif fusion.get('risk_valid') is not True:
            errors.append('OCCUPANCY_FUSION_UNVERIFIED')
        # Do not merge unregistered camera boxes or truth /object_status into
        # measured tracks. Existing fusion measurements are attached separately.
        packet = dict(schema=1, provenance='REAL_SENSOR_UNVERIFIED', frame_id='map',
            stamp_s=result.get('source_stamp_s', 0.), generated_stamp_s=now,
            map_hash=self.map_context.map_hash if self.map_context else '',
            verified=False, evidence='', confidence=0.,
            coverage_polygon_m=[], prediction_horizon_s=0., tracks=[],
            lanes=lane_states(None, [0.,0.,0.], []), rejection_reasons=errors,
            map_error=self.map_error, **{k:v for k,v in result.items()
                if k not in ('tracks','coverage_polygon_m','prediction_horizon_s','lanes','objects_base')})
        if self.latest is not None and self.core.audit.get('stamp_s') == stamp(self.latest):
            packet['obstacle_budget_audit'] = dict(self.core.audit,
                process_peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
        packet.update(tracks=result.get('tracks', []), lanes=result.get('lanes', packet['lanes']),
                      objects_base=result.get('objects_base', []),
                      fusion_observations=fusion.get('tracks', []) if fresh(fusion.get('stamp_s'),now) else [])
        finish = self.get_clock().now().nanoseconds * 1e-9
        if result and (not fresh(packet['stamp_s'], finish) or time.monotonic()-wall > .4):
            packet['rejection_reasons'].append('OCCUPANCY_PROCESSING_EXPIRED')
        certificate=self.simple_evidence
        simple_errors=list(self.simple_evidence_errors)
        # Camera/fusion readiness is irrelevant to this separate qualification.
        simple_errors += [r for r in errors if r not in ('OCCUPANCY_DISTANCE_VELOCITY_UNVERIFIED','OCCUPANCY_VISIBILITY_MODEL_UNVERIFIED','OCCUPANCY_PREDICTION_UNVERIFIED','OCCUPANCY_FUSION_UNVERIFIED','OCCUPANCY_FUSION_STALE_OR_MISSING','OCCUPANCY_MAP_UNAVAILABLE') and not r.startswith(self.p('fusion_topic')+':')]
        certificate_errors=runtime_evidence_errors(certificate,finish)
        simple_errors+=certificate_errors
        if not result or not fresh(packet['stamp_s'],finish):simple_errors.append('SIMPLE_OBSERVATION_MISSING_OR_EXPIRED')
        if certificate and (packet.get('lidar_frame')!=certificate.get('lidar_frame') or not np.allclose(np.asarray(packet.get('matrix_base_from_lidar',np.zeros((4,4)))),np.asarray(certificate['base_from_lidar']),atol=.001)):
            simple_errors.append('SIMPLE_REGISTERED_LIDAR_TRANSFORM_MISMATCH')
        for track in packet['tracks']:
            fit=track['motion_candidate']
            qualified=bool(certificate) and not certificate_errors and 'SIMPLE_REGISTERED_LIDAR_TRANSFORM_MISMATCH' not in simple_errors and fit.get('valid') is True and track.get('motion_classification')=='STATIC_VERIFIED' and track.get('visible') is True and 0<=track['age_s']<=.5
            track['simple_measurement_valid']=qualified
            if not qualified:simple_errors.append('SIMPLE_TRACK_UNVERIFIED')
        packet.update(simple_verified=not simple_errors,simple_rejection_reasons=sorted(set(simple_errors)),
            simple_evidence_identity=self.evidence_identity,
            simple_visibility_model=certificate.get('lidar_model'),simple_observed_cell_count=len(packet.get('simple_observed_cells_base',[])),
            simple_qualification_sha256=certificate.get('sha256'),
            simple_prediction_horizon_s=certificate.get('prediction_horizon_s',0))
        period=float(np.median(np.diff(self.scan_stamps))) if len(self.scan_stamps)>=6 else None
        packet['observed_scan_period_s']=period
        if certificate and (period is None or abs(period-certificate['lidar_model']['scan_period_s'])>max(.002,.25*certificate['lidar_model']['scan_period_s'])):
            packet['simple_verified']=False
            packet['simple_rejection_reasons'].append('SIMPLE_LIDAR_SCAN_PERIOD_UNVERIFIED')
        motion=packet.get('odometry_alignment',{})
        if certificate and (motion.get('ego_speed_mps',float('inf'))>certificate['max_ego_speed_mps'] or abs(motion.get('ego_yaw_rate_radps',float('inf')))>certificate['max_ego_yaw_rate_radps']):
            packet['simple_verified']=False
            packet['simple_rejection_reasons'].append('SIMPLE_EGO_MOTION_OUTSIDE_MEASURED_SCOPE')
        if 'obstacle_budget_audit' in packet:
            packet['obstacle_budget_audit']['tick_ms'] = (time.monotonic()-wall)*1000
        spatial = self.spatial_packet
        if (spatial and self.latest is not None and spatial['stamp_s'] == stamp(self.latest)
                and fresh(spatial['stamp_s'], finish) and time.monotonic()-self.cloud_received <= .5
                and time.monotonic()-wall <= .4):
            packet['spatial_occupancy'] = dict(spatial, producer_publish_monotonic_s=time.monotonic())
        if 'spatial_occupancy' not in packet:
            packet['spatial_input_error']=self.error or 'OCCUPANCY_SPATIAL_RESULT_UNAVAILABLE'
        self.pub.publish(String(data=json.dumps(packet, allow_nan=False)))


def main(args=None):
    import signal
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    running = [True]
    signal.signal(signal.SIGINT, lambda *_:running.__setitem__(0, False))
    signal.signal(signal.SIGTERM, lambda *_:running.__setitem__(0, False))
    node = LaneOccupancyNode()
    try:
        while running[0] and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
