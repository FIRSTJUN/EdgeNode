"""Independent ROS diagnostics for existing avoidance generation and validation."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from morai_ros2_msgs.msg import ObjectStatusList
from nav_msgs.msg import Odometry, Path as RosPath
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Float32, String
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray
from tf2_ros import Buffer, TransformListener, TransformException

from edgenode_planning.avoidance_speed import constant_speed_metrics
from edgenode_planning.footprint_selection import generate_partial_preview
from edgenode_planning.stopped_overtake import OvertakeConfig, generate_stopped_candidate
from edgenode_planning.avoidance_collision import AvoidanceCollisionValidator
from edgenode_planning.avoidance_runtime import CandidateCache, synchronize, time_plan
from edgenode_planning.apf_path_selection import path_hash
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.lane_geometry import LaneGeometry
from edgenode_planning.lane_policy import map_fingerprint
from edgenode_planning.lane_structure import LaneStructureAnalyzer
from edgenode_planning.local_path_planner import LocalPathPlanner
from edgenode_planning.map_matcher import MapMatcher
from edgenode_planning.offline_avoidance import OfflineAvoidanceGenerator, boxes
from edgenode_planning.current_path_occupancy import inspect_current_path, map_to_base
from edgenode_planning.continuous_adjacent import explore
from edgenode_planning.spatial_occupancy import compare_spatial_occupancy, intersect_voxels
from edgenode_planning.route_reconstruction import RouteReconstructor
from edgenode_planning.planning_reference import reconstruct_reference,reference_comparison,scan_reference
from .avoidance_shadow import AvoidanceShadow, PreviewContext, PreviewWork, diagnostic_link, candidate_connection_diagnostics
from .apf_path_diagnostics import ContinuousReference
from .apf_simple_evidence import load_simple_evidence, runtime_evidence_errors
from .lidar_visibility import in_sensor_view
from .occupancy_tracking import aligned_pose
from edgenode_planning.driving_path_safety import evaluate_driving_path, assess_stopping
from .driving_path_markers import markers as driving_markers


def stamp(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


def xyz(message):
    return [[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in message.poses]


def unknown(*reasons):
    return dict(collision_status='UNKNOWN', observation_coverage='UNKNOWN',
                execution_status='EXECUTION_NOT_AUTHORIZED', execution_authorized=False,
                actuation_enabled=False, reason=list(reasons))


class AvoidanceDiagnostics(Node):
    def __init__(self):
        super().__init__('avoidance_input_diagnostics')
        for name, value in dict(map_dir='/workspace/local_data/kcity_mgeo', route_file='',
                                morai_function_test_mode=False,morai_overtake_enabled=False,design_file='', qualification_file='', clock_id='', worker_timeout_s=.5, shadow_mode=False, shadow_npc_preview=False,
                                shadow_test_speed_kmh=10., shadow_test_accel_limit_mps2=1.5,
                                shadow_partial_overtake_preview=False, shadow_partial_clearance_trial_m=.8,
                                stopped_overtake_confirmation_s=3.,
                                local_horizon_m=20., local_spacing_m=2.,
                                driving_coverage_mode='STOPPING_CORRIDOR').items():
            self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
        if self.parameter('morai_overtake_enabled') and not (
                self.parameter('morai_function_test_mode') and self.parameter('shadow_mode')
                and self.parameter('shadow_npc_preview') and self.parameter('shadow_partial_overtake_preview')):
            raise ValueError('MORAI_OVERTAKE_REQUIRES_FUNCTION_SHADOW_AND_EXISTING_STOPPED_PREVIEW')
        directory = self.parameter('map_dir')
        planner = DijkstraPlanner(directory)
        self.projector = LocalPathPlanner()
        self.use_planning_reference_context=self.parameter('morai_function_test_mode') is True
        self.reference_contexts=deque(maxlen=80)
        if self.use_planning_reference_context:
            self.create_subscription(String,'/planning/local_path_context',self.receive_reference_context,10)
        self.route_reconstructor = RouteReconstructor(planner)
        self.analyzer = LaneStructureAnalyzer(MapMatcher(directory), planner, self.projector)
        self.generator = OfflineAvoidanceGenerator(self.analyzer, ContinuousReference)
        self.identity = map_fingerprint(directory)
        self.route = self.read_file('route_file')
        self.route = self.route.get('route', self.route)
        self.design = self.read_file('design_file')
        self.design = self.design.get('model', self.design)
        self.cache = CandidateCache()
        self.route_geometry = None
        self.validator = AvoidanceCollisionValidator(sensor_view=in_sensor_view,
            qualification_loader=load_simple_evidence, runtime_errors=runtime_evidence_errors)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.samples = {name: deque(maxlen=80) for name in ('global', 'local', 'lane', 'lidar', 'speed')}
        self.odom = deque(maxlen=150)
        self.cloud_stamps = deque(maxlen=80)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.future = None
        self.last_now = None
        self.last_scan = None
        self.publisher = self.create_publisher(String, '/planning/avoidance_input_diagnostics', 5)
        self.driving_pub = self.create_publisher(String, '/planning/driving_path_safety', 5)
        self.driving_markers_pub = self.create_publisher(MarkerArray, '/planning/driving_path_markers', 2)
        self.shadow = AvoidanceShadow(OvertakeConfig(
            stationary_duration_s=self.parameter('stopped_overtake_confirmation_s'))) if self.parameter('shadow_mode') else None
        if getattr(self, 'shadow', None):
            self.targets = deque(maxlen=80)
            self.cross_validation = None
            self.create_subscription(String, '/perception/object_cross_validation',
                                     self.receive_cross_validation, qos_profile_sensor_data)
            self.shadow_pub = self.create_publisher(String, '/planning/avoidance_shadow', 5)
            self.create_subscription(Float32, '/planning/target_speed', self.receive_target, qos_profile_sensor_data)
        self.geometry_pool = ThreadPoolExecutor(max_workers=1)
        self.preview_work = PreviewWork(self.geometry_pool)
        self.corridor_cache = CandidateCache(ttl=5.)
        self.preview_epoch = 0
        self.npc_samples = deque(maxlen=80)
        if self.shadow and self.parameter('shadow_npc_preview'):
            self.create_subscription(ObjectStatusList, '/object_status',
                                     self.receive_npc, qos_profile_sensor_data)
        for name, topic, kind, qos in (
            ('global', '/planning/global_path', RosPath, qos_profile_sensor_data),
            ('local', '/planning/local_path', RosPath, qos_profile_sensor_data),
            ('lane', '/planning/lane_structure', String, qos_profile_sensor_data),
            ('lidar', '/perception/lane_occupancy', String, qos_profile_sensor_data),
            ('speed', '/planning/corner_speed_profile', String, qos_profile_sensor_data)):
            self.create_subscription(kind, topic, lambda msg, key=name: self.receive(key, msg), qos)
        self.create_subscription(Odometry, '/localization/odometry',
                                 lambda msg: self.odom.append((msg, time.monotonic())), qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/lidar/points', self.cloud, qos_profile_sensor_data)
        self.worker_ready = self.create_guard_condition(self.tick) if self.shadow else None
        self.create_timer(.1, self.tick)

    def parameter(self, name):
        return self.get_parameter(name).value

    def read_file(self, name):
        value = self.parameter(name)
        return json.loads(Path(value).read_text()) if value else {}

    def receive(self, name, message):
        try:
            if name in ('global', 'local'):
                source_stamp, value = stamp(message), message
            else:
                value = json.loads(message.data)
                source_stamp = float(value['stamp_s'] if name == 'lidar' else value['stamp_ns'] * 1e-9)
            if name == 'lidar' and isinstance(value.get('spatial_occupancy'), dict):
                source_stamp = float(value['spatial_occupancy']['stamp_s'])
            if math.isfinite(source_stamp):
                self.samples[name].append((source_stamp, time.monotonic(), value))
        except (ValueError, TypeError, KeyError):
            self.samples[name].clear()

    def receive_reference_context(self,message):
        try:
            owners=self.get_publishers_info_by_topic('/planning/local_path_context')
            if [p.node_name for p in owners]!=['planning_node']:return
            value=json.loads(message.data)
            if not isinstance(value,dict) or value.get('frame_id')!='map':return
            # One context per actual published header; repeated reception is not a new observation.
            if not self.reference_contexts or value!=self.reference_contexts[-1]:self.reference_contexts.append(value)
        except (TypeError,ValueError):return

    def cloud(self, message):
        self.raw_receipt_delay = self.get_clock().now().nanoseconds * 1e-9 - stamp(message)
        self.cloud_stamps.append((stamp(message), message.header.frame_id, time.monotonic(),
                                  hashlib.sha256(message.data).hexdigest()))

    def receive_cross_validation(self, message):
        try:
            self.cross_validation = (json.loads(message.data), time.monotonic())
        except ValueError:
            self.cross_validation = None

    def receive_npc(self, message):
        if message.header.frame_id == 'ObjectInfo':
            self.npc_samples.append((stamp(message), message))

    def receive_target(self, message):
        value = float(message.data)
        self.targets.append((value if math.isfinite(value) else None,
                             self.get_clock().now().nanoseconds * 1e-9))

    def publish(self, report):
        if self.parameter('morai_overtake_enabled') is True:
            report['candidate_connection']=candidate_connection_diagnostics(report,enabled=True,
                npc_preview=self.parameter('shadow_npc_preview'),
                partial_preview=self.parameter('shadow_partial_overtake_preview'))
        self.publisher.publish(String(data=json.dumps(report, allow_nan=False)))
        if getattr(self, 'driving_pub', None):
            normal = report.get('driving_path_safety', dict(status='PATH_UNKNOWN',
                reason=report.get('reason', ['NOT_EVALUATED']), clearance_qualified=False))
            self.driving_pub.publish(String(data=json.dumps(normal, allow_nan=False)))
            self.driving_markers_pub.publish(driving_markers(report))
        if getattr(self, 'shadow', None):
            now = self.get_clock().now().nanoseconds * 1e-9
            inputs = report.get('inputs', {})
            when = inputs.get('speed', {}).get('stamp_s')
            speed = next((row[2] for row in reversed(self.samples['speed']) if row[0] == when), {})
            target = min(self.targets, key=lambda row: abs(row[1] - when),
                         default=(None, None)) if when is not None else (
                             self.targets[-1] if self.targets else (None, None))
            points = report.get('global_points_xyz')
            route_id = path_hash(points) if points else None
            result = self.shadow.evaluate(now, report, speed, target, route_id)
            cross = getattr(self, 'cross_validation', None)
            if cross is not None:
                evidence, received = cross
                scan = result['inputs']['obstacle']['stamp_s']
                if (scan is not None and evidence.get('lidar_stamp_s') == scan
                        and now <= evidence.get('valid_until_s', 0)
                        and time.monotonic()-received <= .5
                        and evidence.get('source_raw_sha256') ==
                            report.get('spatial_occupancy', {}).get('raw_payload_sha256')):
                    result['object_cross_validation'] = evidence
                else:
                    result['object_cross_validation'] = dict(status='UNOBSERVED',
                        reason='CROSS_VALIDATION_STALE_OR_DIFFERENT_SCAN')
            else:
                result['object_cross_validation'] = dict(status='UNOBSERVED', reason='CROSS_VALIDATION_MISSING')
            result['arbitration_done_monotonic_s'] = time.monotonic()
            result['publish_preparation_ros_s'] = self.get_clock().now().nanoseconds * 1e-9
            self.shadow_pub.publish(String(data=json.dumps(result, allow_nan=False)))

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.last_now is not None and now < self.last_now:
            for history in self.samples.values():
                history.clear()
            self.odom.clear()
            self.cloud_stamps.clear()
            if getattr(self, 'shadow', None):
                self.targets.clear()
                self.npc_samples.clear()
                self.preview_epoch += 1
                self.corridor_cache = CandidateCache(ttl=5.)
            self.buffer.clear()
            self.cache = CandidateCache()
            self.last_scan = None
            self.expired = True
        self.last_now = now
        if self.future is not None:
            elapsed = time.monotonic() - self.started
            if elapsed > self.parameter('worker_timeout_s'):
                self.expired = True
            if not self.future.done():
                self.publish(unknown('PROCESSING_TIMEOUT' if self.expired else 'PROCESSING_PENDING'))
                return
            try:
                report = self.future.result()
            except Exception as exc:
                report = unknown('VALIDATION_INPUT_ERROR:' + str(exc))
            self.future = None
            speed_bound_required = report.get('driving_path_safety', {}).get('coverage_mode') == 'STOPPING_CORRIDOR'
            source_expired = any(not 0 <= now - item['stamp_s'] <= .5
                                 for key, item in report.get('inputs', {}).items()
                                 if key != 'speed' or speed_bound_required)
            if self.expired or source_expired or not 0 <= now - self.scan_stamp <= .5:
                discarded = report
                report = unknown('PROCESSING_TIMEOUT' if self.expired else 'RESULT_SOURCE_EXPIRED')
                if 'geometry_context' in discarded:
                    report['discarded_worker_timing'] = {
                        key: discarded.get(key) for key in (
                            'generation_elapsed_s', 'candidate_cache_hit', 'scan_age_at_dispatch_ms',
                            'test_model_comparison_ms', 'validation_elapsed_s')}
                    report['discarded_worker_timing']['worker_elapsed_s'] = elapsed
                self.cache = CandidateCache()
            elif 'geometry_context' in report:
                route_now = self.samples['global'][-1][2] if self.samples['global'] else None
                current_npc = self.npc_samples[-1][1].npc_list if self.npc_samples else []
                previous = report['shadow_npc']
                if (route_now is None or xyz(route_now) != report['global_points_xyz']
                        or len(current_npc) != 1 or current_npc[0].unique_id != previous['id']
                        or not np.allclose([current_npc[0].position.x, current_npc[0].position.y],
                                           previous['center_xy_m'], atol=.001, rtol=0)
                        or not np.allclose([current_npc[0].size.x, current_npc[0].size.y,
                                            math.radians(current_npc[0].heading)],
                                           [*previous['size_m'], previous['yaw_rad']], atol=.001, rtol=0)):
                    report = unknown('CANDIDATE_CONTEXT_CHANGED')
                else:
                    report.pop('geometry_context')
            self.publish(report)
            return
        fallback = self.cloud_stamps[-1][0] if self.cloud_stamps else None
        data, reasons, metadata = synchronize(self.samples, now, fallback_stamp=fallback)
        # Speed data are reported separately so missing timing does not hide a
        # geometry candidate or prevent the collision validator reporting UNKNOWN.
        geometry_reasons = [r for r in reasons if not r.startswith('speed:')]
        packet = data.get('lidar')
        report = unknown(*reasons)
        report['inputs'] = metadata
        report['time_plan_status'] = 'UNKNOWN'
        report['vehicle_extents_status'] = 'UNVERIFIED'
        report['obstacle_extent_status'] = 'UNVERIFIED'
        if 'lane' in data:
            lane = data['lane']
            report['current_link_id'] = lane.get('current_link_id')
            report['lane_pose_stamp_ns'] = lane.get('pose_stamp_ns')
            report['adjacent_candidates'] = {
                side: lane.get('adjacent_candidate_' + side) for side in ('left', 'right')
            }
        if 'speed' in data:
            report['speed_limits'] = {k: data['speed'].get(k) for k in
                                      ('status', 'recommended_speed_kmh', 'target_speed_kmh', 'max_drive_speed_kmh')}
        raw_packet = self.samples['lidar'][-1][2] if self.samples['lidar'] else {}
        if raw_packet:
            report['lidar'] = {k: raw_packet.get(k) for k in (
                'stamp_s', 'tf_status', 'simple_verified', 'simple_rejection_reasons',
                'simple_observed_cell_count', 'lidar_frame', 'rejection_reasons')}
            if 'obstacle_budget_audit' in raw_packet:
                report['obstacle_budget_audit'] = raw_packet['obstacle_budget_audit']
            spatial = raw_packet.get('spatial_occupancy')
            if isinstance(spatial, dict) and 0 < spatial.get('stamp_s', 0) <= now and now-spatial['stamp_s'] <= .5:
                report['spatial_occupancy'] = {k: v for k, v in spatial.items() if k != 'occupied_voxels'}
                report['spatial_occupancy']['occupied_voxel_count'] = len(spatial.get('occupied_voxels', []))
            tracks = raw_packet.get('tracks', [])
            report['track_count'] = len(tracks)
            report['observed_extent_count'] = sum(bool(t.get('observed_size_m')) for t in tracks)
            report['qualified_extent_count'] = sum(t.get('full_extent_verified') is True for t in tracks)
            report['qualified_velocity_count'] = sum(t.get('velocity_valid') is True for t in tracks)
        spatial = packet.get('spatial_occupancy') if packet else None
        source = spatial if spatial else packet
        if self.cloud_stamps:
            raw_stamp, frame, received = self.cloud_stamps[-1][:3]
            report['raw_lidar'] = dict(stamp_s=raw_stamp, frame_id=frame, age_s=now-raw_stamp,
                                     source_to_receipt_s=getattr(self, 'raw_receipt_delay', None))
            if source and not any(abs(row[0]-source['stamp_s']) <= 1e-6
                    and (not spatial or len(row) > 3 and row[3] == spatial.get('raw_payload_sha256'))
                    and 0 <= time.monotonic()-row[2] <= .5 for row in self.cloud_stamps):
                geometry_reasons.append('SOURCE_SCAN_NOT_MATCHED')
                report['reason'].append('SOURCE_SCAN_NOT_MATCHED')
        if packet or fallback:
            alignment_started = time.perf_counter()
            try:
                scan_time = source['stamp_s'] if source else fallback
                frame = (spatial['source_frame'] if spatial else packet['lidar_frame']) if packet else self.cloud_stamps[-1][1].lstrip('/')
                if not 0 < scan_time <= now or now - scan_time > .5:
                    raise ValueError('RAW_SCAN_STALE_OR_INVALID')
                when = Time(nanoseconds=round(scan_time * 1e9))
                for target, source_frame in (('map', 'base_link'), ('base_link', frame)):
                    try:
                        transform = self.buffer.lookup_transform(target, source_frame, when)
                        report.setdefault('tf', []).append(dict(target=target, source=source_frame,
                            requested_stamp_s=scan_time, stamp_s=stamp(transform)))
                    except TransformException as exc:
                        reason = 'TF_' + type(exc).__name__ + ':' + str(exc)
                        geometry_reasons.append(reason)
                        report['reason'].append(reason)
                pose, received, bracket = aligned_pose(tuple(self.odom), scan_time)
                if time.monotonic() - received > .5:
                    raise ValueError('LOCALIZATION_RECEIPT_STALE')
                report['localization'] = bracket
                report['ego_map'] = pose
                report['ego_speed_kmh'] = bracket['ego_speed_mps'] * 3.6
            except (TransformException, ValueError, KeyError, TypeError) as exc:
                reason = type(exc).__name__ + ':' + str(exc)
                geometry_reasons.append(reason)
                report['reason'].append(reason)
            report['alignment_done_monotonic_s'] = time.monotonic()
            report['tf_pose_alignment_elapsed_ms'] = (time.perf_counter()-alignment_started)*1000
        if geometry_reasons or not packet:
            self.publish(report)
            return
        if source['stamp_s'] == self.last_scan:
            return
        self.last_scan = self.scan_stamp = source['stamp_s']
        self.started = time.monotonic()
        self.expired = False
        if getattr(self, 'shadow', None) and self.npc_samples:
            npc_stamp, npc = min(self.npc_samples, key=lambda row: abs(row[0]-self.scan_stamp))
            if abs(npc_stamp-self.scan_stamp) <= .05:
                data['npc'] = (npc_stamp, npc)
        report['scan_age_at_dispatch_ms'] = (now-self.scan_stamp)*1000
        report['dispatch_monotonic_s'] = self.started
        self.future = self.pool.submit(self.evaluate, data, pose, now, report, self.cache)
        if getattr(self, 'worker_ready', None):
            self.future.add_done_callback(lambda _: self.worker_ready.trigger())

    def evaluate(self, data, pose, now, report, cache):
        report['worker_start_monotonic_s'] = time.monotonic()
        packet, lane = data['lidar'], data['lane']
        # Selected synchronized packet only; partial sizes never qualify full extents.
        report['overtake_tracks'] = (packet.get('tracks', [])
            if packet.get('tf_status') == 'EXACT_STAMP' and packet.get('frame_id') == 'map'
            and packet.get('stamp_s') == packet.get('spatial_occupancy', packet).get('stamp_s') else [])
        spatial = packet.get('spatial_occupancy')
        body = None
        if spatial:
            body = self.inspect_spatial(data, pose, now, report)
            if not report.get('spatial_context_aligned'):
                return report
            if getattr(self, 'shadow', None) and self.parameter('shadow_npc_preview'):
                return self.evaluate_npc_preview(data, pose, now, report)
            if packet['stamp_s'] != spatial['stamp_s']:
                report['reason'].append('TRACKS_UNAVAILABLE_FOR_ALIGNED_SCAN')
                return report
        source_stamp = packet['stamp_s']
        report['time_plan_status'] = 'UNKNOWN'
        report['vehicle_extents_status'] = 'UNVERIFIED'
        report['obstacle_extent_status'] = 'OBSERVED_EXTENT_ONLY_OR_MISSING'
        if (packet.get('tf_status') != 'EXACT_STAMP' or packet.get('frame_id') != 'map'
                or packet.get('map_hash') not in (self.identity['digest'], self.identity['files']['link_set.json'])
                or data['global'].header.frame_id != 'map' or data['local'].header.frame_id != 'map'
                or lane.get('frame_id') != 'map' or lane.get('map_match_status') != 'MATCHED'
                or not lane.get('fresh') or abs((lane.get('pose_stamp_ns') or 0)*1e-9-source_stamp) > .1):
            report['reason'].append('MAP_LANE_OR_LIDAR_CONTEXT_UNVERIFIED')
            return report
        if not np.allclose(packet.get('ego_map', [math.inf]*3), pose, atol=.05, rtol=0):
            report['reason'].append('LIDAR_LOCALIZATION_POSE_MISMATCH')
            return report
        global_points = xyz(data['global'])
        recovered = self.route_reconstructor.recover(global_points)
        if recovered['status'] != 'EXACT_UNIQUE':
            report['reason'].append('ORDERED_ROUTE_IDENTITY_MISSING_OR_CHANGED')
            return report
        route = dict(points=global_points, link_ids=recovered['link_ids'])
        current = lane.get('current_link_id')
        candidates = {side: lane.get('adjacent_candidate_' + side) for side in ('left', 'right')}
        report.update(current_link_id=current, adjacent_candidates=candidates)
        corridors = report.get('continuous_corridors', {})
        valid_corridors = [(side, item['target_link_ids'][0]) for side, item in corridors.items()
                           if item['status'] == 'GEOMETRIC_CANDIDATE']
        continuous_seed = valid_corridors[0] if len(valid_corridors) == 1 else None
        if not continuous_seed and not any(isinstance(c, dict) and c.get('status') == 'ADJACENT_CANDIDATE' for c in candidates.values()):
            report['reason'].append('NO_ADJACENT_CANDIDATE')
            return report
        if not self.design:
            report['reason'].append('EXPLICIT_GEOMETRY_DESIGN_MISSING')
            return report
        local = self.projector.extract(route['points'], *pose[:2],
            horizon_m=self.parameter('local_horizon_m'), resample_spacing_m=self.parameter('local_spacing_m'))
        observed = xyz(data['local'])
        if local is None or np.shape(local['points']) != np.shape(observed) or not np.allclose(local['points'], observed, atol=.05, rtol=0):
            report['reason'].append('LOCAL_REFERENCE_CONTEXT_MISMATCH')
            return report
        local['points'] = observed
        if self.route_geometry is None or self.route_geometry.links['route']['points'] != route['points']:
            self.route_geometry = LaneGeometry({'route': dict(points=route['points'])}, {'route'})
        obstacles = []
        for track in packet.get('tracks', []):
            if (not track.get('full_extent_verified') or not track.get('orientation_valid')
                    or not track.get('measurement_uncertainty_valid') or not track.get('visible')
                    or not (track.get('measurement_valid') or track.get('simple_measurement_valid'))
                    or not 0 <= track.get('age_s', math.inf) <= .5):
                continue
            point = track['observed_map_xy_m']
            size = track['observed_size_m'][:2]
            station = self.route_geometry.project('route', point)
            if station['station'] > local['progress_arc_m'] and station['distance'] <= size[1]/2:
                obstacles.append(dict(center_xy_m=point, size_m=size, yaw_rad=track['observed_yaw_map_rad'],
                    route_station_m=station['station'], pass_clearance_m=self.design['pass_clearance_m']))
        if not obstacles:
            report['reason'].append('QUALIFIED_FORWARD_OBSTACLE_EXTENT_MISSING')
            return report
        obstacle = min(obstacles, key=lambda value: value['route_station_m'])
        key = json.dumps([route, current, pose, local, candidates, obstacle, continuous_seed], sort_keys=True, allow_nan=False)
        started = time.perf_counter()
        path, created, hit = cache.get(key, source_stamp,
            lambda: self.generator.generate(route, local, pose, current, obstacle, self.design,
                                            continuous_seed=continuous_seed))
        report.update(path_generation_status=path['generation_status'], path_source_stamp_s=created,
                      path_valid_until_s=created + cache.ttl, candidate_cache_hit=hit,
                      generation_elapsed_s=time.perf_counter()-started, generation_reason=path['reason'])
        if not path['points_xyz']:
            return report
        candidate = candidates.get(path['direction'])
        if not continuous_seed and (not isinstance(candidate, dict)
                or candidate.get('status') != 'ADJACENT_CANDIDATE'
                or candidate.get('link_id') != path['candidate_link_id']):
            report['reason'].append('GENERATED_TARGET_NOT_IN_CURRENT_CANDIDATES')
            return report
        report['candidate_points_xyz'] = path['points_xyz']
        report.update(candidate_phases=path['phases'],candidate_metrics=path['metrics'],
            candidate_direction=path['direction'],candidate_joins=path.get('joins',[]),candidate_boundary_status=path.get('boundary_status'),
            candidate_vehicle_body=path.get('design_model',{}).get('vehicle'),
            candidate_vehicle_shape_status=path.get('actual_vehicle_shape_status','UNKNOWN'),
            candidate_obstacle=path.get('synthetic_obstacle'))
        report['candidate_headings_rad'] = path['headings_rad']
        report['candidate_geometry_status'] = path.get('geometry_status')
        if getattr(self, 'shadow', None):
            report['speed_geometry_comparison'] = [
                dict(speed_kmh=speed, **constant_speed_metrics(
                    path['metrics'], self.design['vehicle']['wheelbase_m'], speed))
                for speed in (10, 20, 30, 40)]
            report['speed_geometry_comparison_scope'] = 'FIXED_GEOMETRY_TEST_MODEL'
        if spatial and body:
            base_xy = map_to_base(path['points_xyz'], pose)
            footprints = boxes(base_xy, np.asarray(path['headings_rad'])-pose[2], body,
                               path['metrics']['footprint_inflation_m'] + body['inflation_m'])
            phases = {p['name']: footprints[p['start_index']:p['end_index']+1] for p in path['phases']}
            report['candidate_spatial_comparison'] = compare_spatial_occupancy(
                spatial, phases, stamp_s=source_stamp, now_s=now,
                footprint_verified=True, tf_verified=True)
        speed = data.get('speed', {})
        request = dict(scope='REAL_RECORD', qualification_path=self.parameter('qualification_file'),
            clock_id=self.parameter('clock_id'), map_hash=packet['map_hash'], path_stamp_s=created,
            start_stamp_s=now, receive_age_s=time.monotonic()-report['inputs']['lidar']['receipt_monotonic_s'])
        # Existing scalar speed recommendations are limits, not arrival times.
        # Only a complete profile explicitly tied to this candidate is usable.
        if speed.get('path_hash') == path_hash(path['points_xyz']):
            xy = np.asarray(path['points_xyz'])[:, :2]
            arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
            try:
                request['time_profile'] = time_plan(arc, speed.get('spatial_speed_profile'),
                    report['localization']['ego_speed_mps'], speed['max_drive_speed_kmh']/3.6)
                report['time_plan_status'] = 'COMPUTED_UNQUALIFIED'
                report['arrival_times'] = request['time_profile']
            except (ValueError, TypeError, KeyError) as exc:
                report['reason'].append(str(exc))
        else:
            report['reason'].append('CANDIDATE_BOUND_SPEED_PROFILE_MISSING')
        validation = self.validator.evaluate(path, packet, request, now)
        report.update(collision_status=validation['collision_status'],
                      observation_coverage=validation['observation_coverage'],
                      last_validation_stamp_s=source_stamp, validation_elapsed_s=validation['elapsed_s'])
        report['reason'].extend(validation['reason'])
        return report


    def evaluate_npc_preview(self, data, pose, now, report):
        """Simulator-assisted geometry preview. LiDAR confirms positive occupancy only."""
        spatial = data['lidar']['spatial_occupancy']
        source_stamp = spatial['stamp_s']
        current = diagnostic_link(data['lane'], report, source_stamp,
            planning_reference_verified=(getattr(self,'use_planning_reference_context',False)
                and report.get('local_reference_comparison',{}).get('status')=='MATCHED'))
        if current is None or not self.design or 'npc' not in data:
            report['reason'].append('SHADOW_ROUTE_OCCURRENCE_DESIGN_OR_NPC_UNAVAILABLE')
            return report
        profile = data.get('speed', {})
        operating_station = profile.get('progress_arc_m')
        if (getattr(self,'use_planning_reference_context',False)
                and report.get('local_reference_comparison',{}).get('status')=='MATCHED'):
            # The local path's own validated context is authoritative for its
            # generation progress; a nearest-time speed message may be another tick.
            report['speed_profile_progress_arc_m']=operating_station
            report['operating_progress_source']='EXACT_PUBLISHED_LOCAL_REFERENCE_CONTEXT'
            operating_station=report['planning_reference_progress']['progress_arc_m']
        elif (profile.get('frame_id') != 'map' or not isinstance(operating_station, (int, float))
                or not math.isfinite(operating_station)
                or abs(operating_station-report['route_progress']['station_m']) > .05):
            report['reason'].append('SHADOW_OPERATING_ROUTE_PROGRESS_MISMATCH')
            return report
        report['operating_progress_arc_m'] = operating_station
        corridors = [(side, row['target_link_ids'][0])
                     for side, row in report.get('continuous_corridors', {}).items()
                     if row['status'] == 'GEOMETRIC_CANDIDATE']
        if self.parameter('morai_overtake_enabled') is True:
            # This maneuver explicitly requests left. A valid right corridor
            # must not make an otherwise unique left corridor ambiguous.
            corridors=[row for row in corridors if row[0]=='left']
        if len(corridors) != 1:
            report['reason'].append('SHADOW_ADJACENT_CORRIDOR_AMBIGUOUS')
            return report
        route = dict(points=report['global_points_xyz'],
                     link_ids=report['route_reconstruction']['link_ids'])
        selected=report.get('planning_reference_progress')
        local=(scan_reference(route['points'],pose,selected,
            horizon_m=self.parameter('local_horizon_m'),spacing_m=self.parameter('local_spacing_m'))
            if selected and getattr(self,'use_planning_reference_context',False) else
            self.projector.extract(route['points'],*pose[:2],horizon_m=self.parameter('local_horizon_m'),resample_spacing_m=self.parameter('local_spacing_m')))
        if local is None or local['nearest_distance_m']>.5:
            report['reason'].append('SHADOW_SCAN_REFERENCE_INVALID');return report
        if self.route_geometry is None or self.route_geometry.links['route']['points'] != route['points']:
            self.route_geometry = LaneGeometry({'route': dict(points=route['points'])}, {'route'})
        npc_stamp, message = data['npc']
        if len(message.npc_list) != 1:
            report['reason'].append('SHADOW_SINGLE_NPC_SCENE_REQUIRED')
            return report
        npc = message.npc_list[0]
        center = [npc.position.x, npc.position.y]
        length, width, yaw = npc.size.x, npc.size.y, math.radians(npc.heading)
        if not np.isfinite([*center, length, width, yaw]).all() or min(length, width) <= 0:
            report['reason'].append('SHADOW_NPC_GEOMETRY_INVALID')
            return report
        station = self.route_geometry.project('route', center)
        if not (station['station'] > local['progress_arc_m'] and station['distance'] <= width/2):
            report['reason'].append('SHADOW_NPC_NOT_ON_FORWARD_ROUTE')
            return report
        npc_body = dict(front_m=length/2, rear_m=length/2, left_m=width/2, right_m=width/2)
        region = boxes(map_to_base([center], pose), np.array([yaw-pose[2]]), npc_body, 0.)
        hits = intersect_voxels(spatial['occupied_voxels'], spatial['voxel_size_m'], region)
        report['shadow_npc'] = dict(id=npc.unique_id, stamp_s=npc_stamp, center_xy_m=center,
            occupied_voxel_count=len(hits), station_m=station['station'],
            provenance='SIMULATOR_OBJECT_STATUS_WITH_LIDAR_REGION_OVERLAP',
            size_m=[length, width], yaw_rad=yaw)
        if not len(hits):
            report['reason'].append('SHADOW_NPC_REGION_HAS_NO_LIDAR_RETURN')
            return report
        obstacle = dict(center_xy_m=center, size_m=[length, width], yaw_rad=yaw,
                        route_station_m=station['station'], pass_clearance_m=self.design['pass_clearance_m'])
        trial = dict(speed_kmh=self.parameter('shadow_test_speed_kmh'), change_time_s=3.,
                     test_model_lateral_accel_limit_mps2=self.parameter('shadow_test_accel_limit_mps2'),
                     processing_budget_s=.8)
        identity = json.dumps([
            self.preview_epoch, route, current, report['route_progress']['link_index'],
            local['progress_segment_index'], corridors, npc.unique_id, trial, self.design,
            self.parameter('local_horizon_m'), self.parameter('local_spacing_m'),
            self.parameter('shadow_partial_overtake_preview'), self.parameter('shadow_partial_clearance_trial_m'),
        ], sort_keys=True, allow_nan=False)
        # A stationary candidate stays tied to its original start pose and
        # progress. An advancing pose uses exact context and the legacy TTL.
        key = PreviewContext(identity, tuple(pose), local['progress_arc_m'],
                             0 <= report['ego_speed_kmh'] <= .1,
                             (*center, length, width, yaw, station['station']))
        started = time.perf_counter()
        report['geometry_context'] = True
        report['cache_lookup_start_monotonic_s'] = time.monotonic()
        def generate_preview():
            if self.parameter('shadow_partial_overtake_preview'):
                if not 0 <= report['ego_speed_kmh']/3.6 <= .05:
                    raise ValueError('PARTIAL_PREVIEW_REQUIRES_OBSERVED_STOPPED_EGO')
                return generate_partial_preview(self.analyzer, ContinuousReference,
                    route, local, pose, current, obstacle, self.design, corridors[0],
                    self.parameter('shadow_partial_clearance_trial_m'))
            if 0 <= report['ego_speed_kmh']/3.6 <= .05:
                return generate_stopped_candidate(self.generator, route, local, pose, current,
                    obstacle, self.design, ego_speed_mps=report['ego_speed_kmh']/3.6,
                    continuous_seed=corridors[0], speed_trial=trial)
            return self.generator.generate(route, local, pose, current, obstacle, self.design,
                continuous_seed=corridors[0], align_start=True, speed_trial=trial)
        path, created, timing = self.preview_work.poll(key, source_stamp, generate_preview)
        report['cache_lookup_done_monotonic_s'] = time.monotonic()
        report['geometry_submissions'] = self.preview_work.submissions
        report['geometry_coalesced'] = self.preview_work.coalesced
        if path is None:
            report['path_generation_status'] = 'PROCESSING_PENDING'
            report['reason'].append('SHADOW_GEOMETRY_PENDING')
            return report
        report['candidate_geometry_status'] = path.get('geometry_status')
        report['overtake_planning_mode'] = path.get('planning_mode', 'MOVING_AVOIDANCE')
        report['departure_plan'] = path.get('departure_plan', {'time_plan_status': 'UNKNOWN'})
        report['stopped_preview_start_matches'] = (
            0 <= report['ego_speed_kmh']/3.6 <= .05 and bool(path['points_xyz'])
            and math.dist(path['points_xyz'][0][:2], pose[:2]) <= .001)
        hit = True
        report['geometry_worker_timing'] = timing
        report.update(path_generation_status=path['generation_status'], generation_reason=path['reason'],
                      candidate_cache_hit=hit, path_source_stamp_s=created,
                      path_valid_until_s=source_stamp+.5,
                      generation_elapsed_s=time.perf_counter()-started,
                      diagnostic_current_link_id=current, lane_change_permission='UNKNOWN',
                      speed_trial=path.get('speed_trial'))
        if not path['points_xyz']:
            return report
        report.update(candidate_points_xyz=path['points_xyz'], candidate_headings_rad=path['headings_rad'], candidate_phases=path['phases'],
                      candidate_metrics=path['metrics'],candidate_direction=path['direction'],
                      candidate_link_id=path.get('candidate_link_id'),candidate_joins=path.get('joins',[]),
                      candidate_boundary_status=path.get('boundary_status'),
            candidate_vehicle_body=path.get('design_model',{}).get('vehicle'),
            candidate_vehicle_shape_status=path.get('actual_vehicle_shape_status','UNKNOWN'),
            candidate_obstacle=path.get('synthetic_obstacle'))
        report['speed_geometry_comparison'] = []
        for value in (10, 20, 30, 40):
            metrics = constant_speed_metrics(path['metrics'], self.design['vehicle']['wheelbase_m'], value)
            within_limit = metrics['maximum_lateral_acceleration_mps2'] <= trial['test_model_lateral_accel_limit_mps2']
            report['speed_geometry_comparison'].append(dict(
                speed_kmh=value, lateral_accel_within_test_limit=within_limit, **metrics))
        report['speed_geometry_comparison_scope'] = 'FIXED_GENERATED_GEOMETRY_TEST_MODEL'
        footprint = boxes(map_to_base(path['points_xyz'], pose),
                          np.asarray(path['headings_rad'])-pose[2], self.design['vehicle'], 0.)
        phases = {p['name']: footprint[p['start_index']:p['end_index']+1] for p in path['phases']}
        report['comparison_start_monotonic_s'] = time.monotonic()
        comparison_started = time.perf_counter()
        deadline = comparison_started + .15
        cells = np.asarray(spatial['occupied_voxels'], dtype=int).reshape(-1, 3)
        try:
            report['test_model_voxel_intersections'] = {
                phase: cells[intersect_voxels(cells, spatial['voxel_size_m'], footprints, deadline)].tolist()
                for phase, footprints in phases.items()}
        except TimeoutError:
            report['reason'].append('TEST_MODEL_SPATIAL_COMPARISON_TIMEOUT')
        report['comparison_done_monotonic_s'] = time.monotonic()
        report['test_model_comparison_ms'] = (time.perf_counter()-comparison_started)*1000
        request = dict(scope='REAL_RECORD', qualification_path=self.parameter('qualification_file'),
                       clock_id=self.parameter('clock_id'), map_hash=spatial['map_hash'],
                       path_stamp_s=created, start_stamp_s=now,
                       receive_age_s=time.monotonic()-report['inputs']['lidar']['receipt_monotonic_s'])
        checked = self.validator.evaluate(path, data['lidar'], request, now)
        # Forward the existing validator's result, including UNKNOWN. A
        # generated/empty-intersection path alone must never assert clearance.
        report.update(collision_status=checked['collision_status'],
            observation_coverage=checked['observation_coverage'],
            last_validation_stamp_s=source_stamp)
        report['reason'].extend(checked['reason'])
        report['validation_elapsed_s'] = checked['elapsed_s']
        report['reason'].append('SIMULATOR_ASSISTED_GEOMETRY_ONLY')
        return report


    def inspect_spatial(self, data, pose, now, report):
        packet, lane = data['lidar'], data['lane']
        # Selected synchronized packet only; partial sizes never qualify full extents.
        report['overtake_tracks'] = (packet.get('tracks', [])
            if packet.get('tf_status') == 'EXACT_STAMP' and packet.get('frame_id') == 'map'
            and packet.get('stamp_s') == packet.get('spatial_occupancy', packet).get('stamp_s') else [])
        spatial = packet['spatial_occupancy']
        current = lane.get('current_link_id')
        source_stamp = spatial['stamp_s']
        map_ids = (self.identity['digest'], self.identity['files']['link_set.json'])
        if (spatial.get('map_hash') not in map_ids
                or any(data[key].header.frame_id != 'map' for key in ('global', 'local'))
                or not np.allclose(spatial.get('ego_map', [math.inf]*3), pose, atol=.05, rtol=0)):
            report['reason'].append('SPATIAL_MAP_OR_POSE_CONTEXT_MISMATCH')
            return None
        local_points = xyz(data['local'])
        global_points = xyz(data['global'])
        if len(local_points) < 2 or len(global_points) < 2:
            report['reason'].append('GLOBAL_OR_LOCAL_PATH_EMPTY')
            return None
        if getattr(self,'use_planning_reference_context',False):
            reference,comparison=reconstruct_reference(global_points,local_points,stamp(data['local']),tuple(self.reference_contexts))
            report['local_reference_comparison']=comparison
            if reference is None:
                report['reason'].append(comparison['reason']);return None
        else:
            reference=self.projector.extract(global_points,*pose[:2],
                horizon_m=self.parameter('local_horizon_m'),resample_spacing_m=self.parameter('local_spacing_m'))
            comparison=reference_comparison(local_points,reference['points'] if reference else [])
            comparison.update(reference_pose_map=pose,global_path_hash=path_hash(global_points),global_stamp_s=stamp(data['global']))
            report['local_reference_comparison']=comparison
            if not comparison['matched']:
                report['reason'].append('LOCAL_PATH_GLOBAL_REFERENCE_MISMATCH');return None
        report['planning_reference_progress']=dict(reference)
        if getattr(self,'use_planning_reference_context',False):
            reference=scan_reference(global_points,pose,reference,
                horizon_m=self.parameter('local_horizon_m'),spacing_m=self.parameter('local_spacing_m'))
            if reference is None or reference['nearest_distance_m']>.5:
                report['reason'].append('SHADOW_SCAN_REFERENCE_INVALID');return None
            report['candidate_scan_progress_arc_m']=reference['progress_arc_m']
        report['global_route_identity_matches'] = self.route.get('points') == global_points
        recovered = self.route_reconstructor.recover(global_points)
        report['route_reconstruction'] = recovered
        report['global_points_xyz'] = global_points
        owner=None
        if recovered['status'] == 'EXACT_UNIQUE':
            owner, reason = self.analyzer._route_owner(
                dict(points=global_points, link_ids=recovered['link_ids']), reference)
            report['route_progress'] = dict(link_id=owner[0] if owner else None,
                link_index=owner[1] if owner else None, station_m=reference['progress_arc_m'],
                reason=reason)
        qualification, _ = load_simple_evidence(self.parameter('qualification_file'))
        vehicle = qualification.get('actual_vehicle', {})
        body = None
        if (vehicle and not runtime_evidence_errors(qualification, now)
                and packet.get('simple_qualification_sha256') == qualification.get('sha256')):
            body = {side+'_m': vehicle[side+'_extent_m'] for side in ('front', 'rear', 'left', 'right')}
            radius = math.hypot(max(body['front_m'], body['rear_m']), max(body['left_m'], body['right_m']))
            body['inflation_m'] = (qualification['range_error_bound_m']
                + qualification['localization_xy_error_bound_m']
                + radius*qualification['localization_yaw_error_bound_rad'])
        report['current_path_occupancy'] = inspect_current_path(spatial, local_points, pose, now, body)
        report['spatial_context_aligned'] = report['current_path_occupancy']['centerline_status'] != 'UNKNOWN'
        # Independent current-path snapshot; no lane-change permission or
        # adjacent-lane evidence is needed to inspect the operational lane.
        # Trial geometry may detect risk, but cannot qualify clearance.
        trial_body = body or self.design.get('vehicle')
        if trial_body:
            matrix = np.asarray(packet.get('matrix_base_from_lidar', []), dtype=float)
            qualified = bool(body and qualification
                and packet.get('stamp_s') == source_stamp
                and packet.get('tf_status') == 'EXACT_STAMP'
                and packet.get('lidar_frame') == qualification.get('lidar_frame')
                and matrix.shape == (4, 4)
                and np.allclose(matrix, qualification['base_from_lidar'], atol=.001))
            observation = dict(spatial,
                qualification_sha256=packet.get('simple_qualification_sha256'),
                coverage_verified=(packet.get('simple_verified') is True
                    and not packet.get('simple_rejection_reasons')),
                observed_cells_base=packet.get('simple_observed_cells_base'),
                observed_cell_size_m=packet.get('observed_cell_size_m'),
                ground_plane=packet.get('ground_plane'))
            normal = evaluate_driving_path(observation, local_points, pose, now,
                body=trial_body, aligned=report['spatial_context_aligned'],
                receive_age_s=time.monotonic()-report['inputs']['lidar']['receipt_monotonic_s'],
                speed_mps=report['ego_speed_kmh']/3.6,
                qualification=qualification if qualified else None, sensor_view=in_sensor_view,
                coverage_mode=self.parameter('driving_coverage_mode'),
                command_speed_bound_mps=(report.get('speed_limits', {}).get('max_drive_speed_kmh')/3.6
                    if type(report.get('speed_limits', {}).get('max_drive_speed_kmh')) in (float, int)
                    else None))
            normal.update(local_path_hash=path_hash(local_points),
                route_id=path_hash(global_points), raw_payload_sha256=spatial.get('raw_payload_sha256'))
            normal['stopping_assessment'] = assess_stopping(normal, report['ego_speed_kmh']/3.6,
                self.design.get('braking_trial'))
            report['driving_path_safety'] = normal
        else:
            report['driving_path_safety'] = dict(status='PATH_UNKNOWN',
                reason=['TRIAL_AND_MEASURED_BODY_UNAVAILABLE'], clearance_qualified=False)
        report['vehicle_extents_status'] = 'VERIFIED' if body else 'UNVERIFIED'
        report['local_points_xyz'] = local_points
        report['global_path_point_count'] = len(global_points)
        report['spatial_occupied_voxels'] = spatial['occupied_voxels']
        lane_aligned = (lane.get('frame_id') == 'map' and lane.get('map_match_status') == 'MATCHED'
                        and lane.get('fresh') and abs((lane.get('pose_stamp_ns') or 0)*1e-9-source_stamp) <= .1)
        report['operating_lane_reason'] = lane.get('reason')
        geometry = self.analyzer.geometry
        if not lane_aligned:
            matcher = self.analyzer.matcher
            matcher.previous_link_id = None
            match = matcher.match(*pose[:2], math.degrees(pose[2]))
            report['diagnostic_map_match'] = match
            current = match['link_id'] if match else None
        if current in geometry.curves:
            link_projection = geometry.project(current, pose[:2])
            link_length = float(geometry.curves[current][1][-1])
            report['diagnostic_link_progress'] = dict(station_m=link_projection['station'],
                distance_m=link_projection['distance'],
                heading_error_deg=math.degrees(math.atan2(
                    math.sin(math.radians(link_projection['heading'])-pose[2]),
                    math.cos(math.radians(link_projection['heading'])-pose[2]))),
                length_m=link_length, distance_to_end_m=link_length-link_projection['station'])
            report['mgeo_geometric_search'] = geometry.local(current, pose[:2])
            report['mgeo_geometric_search']['current_link_confirmed'] = bool(lane_aligned)
            neighbors = report['mgeo_geometric_search']['geometric_candidate_ids']
            report['mgeo_candidate_points'] = {key: geometry.links[key]['points'] for key in neighbors}
            if recovered['status'] == 'EXACT_UNIQUE' and owner and owner[0] == current:
                route = dict(points=global_points, link_ids=recovered['link_ids'])

                def find_corridors():
                    corridors = {}
                    for side in ('left', 'right'):
                        seed = geometry.links[current].get(side+'_lane_change_dst_link_idx')
                        if seed in geometry.curves:
                            _, corridors[side] = explore(self.analyzer, route, reference, side, seed)
                    return corridors

                if getattr(self, 'shadow', None):
                    key = (global_points, recovered['link_ids'], owner,
                           round(reference['progress_arc_m'], 3))
                    corridors, _, hit = self.corridor_cache.get(key, source_stamp, find_corridors)
                    report['corridor_cache_hit'] = hit
                else:
                    corridors = find_corridors()
                report['continuous_corridors'] = corridors

        if not lane_aligned:
            report['reason'].append('CURRENT_LANE_MATCH_UNVERIFIED')
        return body


def main():
    rclpy.init()
    node = AvoidanceDiagnostics()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.pool.shutdown(wait=True, cancel_futures=True)
        node.geometry_pool.shutdown(wait=True, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
