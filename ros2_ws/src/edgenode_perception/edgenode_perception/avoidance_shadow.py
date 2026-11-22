"""Translate synchronized runtime diagnostics into read-only speed arbitration."""
from dataclasses import dataclass
from math import dist
from time import perf_counter

from edgenode_planning.avoidance_decision import evaluate_avoidance, finite
from edgenode_planning.avoidance_speed_arbitration import AvoidanceSpeedArbitrator
from edgenode_planning.stopped_overtake import StoppedOvertakeSupervisor
from edgenode_planning.apf_path_selection import path_hash


class AvoidanceShadow:
    def __init__(self, overtake_config=None):
        self.arbitrator = AvoidanceSpeedArbitrator()
        self.stopped_overtake = StoppedOvertakeSupervisor(overtake_config)

    def evaluate(self, now, report, speed, target, route_id):
        started = perf_counter()
        inputs = report.get('inputs', {})
        scan = inputs.get('lidar', {}).get('stamp_s')
        speed_stamp = inputs.get('speed', {}).get('stamp_s')
        context = (route_id, scan) if route_id and finite(scan) else None
        deadline = scan + .5 if finite(scan) and scan > 0 else None
        tf = report.get('tf', [])
        tf_valid = finite(scan) and len(tf) == 2 and all(
            entry['requested_stamp_s'] == scan for entry in tf)
        aligned = report.get('spatial_context_aligned') is True
        target_value, received = target
        target_valid = (
            finite(received) and finite(speed_stamp) and abs(received - speed_stamp) <= .1
            and finite(target_value) and finite(speed.get('target_speed_kmh'))
            and abs(target_value - speed['target_speed_kmh']) <= 1e-4)
        planning = dict(context_id=route_id, route_id=route_id, stamp_s=speed_stamp if target_valid else None,
                        valid_until_s=speed_stamp + .5 if target_valid else None,
                        target_speed_kmh=target_value, global_path_valid=aligned,
                        local_path_valid=aligned, localization_valid=bool(report.get('localization')))
        occupancy = report.get('current_path_occupancy', {})
        hit = 'OBSERVED_OCCUPANCY_INTERSECTION'
        # Centerline returns are positive risk evidence. A zero count has no
        # visibility or occlusion guarantee, so this adapter cannot assert ABSENT.
        obstacle_status = ('PRESENT' if occupancy.get('intersection_status') == hit else
                           'POSSIBLE' if occupancy.get('centerline_status') == hit else 'UNKNOWN')
        obstacle = dict(route_id=route_id, context_id=context, stamp_s=scan,
                        valid_until_s=deadline, tf_valid=tf_valid, sensor_valid=aligned,
                        status=obstacle_status, verified=obstacle_status == 'PRESENT')
        policy = evaluate_avoidance(now=now, context_id=context,
                                    current_speed_kmh=report.get('ego_speed_kmh'),
                                    obstacle=obstacle, candidates=[])
        overtake_policy = dict(policy)
        normal = report.get('driving_path_safety', {})
        normal_current = (aligned and tf_valid and normal.get('stamp_s') == scan
            and finite(scan) and finite(normal.get('valid_until_s'))
            and 0 < scan <= now <= normal['valid_until_s'] <= scan+.5
            and normal.get('route_id') == route_id
            and bool(report.get('local_points_xyz'))
            and normal.get('local_path_hash') == path_hash(report['local_points_xyz'])
            and bool(normal.get('raw_payload_sha256'))
            and normal['raw_payload_sha256'] == report.get('spatial_occupancy', {}).get('raw_payload_sha256'))
        normal_status = 'PATH_UNKNOWN'
        if normal_current and normal.get('status') == 'PATH_BLOCKED':
            # Trial full-body intersections are positive risk, not a verified
            # physical collision. In particular they never authorize overtaking.
            obstacle.update(status='POSSIBLE', verified=False)
            normal_status = 'PATH_BLOCKED'
        elif (normal_current and normal.get('status') == 'PATH_CLEAR'
                and normal.get('clearance_qualified') is True
                and (normal.get('coverage_status') == 'FULL_PATH_OBSERVED'
                     or (normal.get('coverage_status') == 'STOPPING_CORRIDOR_OBSERVED'
                         and normal.get('coverage_mode') == 'STOPPING_CORRIDOR'
                         and finite(normal.get('qualified_speed_bound_mps'))
                         and normal['qualified_speed_bound_mps'] > 0))
                and occupancy.get('intersection_status') != hit
                and occupancy.get('centerline_status') != hit):
            obstacle.update(status='ABSENT', verified=True, coverage_verified=True)
            if normal.get('coverage_mode') == 'STOPPING_CORRIDOR':
                obstacle.update(coverage_mode='STOPPING_CORRIDOR',
                    qualified_speed_bound_kmh=normal['qualified_speed_bound_mps']*3.6)
            normal_status = 'PATH_CLEAR'
        policy = evaluate_avoidance(now=now, context_id=context,
            current_speed_kmh=report.get('ego_speed_kmh'), obstacle=obstacle, candidates=[])
        obstacle['normal_path_status'] = normal_status
        policy['scope'] = 'CURRENT_OPERATIONAL_PATH_ONLY_NOT_OVERTAKE_APPROVAL'
        policy.update(route_id=route_id, context_id=context, stamp_s=now, valid_until_s=deadline)
        result = self.arbitrator.evaluate(now=now, planning=planning, obstacle=obstacle, policy=policy)
        result['control_evidence'] = dict(planning=planning, obstacle=obstacle, policy=policy)
        result.update(driving_path_safety=normal or dict(status='PATH_UNKNOWN', reason=['NOT_EVALUATED']),
            overtake_policy=overtake_policy, normal_path_evidence_current=bool(normal_current),
            normal_path_status=normal_status)
        result.update(decision_stamp_s=now, target_receipt_stamp_s=received,
                      target_stamp_basis='STAMPED_CORNER_PROFILE_CORROBORATED_BY_FLOAT32_RECEIPT',
                      obstacle_status=obstacle['status'], policy=policy, source=report,
                      source_to_decision_ms=(now-scan)*1000 if finite(scan) and scan > 0 else None,
                      shadow_elapsed_ms=(perf_counter()-started)*1000)
        # Independent diagnostic state: it cannot override the existing arbiter.
        if not hasattr(self, 'stopped_overtake'):
            self.stopped_overtake = StoppedOvertakeSupervisor()
        result['stopped_overtake'] = evaluate_stopped_overtake(
            self.stopped_overtake, now, report, route_id, obstacle_status,
            bool(aligned and tf_valid))
        return result


def evaluate_stopped_overtake(supervisor, now, report, route_id, obstacle_status, aligned):
    scan = report.get('inputs', {}).get('lidar', {}).get('stamp_s')
    progress = report.get('route_progress', {})
    context = (route_id, progress.get('link_index'), progress.get('link_id')) if route_id else None
    # A projection match candidate or nearest NPC track is not a verified ID.
    tracks = [t for t in report.get('overtake_tracks', [])
              if t.get('forward_vehicle_identity_verified') is True
              and finite(t.get('age_s')) and 0 <= t['age_s'] <= .25]
    track = tracks[0] if len(tracks) == 1 else {}
    speed = report.get('ego_speed_kmh')
    evidence = dict(stamp_s=scan, context_id=context, inputs_valid=(aligned
            and progress.get('link_index') is not None and bool(progress.get('link_id'))),
        obstacle_status=obstacle_status, ego_speed_mps=speed/3.6 if finite(speed) else None,
        ego_pose_valid=bool(report.get('localization')),
        track_id=track.get('id'), track_visible=track.get('visible') is True,
        vehicle_candidate=track.get('vehicle_candidate') is True,
        identity_verified=track.get('forward_vehicle_identity_verified') is True,
        velocity_valid=track.get('velocity_valid') is True,
        measurement_uncertainty_valid=track.get('measurement_uncertainty_valid') is True,
        speed_upper_mps=track.get('motion_candidate', {}).get('speed_upper_mps'),
        # Adapter has no validated free-space/occlusion evidence to release a stop.
        clear_observation_verified=False)
    candidate = None
    if report.get('path_generation_status'):
        candidate = dict(context_id=context, track_id=track.get('id'), stamp_s=scan,
            start_pose_matches=report.get('stopped_preview_start_matches') is True,
            start_from_rest=report.get('stopped_preview_start_matches') is True,
            generation_status=report['path_generation_status'],
            geometry_status=report.get('candidate_geometry_status'),
            collision_status=report.get('collision_status'),
            lane_change_permission=report.get('lane_change_permission'),
            observed_intersection=any(bool(cells) for cells in
                report.get('test_model_voxel_intersections', {}).values()),
            reason=report.get('generation_reason'))
    result = supervisor.evaluate(now=now, evidence=evidence, candidate=candidate)
    result.update(qualified_forward_identity_count=len(tracks),
                  simulator_telemetry_scope='GROUND_TRUTH_REFERENCE_ONLY',
                  restart_time_plan_status='UNKNOWN', stop_position_status='UNKNOWN',
                  existing_preview_scope='EXPLORATORY_GEOMETRY_NOT_STATIONARY_CONFIRMATION')
    return result


def diagnostic_link(lane, report, scan, *, planning_reference_verified=False):
    """Allow a branch/merge preview only for the observed route occurrence."""
    match = report.get('diagnostic_map_match') or {}
    progress = report.get('route_progress') or {}
    link = lane.get('raw_matched_link_id')
    reasons=('NEAR_MERGE_OR_BRANCH','NEAR_LINK_ENDPOINT_OR_JUNCTION')
    # Exact published-reference reconstruction permits diagnostic geometry only.
    # It never confirms the operational lane or lane-change permission.
    if planning_reference_verified:
        reasons += ('LOCAL_PATH_POSITION_DISAGREES_WITH_MATCH',)
    if (not match and planning_reference_verified and lane.get('map_match_status')=='MATCHED'
            and lane.get('current_link_id')==link):
        # inspect_spatial has independently projected the scan pose onto this
        # link. A healthy MATCHED lane does not need a fallback map_match call.
        projection=report.get('diagnostic_link_progress') or {}
        if finite(projection.get('distance_m')) and finite(projection.get('heading_error_deg')):
            match=dict(link_id=link,distance=projection['distance_m'],heading_diff=projection['heading_error_deg'])
    eligible=(lane.get('reason') in reasons or (planning_reference_verified
        and lane.get('map_match_status')=='MATCHED' and lane.get('current_link_id')==link))
    if (eligible and lane.get('frame_id') == 'map'
            and lane.get('fresh') is True and abs((lane.get('pose_stamp_ns') or 0)*1e-9-scan) <= .1
            and link and link == match.get('link_id') == progress.get('link_id')
            and progress.get('link_index') is not None
            and match['distance'] <= 1.25 and abs(match['heading_diff']) <= 20.):
        return link
    return None


def candidate_connection_diagnostics(report, *, enabled, npc_preview, partial_preview):
    """Read-only generation/transport summary; never supplies execution proofs."""
    points=report.get('candidate_points_xyz') or []
    pose=report.get('ego_map');phases=report.get('candidate_phases') or []
    phase_names={p.get('name') for p in phases if isinstance(p,dict)}
    current=report.get('current_link_id') or report.get('diagnostic_current_link_id')
    if points:stage='CANDIDATE_GENERATED'
    elif report.get('path_generation_status')=='PROCESSING_PENDING':stage='GENERATOR_PENDING'
    elif report.get('path_generation_status'):stage='GENERATOR_REJECTED'
    else:stage='GENERATOR_NOT_REACHED'
    try:start_error=dist(points[0][:2],pose[:2]) if points and pose else None
    except (TypeError,ValueError,IndexError):start_error=None
    return dict(stage=stage,enabled=enabled,npc_preview_enabled=npc_preview,
        partial_preview_enabled=partial_preview,current_link_id=current,
        diagnostic_link_id=(report.get('diagnostic_map_match') or {}).get('link_id'),
        route_link_id=(report.get('route_progress') or {}).get('link_id'),
        left_candidate=(report.get('adjacent_candidates') or {}).get('left'),
        left_corridor=(report.get('continuous_corridors') or {}).get('left'),
        point_count=len(points),candidate_path_hash=path_hash(points) if points else None,
        route_id=path_hash(report['global_points_xyz']) if report.get('global_points_xyz') else None,
        start_position_error_m=start_error,phases=sorted(phase_names),
        entry_pass_return_present={'ENTRY','PASS','RETURN'}<=phase_names,
        geometry_submissions=report.get('geometry_submissions'),
        stopped_start_matches=report.get('stopped_preview_start_matches'),
        candidate_link_id=report.get('candidate_link_id'),
        generation_status=report.get('path_generation_status'),
        generation_reason=report.get('generation_reason'),blocking_reasons=list(report.get('reason') or []),
        execution_authorized=False)


class PreviewWork:
    """One running geometry request. Only the current context can use its result."""

    def __init__(self, executor):
        self.executor = executor
        self.pending = None
        self.cached = None
        self.submissions = 0
        self.coalesced = 0

    @staticmethod
    def matches(previous, current):
        if previous == current:
            return True
        if not isinstance(previous, PreviewContext) or not isinstance(current, PreviewContext):
            return False
        return previous.same_stationary_geometry(current)

    def poll(self, key, stamp, generate):
        if self.pending is not None:
            old_key, source_stamp, future = self.pending
            if future.done():
                self.pending = None
                path, timing = future.result()
                if self.matches(old_key, key) and 0 <= stamp-source_stamp <= 5.:
                    self.cached = (old_key, source_stamp, path, timing)
            elif self.matches(old_key, key):
                self.coalesced += 1
            elif future.cancel():
                self.pending = None
            else:
                self.pending = (None, source_stamp, future)
        if self.cached is not None:
            old_key, source_stamp, path, timing = self.cached
            stationary_geometry = (isinstance(key, PreviewContext) and isinstance(old_key, PreviewContext)
                                   and old_key.same_stationary_geometry(key) and bool(path['points_xyz']))
            if self.matches(old_key, key) and stamp >= source_stamp and (stationary_geometry or stamp-source_stamp <= 5.):
                return path, source_stamp, timing
            self.cached = None
        if self.pending is None:
            self.submissions += 1
            submitted = perf_counter()
            self.pending = (key, stamp, self.executor.submit(self.measure, generate, submitted))
        return None, None, None

    @staticmethod
    def measure(generate, submitted):
        from time import thread_time

        started, cpu = perf_counter(), thread_time()
        path = generate()
        return path, dict(queue_s=started-submitted, start_monotonic_s=started,
                          done_monotonic_s=perf_counter(), wall_s=perf_counter()-started,
                          thread_cpu_s=thread_time()-cpu)


@dataclass(frozen=True)
class PreviewContext:
    identity: str
    pose: tuple
    station: float
    stationary: bool
    obstacle: tuple = ()

    def same_stationary_geometry(self, other):
        return (self.stationary and other.stationary and self.identity == other.identity
                and len(self.obstacle) == len(other.obstacle)
                and all(abs(a-b) <= .001 for a, b in zip(self.obstacle, other.obstacle))
                and dist(self.pose[:2], other.pose[:2]) <= .001
                and abs(self.pose[2]-other.pose[2]) <= .001
                and abs(self.station-other.station) <= .001)
