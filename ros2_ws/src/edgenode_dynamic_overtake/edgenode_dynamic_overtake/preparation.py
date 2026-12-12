"""Non-executable geometry proposals in a separate process.

Only immutable map proofs are returned. Motion permission requires all current
sensor, body, PP and timed traffic checks in the owner, after worker completion.
"""
from types import SimpleNamespace
import math
import os
import time
from copy import copy

_PROTOTYPE=None

def initialize_maneuver_worker(cpu_affinity=(),prototype=None):
    """Pin ENTRY/RETURN/proposal work on its independent bounded queue."""
    global _PROTOTYPE
    if cpu_affinity:
        os.sched_setaffinity(0,set(cpu_affinity))
    from .completed_provenance_cache import install_completed_planning_provenance_cache
    install_completed_planning_provenance_cache()
    if prototype is not None:_PROTOTYPE=prototype

def initialize(prototype, cpu_affinity=(), static_history_support_wkb=None):
    global _PROTOTYPE
    if cpu_affinity:
        os.sched_setaffinity(0,set(cpu_affinity))
    if static_history_support_wkb is not None:
        from .scene_memory import _initialize_static_history_worker
        _initialize_static_history_worker(static_history_support_wkb)
    # The proposal worker uses spawn, so it does not inherit the owner
    # process's patched module globals.  Freeze completed A/B provenance once
    # in this D worker as well; no completed source package is modified.
    from .completed_provenance_cache import install_completed_planning_provenance_cache
    install_completed_planning_provenance_cache()
    _PROTOTYPE=prototype

def prepare_current(snapshot,config,static_records,reference,groups,pose,lead,value,kwargs,generation):
    if _PROTOTYPE is None:raise RuntimeError("D immutable map worker is not initialized")
    probe=copy(_PROTOTYPE);probe._lane_snapshot=snapshot;probe.config=config
    # The process prototype is created before the first planning cycle and
    # therefore carries the legacy 20 m default.  Use the current owner's
    # control window for both worker PP proof and the path later published by
    # the owner.  This is geometry validation only and grants no permission.
    control_horizon_m=kwargs.get('control_horizon_m',
        getattr(_PROTOTYPE,'_control_horizon_m',None))
    if (isinstance(control_horizon_m,bool) or
            not isinstance(control_horizon_m,(int,float)) or
            not math.isfinite(control_horizon_m) or control_horizon_m<=0.):
        raise ValueError('D_INVALID_PREPARATION_CONTROL_HORIZON')
    probe._control_horizon_m=float(control_horizon_m)
    return prepare(probe,static_records,reference,groups,pose,lead,value,kwargs,generation)


def filter_mapped_snapshot(value,require_historical_runs=False):
    """Classify C3 traffic off the Planning owner; grant no motion itself."""
    if _PROTOTYPE is None:raise RuntimeError("D immutable map worker is not initialized")
    classifier=_PROTOTYPE._mapped_physical_classifier()
    filtered=classifier.filter_snapshot(value,
        require_historical_runs=bool(require_historical_runs))
    return filtered,dict(getattr(classifier,'timing_ms',{}))


def _build_live_path_obstacle_certificate(probe,points):
    """Build conservative body/axle query envelopes for one frozen path."""
    from shapely.geometry import LineString,Polygon
    from shapely.ops import unary_union
    from edgenode_planning.lattice_path import poses
    chord_scale=1./math.cos(math.pi/64.)
    body=[];axle=[];path_poses=poses(points)
    for first,second in zip(path_poses,path_poses[1:]):
        swept,_,_,sagitta=probe._fixed_body_geometry(first,second)
        body.append(Polygon(swept).buffer(
            (probe.config.obstacle_margin_m+1e-9)*chord_scale))
        center=LineString((first[:2],second[:2]))
        # Existing axle geometry expands the chord by a square of half-width
        # ``sagitta``. Its farthest corner is sqrt(2)*sagitta from the chord.
        axle.append(center.buffer((math.sqrt(2.)*sagitta+
            probe.config.reference_clearance_m+1e-9)*chord_scale))
    if not body or not axle:raise ValueError('empty live path certificate')
    body_union=unary_union(body);axle_union=unary_union(axle)
    if (body_union.is_empty or axle_union.is_empty or
            not body_union.is_valid or not axle_union.is_valid):
        raise ValueError('invalid live path certificate')
    return bytes(body_union.wkb),bytes(axle_union.wkb)


def _live_path_obstacles_clear(certificate,obstacles):
    """Use only a negative conservative-envelope result as free-space proof."""
    from shapely.geometry import Polygon
    from shapely.prepared import prep
    from shapely.wkb import loads
    if (not isinstance(certificate,(tuple,list)) or len(certificate)!=2 or
            any(type(value)is not bytes for value in certificate)):
        return None
    try:
        body=loads(certificate[0]);axle=loads(certificate[1])
        if (body.is_empty or axle.is_empty or not body.is_valid or
                not axle.is_valid):return None
        body_prepared=prep(body);axle_prepared=prep(axle)
        for points in obstacles:
            obstacle=Polygon(points)
            if (obstacle.is_empty or not obstacle.is_valid):return None
            if (body_prepared.intersects(obstacle) or
                    axle_prepared.intersects(obstacle)):
                return False
        return True
    except Exception:
        return None


def validate_live_current(points,sections,pose,obstacles,rollout_obstacles,
        speed_kmh,actual_curvature,*,control_horizon_m,
        owner_regenerated=False,handoff=None,
        path_corridor_wkb=None,path_obstacle_certificate_wkb=None):
    """Run current-source maneuver checks beside the owner NORMAL guard.

    The proposal process owns an immutable copy of the same map, body,
    controller and configuration as the serialized Planning owner.  This
    function does not prepare or publish a command: it repeats the existing
    path/body, primitive and PP rollout predicates for the exact
    current-source payload supplied by the owner.  The owner still runs
    stateful NORMAL safety and timed traffic, checks source age, performs the
    final physical rear sweep and commits the exact proved rear epoch before
    ENTRY.
    """
    if _PROTOTYPE is None:
        raise RuntimeError("D immutable map worker is not initialized")
    began=time.perf_counter();mark=began
    probe=copy(_PROTOTYPE)
    probe.dynamic_debug={}
    probe._proposal_executor=None;probe._proposal_future=None
    probe._proposal_refresh_future=None
    probe.dynamic=None
    probe.selected=SimpleNamespace(complete_return=True)
    probe._road_area=getattr(probe.network,'road_corridor',None)
    probe._boundary_check_mode='avoidance'
    probe._observation_curvature_limit=None
    probe._min_clearance=math.inf
    probe._control_horizon_m=float(control_horizon_m)
    probe._install_path_corridor(points,path_corridor_wkb)
    timing={}
    certificate_clear=(
        _live_path_obstacles_clear(path_obstacle_certificate_wkb,obstacles)
        if path_corridor_wkb is not None else None)
    if certificate_clear is True:
        # ``path_corridor_wkb`` is an earlier exact immutable-map proof for
        # this same frozen point tuple; the paired conservative envelopes
        # prove that no current obstacle can reach either unchanged distance
        # floor. A possible hit always falls back to the original exact sweep.
        reason='';path_certificate_used=True
    else:
        reason=probe._path_safety(points,obstacles,float(speed_kmh),
            native_reference=True)
        path_certificate_used=False
    if not reason and owner_regenerated:
        for name in ('approach','entry','back'):
            reason=probe._path_safety(
                sections[name],(),float(speed_kmh),geometry_check=False)
            if reason:
                probe.dynamic_debug['owner_regenerated_rejected_primitive']=name
                break
    path_proven=not reason
    timing['path_ms']=(time.perf_counter()-mark)*1000.;mark=time.perf_counter()
    if not reason:
        reason=probe._dynamic_rollout(points,pose,float(speed_kmh),
            float(actual_curvature),rollout_obstacles)
    if not reason and handoff is not None:
        handoff_pose,handoff_curvature=handoff
        reason=probe._dynamic_rollout(points,handoff_pose,float(speed_kmh),
            float(handoff_curvature),rollout_obstacles)
        probe.dynamic_debug['owner_regenerated_handoff_rollout']=dict(
            ready=not reason,reason=reason)
    timing['rollout_ms']=(time.perf_counter()-mark)*1000.
    timing['total_ms']=(time.perf_counter()-began)*1000.
    corridor=getattr(probe,'_d_path_corridor',None)
    corridor_wkb=(bytes(corridor.geometry.wkb)
        if path_proven and corridor is not None and
        getattr(corridor,'points',None) is points
        else None)
    obstacle_certificate=(path_obstacle_certificate_wkb
        if path_certificate_used else
        (_build_live_path_obstacle_certificate(probe,points)
         if path_proven else None))
    return dict(reason=reason,timing=timing,
        path_proven=path_proven,
        path_obstacle_certificate_used=path_certificate_used,
        path_obstacle_certificate_wkb=obstacle_certificate,
        minimum_clearance_m=probe._min_clearance,
        boundary_check_mode=getattr(probe,'_boundary_check_mode',None),
        boundary_contact_reason=getattr(
            probe,'_boundary_contact_reason',None),
        collision_context=dict(getattr(probe,'_collision_context',{})),
        dynamic_debug=dict(probe.dynamic_debug),
        path_corridor_wkb=corridor_wkb,
        source_clocks_renewed=False,motion_permission=False)


def regenerate_phase_f_current(pair,prepared_source_ns,pose,lead_track,
        tracker_session_id,source_stamp_ns,actual_curvature,speed_kmh,
        command_ready_compaction=False):
    """Build one non-executable current-pose F path off the ROS owner."""
    if _PROTOTYPE is None:
        raise RuntimeError("D immutable map worker is not initialized")
    probe=copy(_PROTOTYPE);probe.dynamic_debug={}
    proposal=dict(pair=pair,prepared_source_ns=prepared_source_ns,
        command_ready_compaction=command_ready_compaction)
    lead=dict(track=dict(lead_track))
    value=dict(tracker_session_id=tracker_session_id,
        source_stamp_ns=source_stamp_ns)
    kwargs=dict(actual_curvature=float(actual_curvature),
        speed_kmh=float(speed_kmh))
    current=probe._regenerate_phase_f_owner_plan(
        proposal,pose,lead,value,kwargs)
    return current,dict(probe.dynamic_debug)

def prepare(probe,static_records,reference,groups,pose,lead,value,kwargs,generation):
    probe._proposal_executor=None;probe._proposal_future=None;probe.dynamic=None;probe.dynamic_debug={}
    probe._lane_bank=None;probe._preview_executor=None;probe._preview_future=None
    probe.normal_guard=SimpleNamespace(occupancy=SimpleNamespace(static=SimpleNamespace(tracks=static_records)))
    accepted=probe._build_entry(reference,groups,pose,lead,value,kwargs,geometry_only=True)
    # Strip map objects from cache keys. The owner accepts these exact sweep
    # certificates only if its original map/body/config identity is unchanged.
    map_proofs=[(first,second,result) for (context,first,second),result in probe._map_sweep_cache.items()]
    snapshot=getattr(probe,'_lane_snapshot',None)
    lane_options=[dict(lane=option.lane_id,hops=option.hops,
        pair=option.pair is not None,exit_reason=option.exit_reason)
        for option in getattr(snapshot,'options',())]
    corridor=getattr(probe,'_d_path_corridor',None)
    corridor_wkb=(bytes(corridor.geometry.wkb)
        if accepted and corridor is not None and
        getattr(corridor,'points',None) is
        getattr(probe.dynamic,'get',lambda key:None)('points') else None)
    return dict(executable=False,accepted_geometry=accepted,dynamic=probe.dynamic,pair=probe.pair,selected=probe.selected,
        map_proofs=map_proofs,fixed_sweeps=list(probe._fixed_sweep_cache.items()),config=probe.config,body=probe.body,
        path_corridor_wkb=corridor_wkb,
        checks=getattr(probe,'_last_geometry_checks',
            probe.dynamic_debug.get('candidates',[])),lane_options=lane_options,
        # The worker-built path is immutable, non-executable geometry. Keep
        # its exact map/corridor certificate for the first owner admission.
        # Independent preparation may take several seconds while NORMAL keeps
        # following the lead. Rebuild its pose-relative trajectory exactly
        # once, after the current parallel reservation has passed, when the
        # serialized owner adopts the immutable map-proved lane pair. Later
        # source-only retries freeze that owner path and never shift HOLD or
        # RETURN again. This grants no permission: all current rear, body,
        # map, controller and timed-traffic gates still run below the owner.
        regenerate_from_current_owner=bool(accepted and getattr(
            probe,'mixed_traffic_normal_enabled',False)),
        prepared_path_owner_adoptable=bool(accepted),
        parallel_clearance_deferred_to_owner=bool(accepted and getattr(probe,'independent_warmup_geometry',False)),
        generation=generation,current_link=kwargs.get('current_link_id'),
        tracker_session=value['tracker_session_id'],lead_id=lead['track']['id'],prepared_source_ns=value['source_stamp_ns'],finished_ns=time.time_ns())
