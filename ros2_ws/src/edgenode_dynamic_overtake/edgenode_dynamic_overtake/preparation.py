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

def initialize_maneuver_worker(cpu_affinity=()):
    """Pin ENTRY/RETURN work without sharing the dynamic proposal queue."""
    if cpu_affinity:
        os.sched_setaffinity(0,set(cpu_affinity))
    from .completed_provenance_cache import install_completed_planning_provenance_cache
    install_completed_planning_provenance_cache()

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
    return dict(executable=False,accepted_geometry=accepted,dynamic=probe.dynamic,pair=probe.pair,selected=probe.selected,
        map_proofs=map_proofs,fixed_sweeps=list(probe._fixed_sweep_cache.items()),config=probe.config,body=probe.body,
        checks=getattr(probe,'_last_geometry_checks',
            probe.dynamic_debug.get('candidates',[])),lane_options=lane_options,
        parallel_clearance_deferred_to_owner=bool(accepted and getattr(probe,'independent_warmup_geometry',False)),
        generation=generation,current_link=kwargs.get('current_link_id'),
        tracker_session=value['tracker_session_id'],lead_id=lead['track']['id'],prepared_source_ns=value['source_stamp_ns'],finished_ns=time.time_ns())
