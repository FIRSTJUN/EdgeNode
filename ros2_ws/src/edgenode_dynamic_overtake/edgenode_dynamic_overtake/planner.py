"""D-only dynamic passing; B static behavior is delegated outside an episode."""
import math,time
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from copy import copy
import os
from shapely.errors import ShapelyError
from shapely.geometry import LineString,Polygon
from shapely.ops import unary_union
from .preparation import initialize,prepare_current
import numpy as np
from edgenode_static20_experiment.static20_planner import Static20Planner
from edgenode_planning.lane_candidate_planner import LaneCandidatePlanner
from edgenode_planning.lane_geometry import PolylineIndex,sample,arc
from edgenode_planning.lattice_path import LatticeCandidate,heading_error
from .fixed_path_work import control_local_path,polyline_index
from edgenode_planning.lane_candidate_bank import reverse_crossing_reason
from edgenode_planning.dynamic_traffic import following_speed_kmh
from edgenode_planning.avoidance_geometry import obstacle_polygons
from .trajectory import (maneuver,APPROACH_M,PREPARED_APPROACH_M,
    MAXIMUM_PREPARED_APPROACH_M,transition_length)
from .traffic import assess,rectangle
from .scene_memory import (SceneMemory,DrivableStaticHistoryFilter,collision_parts,
    historical_unknowns_resolved_by_current_islands,
    moving_same_body_split_ids,moving_same_body_split_owners,
    _exact_track_raw_shape)
from .lane_clearance import clearance_pair,parallel_clearance
from .provenance import implementation_sha256
from .motion_occupancy import future_fixed_pieces
from .geometry_ops import inflate as exact_inflate
from .prepared_pp import PreparedPurePursuit
from .command_envelope import command_limit,BoundedPurePursuit
from .dynamic_rollout import dynamic_rollout,CertifiedPathCorridor
from .vector_pp import VectorPreparedPurePursuit
from .cached_normal import CachedNormalSafetyPlanner,prepared_obstacle_groups
from .return_safety import return_clearance
from .speed_policy import entry_speed,stage_speed_cap
from .deadline import PlanningTransactionDeferred
from .rollout_collision_bounds import RolloutCollisionBounds
from .physical_state_forecast import SOURCE_CLOCK,PHYSICAL_BASES,select_basis
from .kinematic_time import BASIS as KINEMATIC_TIME_BASIS,LONG_WINDOW as KINEMATIC_LONG_WINDOW
from .native_handoff import MAXIMUM_NATIVE_HANDOFF_EXTENSION_M

TIME_HOLD_REACQUISITION_SPEED_KMH=5.0
TIME_HOLD_STATIONARY_LIMIT_KMH=.15
TIME_HOLD_REACQUISITION_RELEASE_SPEED_KMH=4.5
PHASE_F_MINIMUM_PARALLEL_OFFSET_M=.95
PHASE_F_MAXIMUM_PARALLEL_OFFSET_M=.95
# Keep the lateral return boundary one metre inside the separately certified
# 16 m NORMAL handoff preview.  In the K-City F run the outermost 16 m paired
# vertex put the completed return at native station 169.034 m, where the
# unchanged 30 km/h delay-compensated PP proof measured 0.1599 m against the
# 0.15 m limit.  The preceding exact 15 m vertex passes that same proof while
# retaining the full 16 m Global Path preview and every live admission gate.
PHASE_F_PAIRED_NATIVE_HANDOFF_M=15.
# r128 proved that the 35 m prepared approach still placed only about 1.9 m
# of lateral separation at the slow lead.  The retained NORMAL distance guard
# therefore brought Ego to a safe stop before the committed transition could
# clear the lead, after which motion-time was intentionally unobservable.
# Start the same certified transition another 10 m earlier.  Its curvature,
# map/body/PP/live-traffic gates and every collision margin remain unchanged;
# rear exposure and completion demand only become smaller.
PHASE_F_PREPARED_APPROACH_M=25.0
PHASE_F_TRANSITION_REDUCTION_M=2.

def mixed_traffic_follow_speed_kmh(gap_m,lead_speed_kmh,
        dynamic_speed_kmh,normal_speed_kmh,distance_context,*,enabled):
    """Keep F NORMAL speed for a far, known lead and brake on raw distance.

    D/E retain their original dynamic-speed follow cap.  F may approach a
    well-tracked lead at the configured mixed-traffic NORMAL speed only when
    the unchanged normal guard supplied a finite current raw-body distance and
    its own conflict/occlusion speed cap.  Reusing that cap preserves the
    original reaction, braking and visibility equations without duplicating
    them here. Missing context therefore falls back to the original lower cap.
    """
    original=following_speed_kmh(gap_m,lead_speed_kmh,dynamic_speed_kmh)
    proof=dict(enabled=bool(enabled),original_dynamic_follow_cap_kmh=original,
        dynamic_speed_kmh=dynamic_speed_kmh,
        requested_normal_speed_kmh=normal_speed_kmh,
        raw_distance_stopping_cap_applied=False)
    if not enabled:return original,proof
    values=tuple(distance_context.get(key) for key in (
        'available_distance_m','normal_safety_cap_kmh'))
    if (any(isinstance(value,bool) or not isinstance(value,(int,float)) or
            not math.isfinite(value) for value in values) or
            values[0]<=0. or values[1]<0.):
        proof['reason']='F_NORMAL_RAW_DISTANCE_CONTEXT_UNAVAILABLE'
        return original,proof
    available,stopping_cap=map(float,values)
    desired=max(float(dynamic_speed_kmh),float(normal_speed_kmh))
    time_gap_cap=following_speed_kmh(
        gap_m,lead_speed_kmh,desired)
    cap=min(time_gap_cap,stopping_cap)
    proof.update(reason='F_KNOWN_LEAD_NORMAL_WITH_RAW_STOPPING_CAP',
        desired_speed_kmh=desired,time_gap_cap_kmh=time_gap_cap,
        raw_distance_stopping_cap_kmh=stopping_cap,
        selected_cap_kmh=cap,available_distance_m=available,
        raw_distance_stopping_cap_applied=True,
        raw_distance_cap_source='PRESERVED_NORMAL_CONFLICT_AND_OCCLUSION_CAP',
        raw_body_distance_required=True,
        lateral_permission=False,entry_permission=False,
        normal_guard_block_unchanged=True)
    return cap,proof

def required_rear_proof_distance_m(maximum_rear_speed_kmh,
        entry_speed_kmh,duration_s):
    """Return the two-metre-grid rear coverage needed before lane entry."""
    values=(maximum_rear_speed_kmh,entry_speed_kmh,duration_s)
    if (any(isinstance(value,bool) or not math.isfinite(value)
            for value in values) or maximum_rear_speed_kmh<=0. or
            entry_speed_kmh<=0. or duration_s<=0.):
        raise ValueError('Rear proof inputs must be positive finite numbers')
    closing=(maximum_rear_speed_kmh-entry_speed_kmh)/3.6
    return math.ceil(max(12.,closing*duration_s+12.)/2.)*2.

def _return_lead_handoff(state,dynamic,enabled):
    """Retain an already proved F return after the passed lead leaves view.

    This grants no free space and cannot commit RETURN.  It only prevents the
    now-rearward lead identity from being required after a fresh covariance-
    enclosed front-gap proof already committed the fixed return.  Current raw
    solids, retained SceneMemory, body/path/PP and timed traffic checks still
    execute below on every source.
    """
    if not enabled or state!='RETURN' or not isinstance(dynamic,dict):
        return None
    proof=dynamic.get('return_commit_proof')
    required=dynamic.get('required_return_gap_m')
    if not isinstance(proof,dict):return None
    gap=proof.get('conservative_gap_m');age=proof.get('source_age_s')
    source=proof.get('source_ns');observed=proof.get('observation_ns')
    numeric=(gap,required,age)
    if (proof.get('ready') is not True or
            proof.get('reason')!='D_RETURN_CURRENT_COVARIANCE_ENCLOSED_FRONT' or
            proof.get('covariance_and_original_motion_uncertainty_included')
                is not True or
            any(isinstance(value,bool) or not isinstance(value,(int,float)) or
                not math.isfinite(value) for value in numeric) or
            gap<required or not 0.<=age<=.6 or
            type(source)is not int or observed!=source):
        return None
    return dict(ready=True,
        basis='COMMITTED_CURRENT_COVARIANCE_ENCLOSED_RETURN_GAP',
        commit_source_ns=source,committed_gap_m=float(gap),
        required_gap_m=float(required),source_age_at_commit_s=float(age),
        missing_lead_is_not_free_space=True,
        current_raw_and_retained_obstacles_required=True,
        full_live_path_body_pp_and_traffic_validation_required=True)


def _phase_f_return_prediction_tracks(prediction_tracks,source_tracks,
        alias_owners,lead_id,handoff):
    """Remove only a committed passed lead's missed prediction identities.

    This is called after current raw, retained-memory, body, path and PP
    checks.  The immutable RETURN commit already enclosed the lead's current
    covariance with the unchanged 8 m gap.  All other traffic remains in the
    timed prediction and therefore keeps the original fail-closed behavior.
    """
    prediction_tracks=list(prediction_tracks);source_tracks=list(source_tracks)
    if (type(lead_id)is not int or not isinstance(handoff,dict) or
            handoff.get('ready') is not True or
            handoff.get('basis')!=
                'COMMITTED_CURRENT_COVARIANCE_ENCLOSED_RETURN_GAP' or
            handoff.get('missing_lead_is_not_free_space') is not True or
            handoff.get('current_raw_and_retained_obstacles_required') is not True or
            handoff.get(
                'full_live_path_body_pp_and_traffic_validation_required') is not True or
            not isinstance(alias_owners,list)):
        return prediction_tracks,[]
    source_by_id={track.get('id'):track for track in source_tracks}
    lead=source_by_id.get(lead_id)
    if lead is not None and lead.get('missed') is not True:
        return prediction_tracks,[]
    excluded={lead_id};aliases=[]
    for row in alias_owners:
        if (not isinstance(row,dict) or row.get('owner_id')!=lead_id or
                type(row.get('alias_id'))is not int):continue
        alias=source_by_id.get(row['alias_id'])
        if alias is not None and alias.get('missed') is True:
            excluded.add(row['alias_id']);aliases.append(row['alias_id'])
    removed=sorted(track.get('id') for track in prediction_tracks
        if track.get('id') in excluded and type(track.get('id'))is int)
    if not removed:return prediction_tracks,[]
    proof=[dict(passed_lead_id=lead_id,
        excluded_prediction_ids=removed,
        excluded_proven_alias_ids=sorted(aliases),
        commit_source_ns=handoff.get('commit_source_ns'),
        committed_gap_m=handoff.get('committed_gap_m'),
        required_gap_m=handoff.get('required_gap_m'),
        current_raw_and_retained_obstacles_preserved=True,
        full_live_path_body_pp_and_other_traffic_validation_required=True,
        missing_lead_is_not_free_space=True)]
    return [track for track in prediction_tracks
        if track.get('id') not in excluded],proof

def _phase_f_prediction_split_bridge(owner,alias,source_ns):
    """Refresh one recent mature motion owner from its proven UNKNOWN face."""
    if not isinstance(owner,dict) or not isinstance(alias,dict):return None
    sigma=owner.get('motion_sigma_mps');owner_age=owner.get('age_s')
    alias_age=alias.get('age_s')
    if (owner.get('missed') is not True or owner.get('motion')!='MOVING' or
            owner.get('velocity_valid') is not True or
            owner.get('road_motion_conditioned') is not True or
            not isinstance(owner.get('frames'),int) or owner['frames']<25 or
            isinstance(sigma,bool) or not isinstance(sigma,(int,float)) or
            not math.isfinite(sigma) or sigma>.3 or
            isinstance(owner_age,bool) or not isinstance(owner_age,(int,float)) or
            not math.isfinite(owner_age) or not 0.<=owner_age<=1.2 or
            type(owner.get('observed_ns'))is not int or
            not 0<=source_ns-owner['observed_ns']<=1_200_000_000 or
            owner.get('state_source_ns')!=source_ns or
            alias.get('motion')!='UNKNOWN' or alias.get('usable') or
            alias.get('velocity_valid') is not False or
            not isinstance(alias.get('frames'),int) or
            not 1<=alias['frames']<=20 or
            isinstance(alias_age,bool) or not isinstance(alias_age,(int,float)) or
            not math.isfinite(alias_age) or not 0.<=alias_age<=.6 or
            type(alias.get('observed_ns'))is not int or
            not 0<=source_ns-alias['observed_ns']<=600_000_000 or
            alias.get('state_source_ns')!=source_ns):
        return None
    values=[]
    for track in (owner,alias):
        center=track.get('center_xy');length=track.get(
            'vehicle_length_model_m');width=track.get(
            'vehicle_width_model_m');heading=track.get('heading_rad')
        if (not isinstance(center,(list,tuple)) or len(center)!=2 or
                any(isinstance(value,bool) or not isinstance(value,(int,float)) or
                    not math.isfinite(value) for value in
                    (*center,length,width,heading))):
            return None
        values.append((np.asarray(center,dtype=float),float(length),
                       float(width),float(heading)))
    first,second=values;delta=second[0]-first[0]
    heading_delta=abs(math.atan2(math.sin(first[3]-second[3]),
        math.cos(first[3]-second[3])))
    if (abs(first[1]-second[1])>.3 or abs(first[2]-second[2])>.3 or
            float(np.linalg.norm(delta))>min(first[1],second[1])/2.+.5 or
            heading_delta>math.radians(15.)):
        return None
    try:covariance=np.asarray(owner['covariance'],dtype=float).copy()
    except (KeyError,TypeError,ValueError):return None
    if covariance.shape!=(4,4) or not np.isfinite(covariance).all():
        return None
    covariance[:2,:2]+=np.outer(delta,delta)/4.
    bridged=dict(owner,missed=False,usable=True,observed_ns=source_ns,
        state_source_ns=source_ns,covariance=covariance.tolist())
    source_motion=owner.get('d_source_motion')
    if isinstance(source_motion,dict):
        try:source_covariance=np.asarray(
            source_motion['covariance'],dtype=float).copy()
        except (KeyError,TypeError,ValueError):return None
        if (source_covariance.shape!=(4,4) or
                not np.isfinite(source_covariance).all()):return None
        source_covariance[:2,:2]+=np.outer(delta,delta)/4.
        bridged['d_source_motion']=dict(source_motion,
            covariance=source_covariance.tolist())
    return bridged


def _live_prediction_tracks(tracks,alias_owners,source_ns,enabled):
    """Use only positively coalesced same-body identities in prediction.

    The alias proof is produced by ``SceneMemory`` from same-body geometry,
    model, heading, source and motion continuity.  Its current raw pieces and
    retained collision solid have already passed the unchanged NORMAL/body/
    path checks.  A recent missed mature owner may be refreshed only by its
    proven current UNKNOWN face, with covariance enlarged to enclose both
    centres. Every unproved or ownerless track retains the original stale-
    track fail-closed behavior.
    """
    selected=[track for track in tracks
        if track.get('lane') is not None and
           track.get('heading_rad') is not None]
    if not enabled or type(source_ns)is not int or not isinstance(
            alias_owners,list):return selected,[]
    by_id={track.get('id'):track for track in selected}
    excluded=set();proof=[];replacements={};bridges={}
    for row in alias_owners:
        if not isinstance(row,dict):continue
        alias_id=row.get('alias_id');owner_id=row.get('owner_id')
        alias=by_id.get(alias_id);owner=by_id.get(owner_id)
        if (type(alias_id)is not int or type(owner_id)is not int or
                alias_id==owner_id or alias is None or owner is None):
            continue
        if (alias.get('missed') is True and owner.get('missed') is False and
                owner.get('usable') is True and
                owner.get('observed_ns')==source_ns):
            excluded.add(alias_id);proof.append(dict(alias_id=alias_id,
                owner_id=owner_id,kind=row.get('kind'),
                alias_observed_ns=alias.get('observed_ns'),
                owner_observed_ns=owner.get('observed_ns'),
                current_owner_required=True,current_raw_solids_preserved=True,
                retained_collision_memory_preserved=True))
            continue
        if row.get('kind')!='same_body_split':continue
        bridged=_phase_f_prediction_split_bridge(owner,alias,source_ns)
        if bridged is not None:
            bridges.setdefault(owner_id,[]).append((alias_id,bridged))
    for owner_id,candidates in bridges.items():
        if len(candidates)!=1:continue
        alias_id,bridged=candidates[0]
        replacements[owner_id]=bridged;excluded.add(alias_id)
        proof.append(dict(alias_id=alias_id,owner_id=owner_id,
            kind='same_body_split_prediction_bridge',
            alias_observed_ns=by_id[alias_id].get('observed_ns'),
            owner_observed_ns=by_id[owner_id].get('observed_ns'),
            current_unknown_face_required=True,
            covariance_encloses_owner_alias_delta=True,
            mature_motion_owner_unchanged=True,
            current_raw_solids_preserved=True,
            retained_collision_memory_preserved=True))
    return [replacements.get(track.get('id'),track) for track in selected
        if track.get('id') not in excluded],proof

def _phase_f_lead_split_bridge(tracks,lead_id,source_ns,enabled):
    """Bridge one fresh same-body split without inventing free space.

    The mature lead remains the motion owner.  A current raw UNKNOWN face may
    refresh only its observation identity after the existing SceneMemory
    predicate proves an impossible overlapping same-body split.  The owner's
    covariance is enlarged to enclose the measured centre difference; raw
    pieces remain in the unchanged body/path checks.  Any ambiguous, stale or
    non-current input fails closed.
    """
    if (not enabled or type(lead_id)is not int or
            type(source_ns)is not int):return None,None
    tracks=list(tracks);by_id={track.get('id'):track for track in tracks}
    owner=by_id.get(lead_id)
    if not isinstance(owner,dict):return None,None
    sigma=owner.get('motion_sigma_mps');age=owner.get('age_s')
    if (owner.get('missed') is not True or owner.get('usable') is not True or
            owner.get('motion')!='MOVING' or
            owner.get('velocity_valid') is not True or
            owner.get('road_motion_conditioned') is not True or
            not isinstance(owner.get('frames'),int) or owner['frames']<25 or
            isinstance(sigma,bool) or not isinstance(sigma,(int,float)) or
            not math.isfinite(sigma) or sigma>.3 or
            isinstance(age,bool) or not isinstance(age,(int,float)) or
            not math.isfinite(age) or not 0.<=age<=.6 or
            type(owner.get('observed_ns'))is not int or
            not 0<=source_ns-owner['observed_ns']<=600_000_000 or
            owner.get('state_source_ns')!=source_ns):
        return None,None
    owners=moving_same_body_split_owners(tracks)
    aliases=[track for track in tracks if
        owners.get(track.get('id'))==lead_id and
        track.get('missed') is False and
        track.get('observed_ns')==source_ns and
        track.get('state_source_ns')==source_ns]
    if len(aliases)!=1:return None,None
    alias=aliases[0]
    try:
        owner_center=np.asarray(owner['center_xy'],dtype=float)
        alias_center=np.asarray(alias['center_xy'],dtype=float)
        covariance=np.asarray(owner['covariance'],dtype=float).copy()
    except (KeyError,TypeError,ValueError):return None,None
    if (owner_center.shape!=(2,) or alias_center.shape!=(2,) or
            covariance.shape!=(4,4) or
            not np.isfinite(owner_center).all() or
            not np.isfinite(alias_center).all() or
            not np.isfinite(covariance).all()):
        return None,None
    delta=alias_center-owner_center
    covariance[:2,:2]+=np.outer(delta,delta)/4.
    bridged=dict(owner,missed=False,observed_ns=source_ns,
        state_source_ns=source_ns,covariance=covariance.tolist())
    proof=dict(ready=True,basis='CURRENT_RAW_SAME_BODY_SPLIT',
        owner_id=lead_id,alias_id=alias['id'],source_ns=source_ns,
        owner_observed_ns=owner['observed_ns'],
        centre_separation_m=float(np.linalg.norm(delta)),
        covariance_encloses_owner_alias_delta=True,
        mature_motion_owner_unchanged=True,
        current_raw_solids_preserved=True,
        missing_vehicle_is_not_free_space=True,
        full_live_path_body_pp_and_traffic_validation_required=True)
    return bridged,proof

def _phase_f_lead_handoff_target(tracks,alias_owners,lead_id,source_ns,
        enabled):
    """Adopt only a current mature owner from SceneMemory's identity proof."""
    if (not enabled or type(lead_id)is not int or type(source_ns)is not int or
            not isinstance(alias_owners,list)):
        return None,None
    rows=[row for row in alias_owners if isinstance(row,dict) and
        row.get('alias_id')==lead_id and row.get('kind')=='track_handoff' and
        type(row.get('owner_id'))is int and row['owner_id']!=lead_id]
    if len(rows)!=1:return None,None
    owner_id=rows[0]['owner_id']
    candidates=[track for track in tracks if track.get('id')==owner_id]
    if len(candidates)!=1:return None,None
    owner=candidates[0];sigma=owner.get('motion_sigma_mps')
    try:covariance=np.asarray(owner['covariance'],dtype=float)
    except (KeyError,TypeError,ValueError):return None,None
    if (owner.get('missed') is not False or owner.get('usable') is not True or
            owner.get('motion')!='MOVING' or
            owner.get('velocity_valid') is not True or
            owner.get('road_motion_conditioned') is not True or
            not isinstance(owner.get('frames'),int) or owner['frames']<10 or
            isinstance(sigma,bool) or not isinstance(sigma,(int,float)) or
            not math.isfinite(sigma) or sigma>.3 or
            owner.get('observed_ns')!=source_ns or
            owner.get('state_source_ns')!=source_ns or
            covariance.shape!=(4,4) or not np.isfinite(covariance).all()):
        return None,None
    return owner,dict(ready=True,
        basis='SCENE_MEMORY_CURRENT_MATURE_TRACK_HANDOFF',
        previous_lead_id=lead_id,current_lead_id=owner_id,
        source_ns=source_ns,current_owner_observed=True,
        same_body_motion_continuity_required=True,
        current_raw_solids_preserved=True,
        missing_vehicle_is_not_free_space=True,
        full_live_path_body_pp_and_traffic_validation_required=True)

def _rear_lane_reference(network,pair,anchor_xy,required_distance_m):
    """Extend a prepared adjacent lane through unique directed predecessors.

    The Phase-D rear check originally stopped at the first paired-link start.
    Phase F's unchanged 60 km/h closing-speed bound can legitimately require
    evidence farther back. Reuse only ordinary, directed MGeo predecessors
    with an exact endpoint join and a consistent heading. Ambiguous or
    missing topology still fails closed; the caller separately retains the
    surveyed-road body sweep and raw ray-support checks at every target.
    """
    station=pair.adjacent_index.project(anchor_xy)
    if required_distance_m<=station:
        return dict(proven=True,points=tuple(pair.adjacent),station_m=station,
            extension_link_ids=[],available_rear_m=station,
            basis='CURRENT_PAIRED_ADJACENT_LINK')
    links=getattr(network,'links',None);valid=getattr(network,'valid',None)
    try:
        current_id=pair.ids[0][1]
        current=links[current_id]
        native=tuple(tuple(p) for p in getattr(pair,'native_adjacent',
            pair.adjacent))
    except (TypeError,KeyError,IndexError,AttributeError):
        return dict(proven=False,reason='D_REAR_DIRECTED_PREDECESSOR_UNPROVEN',
            available_rear_m=station,extension_link_ids=[])
    if len(native)<2:
        return dict(proven=False,reason='D_REAR_DIRECTED_PREDECESSOR_UNPROVEN',
            available_rear_m=station,extension_link_ids=[])
    predecessors=[];seen={current_id};available=station
    while available+1e-7<required_distance_m:
        candidates=[]
        for link_id,link in links.items():
            if (link_id in seen or valid is not None and link_id not in valid or
                    link.get('link_type') not in ('6',6) or
                    link.get('to_node_idx')!=current.get('from_node_idx')):
                continue
            points=link.get('points')
            if not isinstance(points,(list,tuple)) or len(points)<2:continue
            try:
                if math.dist(points[-1][:2],current['points'][0][:2])>1e-7:
                    continue
                incoming=np.asarray(points[-1][:2],dtype=float)-np.asarray(
                    points[-2][:2],dtype=float)
                outgoing=np.asarray(current['points'][1][:2],dtype=float)-np.asarray(
                    current['points'][0][:2],dtype=float)
                norm=float(np.linalg.norm(incoming)*np.linalg.norm(outgoing))
                if norm<=1e-9 or float(incoming@outgoing)/norm<.95:continue
                length=arc(points)[-1]
            except (TypeError,ValueError,IndexError):continue
            if not math.isfinite(length) or length<=0.:continue
            candidates.append((link_id,link,length))
        if len(candidates)!=1:
            return dict(proven=False,
                reason='D_REAR_DIRECTED_PREDECESSOR_UNPROVEN',
                available_rear_m=available,
                extension_link_ids=[row[0] for row in predecessors],
                predecessor_candidate_ids=sorted(row[0] for row in candidates))
        link_id,current,length=candidates[0]
        predecessors.append((link_id,current,length));seen.add(link_id)
        available+=length
    points=[]
    for _,link,_ in reversed(predecessors):
        for point in link['points']:
            if not points or math.dist(points[-1][:2],point[:2])>1e-9:
                points.append(tuple(point))
    for point in native:
        if not points or math.dist(points[-1][:2],point[:2])>1e-9:
            points.append(tuple(point))
    offset=getattr(pair,'clearance_offset_m',0.)
    if offset:
        lengths=arc(points);sign=1. if pair.side=='left' else -1.;shifted=[]
        for point,s in zip(points,lengths):
            _,tangent=sample(points,s,lengths)
            shifted.append((point[0]-sign*offset*tangent[1],
                point[1]+sign*offset*tangent[0],*point[2:]))
        points=shifted
    index=PolylineIndex(points);extended_station=index.project(anchor_xy)
    nearest=sample(points,extended_station,index.lengths)
    if (nearest is None or math.dist(nearest[0][:2],anchor_xy)>.15 or
            extended_station+1e-7<required_distance_m):
        return dict(proven=False,reason='D_REAR_DIRECTED_PREDECESSOR_UNPROVEN',
            available_rear_m=extended_station,
            extension_link_ids=[row[0] for row in predecessors])
    return dict(proven=True,points=tuple(points),station_m=extended_station,
        extension_link_ids=[row[0] for row in predecessors],
        available_rear_m=extended_station,
        basis='UNIQUE_DIRECTED_MGEO_PREDECESSOR_CHAIN')

def stationary_fragment_partition(tracks,*,phase_e_fragment_bridge=False):
    """Separate unknown traffic from one stable static vehicle's fragments.

    Long vehicles can expose more than one disjoint face.  The tracker keeps
    the stable body and may also emit a short-lived, unusable UNKNOWN component
    at the far face.  Near the vehicle, one of two mature components can also
    lose its usable flag for one frame while the other component stays STATIC.
    Treat either component as part of the static obstacle only when its center
    is inside the same-source, same-lane vehicle prior.  A mature component
    must retain bounded stationary speed uncertainty and cannot be missed.
    Raw obstacle polygons remain untouched for B's body/path collision checks.
    """
    stable=[]
    for track in tracks:
        sigma=track.get('motion_sigma_mps')
        if (track.get('motion')=='STATIC' and track.get('usable') is True and
                track.get('missed') is False and track.get('velocity_valid') is True and
                track.get('stationary_partial_view_hypothesis') is True and
                type(track.get('frames')) is int and track['frames']>=20 and
                type(sigma) in (int,float) and math.isfinite(sigma) and sigma<=.3):
            stable.append(track)
    recent_missed_static=[]
    if phase_e_fragment_bridge is True:
        for track in tracks:
            sigma=track.get('motion_sigma_mps');age=track.get('age_s')
            speed=track.get('speed_mps')
            if (track.get('motion')=='STATIC' and track.get('usable') is True and
                    track.get('missed') is True and track.get('velocity_valid') is True and
                    track.get('stationary_partial_view_hypothesis') is True and
                    track.get('stationary_support_tolerance_m')==.6 and
                    type(track.get('frames')) is int and track['frames']>=20 and
                    type(age) in (int,float) and math.isfinite(age) and 0.<=age<=.6 and
                    type(speed) in (int,float) and math.isfinite(speed) and 0.<=speed<=.3 and
                    type(sigma) in (int,float) and math.isfinite(sigma) and sigma<=.3):
                recent_missed_static.append(track)
    owner_candidates=stable+recent_missed_static
    recent_owner_ids={track.get('id') for track in recent_missed_static}
    shadowed=[];unresolved=[];stationary_hypothesis_ids=[]
    for track in tracks:
        if track.get('motion')!='UNKNOWN':continue
        center=track.get('center_xy');source=track.get('observed_ns')
        lane=(track.get('lane') or {}).get('link_id')
        frames=track.get('frames');age=track.get('age_s');speed=track.get('speed_mps')
        sigma=track.get('motion_sigma_mps')
        anchored_static=(track.get('stationary_partial_view_hypothesis') is True and
            track.get('stationary_support_tolerance_m')==.6 and
            track.get('usable') is False and track.get('missed') is False and
            track.get('velocity_valid') is False and
            type(frames) is int and frames>=20 and
            type(age) in (int,float) and math.isfinite(age) and 0.<=age<=.6 and
            type(speed) in (int,float) and math.isfinite(speed) and speed<=.3 and
            type(sigma) in (int,float) and math.isfinite(sigma) and sigma<=.3 and
            isinstance(center,(list,tuple)) and len(center)==2 and
            all(type(x) in (int,float) and math.isfinite(x) for x in center) and
            type(source) is int)
        if anchored_static:
            stationary_hypothesis_ids.append(track.get('id'))
            shadowed.append(dict(id=track.get('id'),owner_id=track.get('id'),
                source_ns=source,lane=lane))
            continue
        fresh_fragment=type(frames) is int and 1<=frames<=8
        speed_valid=type(speed) in (int,float) and math.isfinite(speed)
        surface_reacquisition=(type(frames) is int and
            1<=frames<=(8 if phase_e_fragment_bridge is True else 3) and
            track.get('velocity_valid') is False and speed_valid and speed<=3.)
        mature_static_component=(type(frames) is int and frames>=20 and
            track.get('missed') is False and
            type(sigma) in (int,float) and math.isfinite(sigma) and sigma<=.3)
        eligible=(track.get('usable') is False and
            (fresh_fragment or mature_static_component) and
            type(age) in (int,float) and math.isfinite(age) and 0.<=age<=1.2 and
            speed_valid and (speed<=.3 or surface_reacquisition) and
            isinstance(center,(list,tuple)) and len(center)==2 and
            all(type(x) in (int,float) and math.isfinite(x) for x in center) and
            type(source) is int and (bool(lane) or track.get('missed') is True))
        owner=None
        if eligible:
            for candidate in owner_candidates:
                candidate_lane=(candidate.get('lane') or {}).get('link_id')
                candidate_source=candidate.get('observed_ns')
                if track.get('missed') is False:
                    if candidate.get('id') in recent_owner_ids:
                        if (not lane or candidate_lane!=lane or
                                type(candidate_source) is not int or source<candidate_source or
                                source-candidate_source>
                                    STATIONARY_IDENTITY_GRACE_NS):continue
                    elif candidate_lane!=lane or candidate_source!=source:continue
                elif (type(candidate_source) is not int or
                        source>candidate_source or
                        candidate_source-source>1_200_000_000 or
                        lane and candidate_lane!=lane):continue
                origin=candidate.get('center_xy');heading=candidate.get('heading_rad')
                length=candidate.get('vehicle_length_model_m');width=candidate.get('vehicle_width_model_m')
                if (not isinstance(origin,(list,tuple)) or len(origin)!=2 or
                        not all(type(x) in (int,float) and math.isfinite(x)
                                for x in (*origin,heading,length,width)) or
                        length<=0. or width<=0.):continue
                dx=center[0]-origin[0];dy=center[1]-origin[1]
                forward=abs(dx*math.cos(heading)+dy*math.sin(heading))
                lateral=abs(-dx*math.sin(heading)+dy*math.cos(heading))
                if forward<=length/2+.2 and lateral<=width/2+.2:
                    owner=candidate;break
        row=dict(id=track.get('id'),owner_id=owner.get('id') if owner else None,
            source_ns=source,lane=lane or
                ((owner.get('lane') or {}).get('link_id') if owner else None))
        (shadowed if owner else unresolved).append(row)
    return dict(stable_ids=[track.get('id') for track in stable],
        recent_missed_static_owner_ids=sorted(recent_owner_ids),
        stationary_hypothesis_ids=stationary_hypothesis_ids,
        shadowed_unknown=shadowed,unresolved_unknown=unresolved,
        raw_obstacle_geometry_preserved=True)


def committed_static_traffic_envelope(hazards,support_tolerance_m=.6):
    """Freeze one bounded traffic-ownership envelope at static ENTRY.

    This envelope never grants collision clearance.  The original LiDAR
    solids continue through every body/path check; it only prevents a new
    tracker ID for a visible face wholly inside the already committed static
    body from being treated as a second moving vehicle.
    """
    if (isinstance(support_tolerance_m,bool) or
            not isinstance(support_tolerance_m,(int,float)) or
            not math.isfinite(support_tolerance_m) or
            not 0.<=support_tolerance_m<=.6):
        return None
    shapes=[]
    for hazard in hazards:
        try:
            points=[(float(point[0]),float(point[1])) for point in hazard]
        except (TypeError,ValueError,IndexError):
            return None
        if (len(points)<3 or not all(math.isfinite(value)
                for point in points for value in point)):
            return None
        shape=Polygon(points)
        if shape.is_empty or not shape.is_valid or shape.area<=0.:return None
        shapes.append(shape)
    if not shapes:return None
    try:envelope=unary_union(shapes).buffer(float(support_tolerance_m))
    except (TypeError,ValueError,ShapelyError):return None
    return envelope if not envelope.is_empty and envelope.is_valid else None


def committed_static_track_is_owned(track,envelope,source_ns):
    """Accept only fresh raw geometry completely inside the frozen body."""
    if (envelope is None or not isinstance(track,dict) or
            track.get('motion') not in ('UNKNOWN','MOVING') or
            type(track.get('id')) is not int or type(source_ns) is not int):
        return False
    age=track.get('age_s');observed=track.get('observed_ns')
    if (isinstance(age,bool) or not isinstance(age,(int,float)) or
            not math.isfinite(age) or not 0.<=age<=.6 or
            type(observed) is not int or not 0<=source_ns-observed<=600_000_000):
        return False
    shape=_exact_track_raw_shape(track,0.)
    if shape is None:return False
    try:return bool(envelope.covers(shape))
    except (AttributeError,TypeError,ValueError,ShapelyError):return False


def stationary_body_envelopes(tracks,admitted_ids):
    """Build only bounded E static-body occupancy; never replace raw solids.

    The tracker anchor and model dimensions come from the already active
    partial-view hypothesis.  Its existing 0.6 m support tolerance is applied
    to every side, so later visible faces cannot grow outside this envelope
    without first invalidating the hypothesis.
    """
    admitted_ids=set(admitted_ids);result=[]
    for track in tracks:
        center=track.get('center_xy');heading=track.get('heading_rad')
        length=track.get('vehicle_length_model_m');width=track.get('vehicle_width_model_m')
        tolerance=track.get('stationary_support_tolerance_m')
        frames=track.get('frames');age=track.get('age_s');speed=track.get('speed_mps')
        numeric=(*center,heading,length,width,tolerance,age,speed) if (
            isinstance(center,(list,tuple)) and len(center)==2) else ()
        if (track.get('id') not in admitted_ids or
                track.get('stationary_partial_view_hypothesis') is not True or
                tolerance!=.6 or track.get('missed') is not False or
                type(frames) is not int or frames<20 or len(numeric)!=8 or
                not all(type(value) in (int,float) and math.isfinite(value)
                    for value in numeric) or
                length<=0. or width<=0. or not 0.<=age<=.6 or not 0.<=speed<=.3):
            continue
        polygon=rectangle(center,heading,length+2*tolerance,width+2*tolerance)
        result.append(dict(id=track['id'],polygon=polygon,
            model_length_m=length,model_width_m=width,
            support_tolerance_m=tolerance))
    return result


STATIONARY_IDENTITY_GRACE_NS=600_000_000
STATIONARY_PARTIAL_AXIS_E_GRACE_NS=800_000_000
STATIONARY_PARTIAL_VIEW_JITTER_GRACE_NS=200_000_000
STATIONARY_PARTIAL_VIEW_JITTER_SPEED_MPS=.35
STATIONARY_PARTIAL_VIEW_JITTER_SIGMA_MPS=.15


def stationary_identity_snapshot(track,tracker_session_id):
    """Capture only the geometry needed for bounded static-ID continuity."""
    identity=track.get('id');source=track.get('observed_ns')
    center=track.get('center_xy');heading=track.get('heading_rad')
    length=track.get('vehicle_length_model_m');width=track.get('vehicle_width_model_m')
    frames=track.get('frames');lane=(track.get('lane') or {}).get('link_id')
    if (type(identity) is not int or not isinstance(tracker_session_id,str) or
            not tracker_session_id or type(source) is not int or
            type(frames) is not int or frames<20 or
            not isinstance(center,(list,tuple)) or len(center)!=2 or
            not all(type(x) in (int,float) and math.isfinite(x)
                    for x in (*center,heading,length,width)) or
            length<=0. or width<=0.):
        return None
    return dict(id=identity,tracker_session_id=tracker_session_id,
        last_static_source_ns=source,center_xy=tuple(center),heading_rad=heading,
        vehicle_length_model_m=length,vehicle_width_model_m=width,
        frames=frames,lane=lane)


def stationary_identity_continuity(tracks,history,tracker_session_id,
        *,phase_e_partial_view_bridge=False):
    """Recognize a bounded UNKNOWN demotion of the exact mature static ID.

    This does not remove obstacle geometry.  It only prevents a <=0.6 s
    classification dropout from being treated as a new traffic participant
    while the same tracker ID remains inside its last proven static body.
    """
    if not isinstance(history,dict) or not isinstance(tracker_session_id,str):
        return []
    output=[]
    for track in tracks:
        if track.get('motion')!='UNKNOWN':continue
        previous=history.get(track.get('id'))
        if not isinstance(previous,dict) or previous.get('tracker_session_id')!=tracker_session_id:
            continue
        source=track.get('observed_ns');frames=track.get('frames')
        center=track.get('center_xy');heading=track.get('heading_rad')
        length=track.get('vehicle_length_model_m');width=track.get('vehicle_width_model_m')
        age=track.get('age_s');speed=track.get('speed_mps');sigma=track.get('motion_sigma_mps')
        lane=(track.get('lane') or {}).get('link_id');old_lane=previous.get('lane')
        delta=(source-previous['last_static_source_ns']
            if type(source) is int and type(previous.get('last_static_source_ns')) is int
            else None)
        numeric=(*center,heading,length,width,age,speed) if (
            isinstance(center,(list,tuple)) and len(center)==2) else ()
        bounded_sigma=(type(sigma) in (int,float) and math.isfinite(sigma)
            and 0.<=sigma<=.3)
        partial_axis_sigma_gap=(
            'motion_sigma_mps' in track and sigma is None and
            track.get('stationary_partial_view_hypothesis') is True and
            track.get('stationary_support_tolerance_m')==.6)
        partial_view_centroid_jitter=(phase_e_partial_view_bridge is True and
            track.get('stationary_partial_view_hypothesis') is True and
            track.get('stationary_support_tolerance_m')==.6 and
            type(delta) is int and 0<=delta<=STATIONARY_PARTIAL_VIEW_JITTER_GRACE_NS and
            type(speed) in (int,float) and math.isfinite(speed) and
            .3<speed<=STATIONARY_PARTIAL_VIEW_JITTER_SPEED_MPS and
            type(sigma) in (int,float) and math.isfinite(sigma) and
            0.<=sigma<=STATIONARY_PARTIAL_VIEW_JITTER_SIGMA_MPS)
        identity_grace_ns=(STATIONARY_PARTIAL_AXIS_E_GRACE_NS
            if phase_e_partial_view_bridge is True and partial_axis_sigma_gap
            else STATIONARY_IDENTITY_GRACE_NS)
        if (track.get('usable') is not False or track.get('missed') is not False or
                track.get('velocity_valid') is not False or
                type(frames) is not int or frames<previous.get('frames',20) or
                delta is None or not 0<=delta<=identity_grace_ns or
                len(numeric)!=7 or
                not all(type(x) in (int,float) and math.isfinite(x) for x in numeric) or
                not 0.<=age<=.6 or not (0.<=speed<=.3 or partial_view_centroid_jitter) or
                not (bounded_sigma or partial_axis_sigma_gap) or
                abs(length-previous['vehicle_length_model_m'])>.25 or
                abs(width-previous['vehicle_width_model_m'])>.25 or
                (lane and old_lane and lane!=old_lane)):
            continue
        heading_delta=abs(math.atan2(math.sin(heading-previous['heading_rad']),
            math.cos(heading-previous['heading_rad'])))
        if heading_delta>math.radians(10.):continue
        dx=center[0]-previous['center_xy'][0];dy=center[1]-previous['center_xy'][1]
        forward=abs(dx*math.cos(previous['heading_rad'])+
            dy*math.sin(previous['heading_rad']))
        lateral=abs(-dx*math.sin(previous['heading_rad'])+
            dy*math.cos(previous['heading_rad']))
        if (forward>previous['vehicle_length_model_m']/2+.3 or
                lateral>previous['vehicle_width_model_m']/2+.3):
            continue
        row=dict(id=track['id'],last_static_source_ns=previous['last_static_source_ns'],
            unknown_source_ns=source,grace_s=delta/1e9)
        if partial_axis_sigma_gap:
            row['uncertainty_basis']='RECENT_STATIC_ACTIVE_FIXED_BODY_PARTIAL_AXIS'
        elif partial_view_centroid_jitter:
            row['uncertainty_basis']='RECENT_STATIC_ACTIVE_FIXED_BODY_CENTROID_JITTER'
        output.append(row)
    return output


class DynamicPlanner(Static20Planner):
    def __init__(self,*args,traffic_provider,coverage_provider,input_admitter=None,entry_speed_kmh=None,lane_clearance_offsets_m=(0.,.2,.35,.5),reported_time_enabled=False,prediction_time_basis=SOURCE_CLOCK,approach_distance_m=APPROACH_M,maximum_clearance_offset_m=.6,independent_warmup_geometry=False,native_global_handoff_m=0.,refresh_prepared_geometry_during_follow=False,cached_observation_properties=False,native_lane_clearance_headroom_m=0.,stationary_body_envelope_enabled=False,measured_steering_recovery_tolerance_rad=0.,early_road_offset_entry=False,minimum_road_offset_transition_m=0.,road_offset_proof_speed_cap_kmh=0.,maximum_rear_traffic_speed_kmh=30.,mixed_traffic_normal_enabled=False,dynamic_avoid_speed_kmh=None,entry_command_speed_kmh=0.,obstacle_worker_cpu_affinity=(),**kwargs):
        self.obstacle_worker_cpu_affinity=tuple(obstacle_worker_cpu_affinity)
        if any(type(cpu)is not int or cpu<0
                for cpu in self.obstacle_worker_cpu_affinity):
            raise ValueError('D obstacle worker affinity invalid')
        if prediction_time_basis not in (SOURCE_CLOCK,*PHYSICAL_BASES):raise ValueError('Unsupported D prediction time basis')
        if prediction_time_basis in PHYSICAL_BASES and not reported_time_enabled:raise ValueError('Physical future requires reported-time current state')
        self.prediction_time_basis=prediction_time_basis
        if type(cached_observation_properties)is not bool:raise ValueError('D observation property reuse must be boolean')
        self.cached_observation_properties=cached_observation_properties
        if (isinstance(native_lane_clearance_headroom_m,bool) or
                not math.isfinite(native_lane_clearance_headroom_m) or
                not 0.<=native_lane_clearance_headroom_m<=.5):
            raise ValueError('E native lane clearance headroom outside supported domain')
        self.native_lane_clearance_headroom_m=native_lane_clearance_headroom_m
        if type(stationary_body_envelope_enabled)is not bool:
            raise ValueError('E stationary body envelope flag must be boolean')
        self.stationary_body_envelope_enabled=stationary_body_envelope_enabled
        if (isinstance(measured_steering_recovery_tolerance_rad,bool) or
                not math.isfinite(measured_steering_recovery_tolerance_rad) or
                not 0.<=measured_steering_recovery_tolerance_rad<=math.radians(.5)):
            raise ValueError('E measured steering recovery tolerance outside supported domain')
        self.measured_steering_recovery_tolerance_rad=measured_steering_recovery_tolerance_rad
        if type(early_road_offset_entry)is not bool:
            raise ValueError('E early road offset entry flag must be boolean')
        self.early_road_offset_entry=early_road_offset_entry
        if (isinstance(minimum_road_offset_transition_m,bool) or
                not math.isfinite(minimum_road_offset_transition_m) or
                not 0.<=minimum_road_offset_transition_m<=40.):
            raise ValueError('E minimum road offset transition outside supported domain')
        self.minimum_road_offset_transition_m=minimum_road_offset_transition_m
        if (isinstance(road_offset_proof_speed_cap_kmh,bool) or
                not math.isfinite(road_offset_proof_speed_cap_kmh) or
                not (road_offset_proof_speed_cap_kmh==0. or
                     3.<=road_offset_proof_speed_cap_kmh<=20.)):
            raise ValueError('E road offset proof speed cap outside supported domain')
        self.road_offset_proof_speed_cap_kmh=road_offset_proof_speed_cap_kmh
        if (isinstance(maximum_rear_traffic_speed_kmh,bool) or
                not math.isfinite(maximum_rear_traffic_speed_kmh) or
                not 30.<=maximum_rear_traffic_speed_kmh<=60.):
            raise ValueError('F maximum rear traffic speed outside supported domain')
        self.maximum_rear_traffic_speed_kmh=maximum_rear_traffic_speed_kmh
        if type(mixed_traffic_normal_enabled)is not bool:
            raise ValueError('F mixed traffic NORMAL selection must be boolean')
        self.mixed_traffic_normal_enabled=mixed_traffic_normal_enabled
        if type(refresh_prepared_geometry_during_follow)is not bool:raise ValueError('D follow geometry refresh must be boolean')
        self.refresh_prepared_geometry_during_follow=refresh_prepared_geometry_during_follow
        if (not math.isfinite(native_global_handoff_m) or
                not 0.<=native_global_handoff_m<=
                    MAXIMUM_NATIVE_HANDOFF_EXTENSION_M):
            raise ValueError('D native Global Path handoff support invalid')
        self.native_global_handoff_m=native_global_handoff_m
        if type(independent_warmup_geometry)is not bool:raise ValueError('D independent warmup geometry must be boolean')
        self.independent_warmup_geometry=independent_warmup_geometry
        if not math.isfinite(approach_distance_m) or not 4.<=approach_distance_m<=APPROACH_M:
            raise ValueError('D_INVALID_APPROACH_GEOMETRY')
        self.approach_distance_m=approach_distance_m
        if not 0.<=maximum_clearance_offset_m<=1.:raise ValueError('D lane clearance candidates outside supported domain')
        self.maximum_clearance_offset_m=maximum_clearance_offset_m
        self.reported_time_enabled=reported_time_enabled
        self.input_admitter=input_admitter;self.lateral_admission_allowed=True
        self._time_uncertainty_hold_active=False;self._time_uncertainty_hold_session=None
        self._time_uncertainty_hold_source_ns=None;self._time_uncertainty_validation_sources=[]
        self._time_uncertainty_hold_events=[]
        self._time_uncertainty_reacquisition_active=False
        self.lane_clearance_offsets_m=tuple(lane_clearance_offsets_m)
        if not self.lane_clearance_offsets_m or any(not 0.<=x<=maximum_clearance_offset_m for x in self.lane_clearance_offsets_m):raise ValueError('D lane clearance offsets outside supported bound')
        self._proposal_executor=None;self._proposal_future=None;self._proposal_generation=0;self._proposal_map_context=None
        self._raw_traffic_provider=traffic_provider
        self._mapped_physical_filter=None;self._mapped_traffic_cache=None
        self._mapped_full_refresh=None;self._mapped_fast_path_key=None
        self._mapped_force_key=None
        self._planning_transaction_value=None
        self.traffic_provider=self._mapped_traffic_value;self.coverage_provider=coverage_provider;self.dynamic=None;self.dynamic_debug={};self.dynamic_completed=0;self.dynamic_pose=None
        self._phase_f_longitudinal_recovery=None
        self._stationary_history_session=None;self._stationary_track_history={}
        self._d_path_corridor=None
        self._committed_static_traffic_envelope=None
        self._committed_static_traffic_session=None
        self._committed_static_alias_sources={}
        super().__init__(*args,**kwargs)
        dynamic_speed=(self.config.avoid_speed_kmh if
            dynamic_avoid_speed_kmh is None else dynamic_avoid_speed_kmh)
        if (isinstance(dynamic_speed,bool) or not math.isfinite(dynamic_speed)
                or not 3.<=dynamic_speed<=60.):
            raise ValueError('F dynamic overtake speed outside supported domain')
        self.dynamic_avoid_speed_kmh=float(dynamic_speed)
        self.entry_speed_kmh=entry_speed(self.dynamic_avoid_speed_kmh,
            min(18.,self.dynamic_avoid_speed_kmh) if entry_speed_kmh is None
            else entry_speed_kmh)
        command_speed=(self.entry_speed_kmh if entry_command_speed_kmh==0.
            else entry_command_speed_kmh)
        if (isinstance(command_speed,bool) or not math.isfinite(command_speed)
                or not 3.<=command_speed<=self.entry_speed_kmh):
            raise ValueError('F entry command speed outside certified entry envelope')
        self.entry_command_speed_kmh=float(command_speed)
        self.normal_guard=CachedNormalSafetyPlanner.from_existing(self.normal_guard)
        road=getattr(self.network,'road_corridor',None)
        self._static_history_filter=(None if road is None else
            DrivableStaticHistoryFilter(road,
                self.config.obstacle_margin_m+
                self.config.tracking_limit_m+
                self.config.observation_padding_m,
                worker_cpu_affinity=self.obstacle_worker_cpu_affinity))
        self.normal_guard.occupancy=SceneMemory(self.traffic_provider,
            cached_observation_properties=self.cached_observation_properties,
            static_history_filter=self._static_history_filter)
        static_support=(self._static_history_filter._support.wkb
            if self._static_history_filter is not None else None)
        self._proposal_executor=ProcessPoolExecutor(max_workers=1,
            mp_context=get_context('spawn'),initializer=initialize,
            initargs=(copy(self),self.obstacle_worker_cpu_affinity,
                static_support))
        self._proposal_warmup=self._proposal_executor.submit(os.getpid)
        if self._static_history_filter is not None:
            # Current raw occupancy remains in the owner process.  Only the
            # expensive surveyed-road predicate used to maintain temporal
            # static history runs independently of fresh safety output.
            self._static_history_filter.start_async(self._proposal_executor)
    def _actual_curvature_admissible(self,actual_curvature):
        if super()._actual_curvature_admissible(actual_curvature):return True
        tolerance=self.measured_steering_recovery_tolerance_rad
        if tolerance<=0. or not math.isfinite(actual_curvature):return False
        measured_angle=abs(math.atan(actual_curvature*self.config.wheelbase_m))
        command_limit=(self.config.max_wheel_angle_rad*
            self.config.max_front_steer_normalized)
        if measured_angle>command_limit+tolerance:return False
        self._entry_context['measured_steering_recovery']=dict(
            actual_curvature_m_inv=actual_curvature,
            measured_wheel_angle_rad=measured_angle,
            command_limit_rad=command_limit,
            tolerance_rad=tolerance,
            unmodified_rollout=True)
        return True
    def close(self):
        super().close()
        if self._static_history_filter is not None:
            self._static_history_filter.close()
        if self._proposal_executor is not None:self._proposal_executor.shutdown(wait=True,cancel_futures=True)
    def __getstate__(self):
        state=super().__getstate__();state['traffic_provider']=None;state['_raw_traffic_provider']=None;state['_mapped_physical_filter']=None;state['_mapped_traffic_cache']=None;state['coverage_provider']=None;state['input_admitter']=None;state['dynamic']=None;state['_proposal_executor']=None;state['_proposal_future']=None;state['_proposal_warmup']=None;state['_proposal_map_context']=None;state['_stationary_history_session']=None;state['_stationary_track_history']={};state['_phase_f_longitudinal_recovery']=None;state['_static_history_filter']=None;state['_planning_transaction_value']=None;state['_committed_static_traffic_envelope']=None;state['_committed_static_traffic_session']=None;state['_committed_static_alias_sources']={}
        return state
    def _mapped_traffic_value(self):
        began=time.perf_counter()
        pinned=getattr(self,'_planning_transaction_value',None)
        if pinned is not None:
            timing=dict(getattr(self,'_last_mapped_filter_timing_ms',{}))
            timing.update(transaction_snapshot_reused=True,
                transaction_source_ns=pinned.get('source_stamp_ns')
                    if isinstance(pinned,dict) else None,
                transaction_provider_ms=(time.perf_counter()-began)*1000.)
            self._last_mapped_filter_timing_ms=timing
            return pinned
        value=self._raw_traffic_provider()
        source=value.get('source_stamp_ns') if isinstance(value,dict) else None
        session=value.get('tracker_session_id') if isinstance(value,dict) else None
        cached=getattr(self,'_mapped_traffic_cache',None)
        if cached is not None and cached[0:2]==(session,source):return cached[2]
        classifier=self._mapped_physical_classifier()
        occupancy=getattr(getattr(self,'normal_guard',None),'occupancy',None)
        vehicles=getattr(occupancy,'vehicles',{})
        historical_records=tuple(record for record in vehicles.values()
            if isinstance(record,dict) and
            record.get('motion')=='UNKNOWN' and
            record.get('ever_velocity_valid') is False and
            record.get('ever_classified_actor') is False and
            record.get('mapped_physical_infrastructure_raw_only') is not True)
        key=(session,source)
        last=getattr(self,'_mapped_full_refresh',None)
        force=getattr(self,'_mapped_force_key',None)==key
        source_age_s=((time.time_ns()-source)/1e9
            if type(source) is int else math.inf)
        # Current raw geometry and retained SceneMemory already own immediate
        # collision safety.  In ordinary NORMAL, an unclassified STATIC or
        # UNKNOWN hypothesis cannot authorize a lateral maneuver.  Therefore
        # the map-wide C3 maintenance pass is needed only when a current or
        # retained candidate reaches the path corridor (the demand gate below)
        # or a genuine motion hypothesis needs traffic reasoning.  Deferring
        # an off-corridor UNKNOWN keeps it in collision memory, so this grants
        # no free space and removes no safety predicate.
        tracks=value.get('tracks',()) if isinstance(value,dict) else ()
        traffic_hypothesis=any(isinstance(track,dict) and (
            track.get('motion')=='MOVING' or
            track.get('ever_velocity_valid') is True or
            track.get('ever_classified_actor') is True)
            for track in tracks)
        raw_only_normal=(isinstance(value,dict) and
            getattr(self,'dynamic',None) is None and
            getattr(self,'state','NORMAL')=='NORMAL' and
            not traffic_hypothesis)
        if raw_only_normal and not force:
            timing=dict(early='RAW_ONLY_NORMAL_ON_DEMAND',
                source_age_s=source_age_s,
                historical_record_count=len(historical_records),
                raw_collision_geometry_preserved=True,
                retained_history_preserved=True,
                conflict_forces_same_source_full_refresh=True,
                total=(time.perf_counter()-began)*1000.)
            self._last_mapped_filter_timing_ms=timing
            self._mapped_fast_path_key=key
            self._mapped_traffic_cache=(session,source,value)
            return value
        # First run only the current-source classifier.  Most K-City false
        # passenger births sit on a loader-pinned closed C3 island, whose
        # exact current proof can also resolve the retained SceneMemory row.
        # Reuse SceneMemory's own predicate before asking for the map-wide
        # line scan.  Any record that is not independently island-proved falls
        # back to the unchanged historical run path below.
        filtered=classifier.filter_snapshot(value)
        initial_ms=(time.perf_counter()-began)*1000.
        historical_island_resolved=False
        historical_runs_reused=False
        if historical_records:
            scene=(value.get('observation_scene',{})
                if isinstance(value,dict) else {})
            proof=(filtered.get('mapped_physical_infrastructure_nontraffic',{})
                if isinstance(filtered,dict) else {})
            historical_island_resolved=\
                historical_unknowns_resolved_by_current_islands(
                    historical_records,proof,source,
                    scene.get('points') if isinstance(scene,dict) else None,
                    self.config.observation_padding_m)
            if not historical_island_resolved:
                # If the current-source pass already needed the complete line
                # scan, its accepted runs are byte-for-byte the runs the
                # historical pass would recompute for this same immutable
                # source.  Promote only their decoder scope.  Missing proof
                # or an island-only pass still falls back to the unchanged
                # fail-closed historical scan.
                accepted_runs=proof.get('accepted_runs') if isinstance(
                    proof,dict) else None
                from .mapped_infrastructure import BASIS as mapped_basis
                if (isinstance(accepted_runs,list) and accepted_runs and
                        proof.get('basis')==mapped_basis and
                        proof.get('source_ns')==source and
                        proof.get('raw_collision_points_preserved') is True and
                        proof.get('mapped_current_raw_collision_preserved') is True and
                        proof.get('c3_physical_hard_gate_preserved') is True):
                    proof=dict(proof,
                        historical_unknown_runs_requested=True)
                    filtered=dict(filtered,
                        mapped_physical_infrastructure_nontraffic=proof)
                    historical_runs_reused=True
                else:
                    filtered=classifier.filter_snapshot(
                        value,require_historical_runs=True)
        timing=dict(getattr(classifier,'timing_ms',{}))
        timing['initial_filter_and_setup']=initial_ms
        timing['historical_record_count']=len(historical_records)
        timing['historical_island_resolved']=historical_island_resolved
        timing['historical_runs_reused']=historical_runs_reused
        timing['total']=(time.perf_counter()-began)*1000.
        self._last_mapped_filter_timing_ms=timing
        if raw_only_normal:self._mapped_full_refresh=key
        self._mapped_fast_path_key=None
        if force:self._mapped_force_key=None
        self._mapped_traffic_cache=(session,source,filtered)
        return filtered
    def _mapped_physical_classifier(self):
        classifier=getattr(self,'_mapped_physical_filter',None)
        if classifier is None:
            from .mapped_infrastructure import MappedPhysicalInfrastructureFilter
            classifier=MappedPhysicalInfrastructureFilter(self.network,self.body,
                band_m=self.config.tracking_limit_m+
                    self.config.obstacle_margin_m)
            self._mapped_physical_filter=classifier
        return classifier
    def _single_physical_face_margin_proof(self,piece):
        return self._mapped_physical_classifier().\
            single_physical_face_margin_proof(
                piece,self.config.observation_padding_m)
    def _unconditioned_moving_paired_raw_proof(self,track,source,
            current_piece_keys):
        return self._mapped_physical_classifier().\
            unconditioned_moving_paired_raw_proof(
                track,source,current_piece_keys)
    def _retry_mapped_normal_conflict(self):
        value=self._raw_traffic_provider()
        if not isinstance(value,dict):return False
        key=(value.get('tracker_session_id'),value.get('source_stamp_ns'))
        if getattr(self,'_mapped_fast_path_key',None)!=key:return False
        self._mapped_force_key=key;self._mapped_traffic_cache=None
        return True
    def _raw_normal_corridor_candidate(self,reference,groups):
        """Conservative, allocation-light demand gate for C3 classification.

        The gate grants no free space and changes no collision threshold.  It
        only decides whether the current raw-only source should receive its
        expensive mapped-infrastructure annotations *before* the full NORMAL
        safety pass.  Axis-aligned segment envelopes use a circle containing
        the whole body plus every unchanged raw-padding/clearance margin, so a
        false result cannot exclude a body or reference-distance candidate.
        False positives merely run the existing classifier early.
        """
        if len(reference)<2 or not groups:return False
        try:
            body_radius=max(math.hypot(float(point[0]),float(point[1]))
                for point in self.body.polygon(0.,0.,0.))
            radius=(body_radius+self.config.observation_padding_m+
                max(self.config.obstacle_margin_m,
                    self.config.reference_clearance_m)+1e-6)
            segments=tuple((min(float(a[0]),float(b[0]))-radius,
                min(float(a[1]),float(b[1]))-radius,
                max(float(a[0]),float(b[0]))+radius,
                max(float(a[1]),float(b[1]))+radius)
                for a,b in zip(reference,reference[1:]))
            for group in groups:
                xs=[float(point[0]) for point in group]
                ys=[float(point[1]) for point in group]
                if not xs or not ys:return True
                x0,x1=min(xs),max(xs);y0,y1=min(ys),max(ys)
                if any(x1>=sx0 and x0<=sx1 and y1>=sy0 and y0<=sy1
                        for sx0,sy0,sx1,sy1 in segments):
                    return True
            return False
        except (TypeError,ValueError,IndexError,OverflowError):
            # Malformed geometry is rejected by the unchanged planner input
            # gates.  It must not suppress a classifier that might otherwise
            # provide conservative physical-infrastructure provenance.
            return True
    def _retained_normal_corridor_candidate(self,reference):
        """Demand mapped maintenance only for retained UNKNOWN near NORMAL.

        The check is the same conservative body-radius AABB gate as current
        raw input.  A malformed retained shape requests the original full
        classifier; a clear result merely leaves that exact retained solid in
        SceneMemory for the unchanged collision and visibility predicates.
        """
        occupancy=getattr(getattr(self,'normal_guard',None),'occupancy',None)
        records=getattr(occupancy,'vehicles',{}).values()
        groups=[]
        try:
            for record in records:
                if (not isinstance(record,dict) or
                        record.get('motion')!='UNKNOWN' or
                        record.get('ever_velocity_valid') is True or
                        record.get('ever_classified_actor') is True or
                        record.get('mapped_physical_infrastructure_raw_only') is True):
                    continue
                shape=record.get('shape')
                if shape is None:return True
                x0,y0,x1,y1=shape.bounds
                groups.append(((x0,y0),(x1,y0),(x1,y1),(x0,y1)))
        except (TypeError,ValueError,AttributeError):
            return True
        return self._raw_normal_corridor_candidate(reference,groups)
    def _prepare_mapped_normal_view(self,reference,groups,value):
        """Run mapped classification only for a current/retained corridor hit."""
        if self.dynamic is not None or self.state!='NORMAL':return value
        key=(value.get('tracker_session_id'),value.get('source_stamp_ns')) \
            if isinstance(value,dict) else (None,None)
        if (getattr(self,'_mapped_fast_path_key',None)!=key or
                not (self._raw_normal_corridor_candidate(reference,groups) or
                     self._retained_normal_corridor_candidate(reference))):
            return value
        if not self._retry_mapped_normal_conflict():return value
        return self.traffic_provider()
    def reset(self):
        self._proposal_generation=getattr(self,'_proposal_generation',0)+1
        pending=getattr(self,'_proposal_future',None)
        if pending is not None:pending.cancel()
        self._proposal_future=None
        super().reset();self.dynamic=None;self.dynamic_debug={};self.dynamic_completed=0;self.dynamic_pose=None
        self._d_path_corridor=None
        self._time_uncertainty_hold_active=False;self._time_uncertainty_hold_session=None
        self._time_uncertainty_hold_source_ns=None;self._time_uncertainty_validation_sources=[]
        self._time_uncertainty_reacquisition_active=False
        self._phase_f_longitudinal_recovery=None
        self._mapped_traffic_cache=None
        self._mapped_full_refresh=None;self._mapped_fast_path_key=None
        self._mapped_force_key=None
        self._planning_transaction_value=None
        self._committed_static_traffic_envelope=None
        self._committed_static_traffic_session=None
        self._committed_static_alias_sources={}
        self._stationary_history_session=None;self._stationary_track_history={}
        if getattr(self,'normal_guard',None) is not None:
            self.normal_guard.occupancy=SceneMemory(self.traffic_provider,
                cached_observation_properties=getattr(
                    self,'cached_observation_properties',False),
                static_history_filter=getattr(
                    self,'_static_history_filter',None))

    def _run_static_plan(self,reference,groups,pose,value,route_waypoints,kwargs):
        """Run B/E and freeze its obstacle body only when ENTRY commits."""
        previous=self.state
        result=super().plan(reference,groups,pose,
            route_waypoints=route_waypoints,**kwargs)
        committed=('AVOID_ENTRY','AVOID_HOLD','RETURN')
        if self.dynamic is None and self.state in committed:
            if (previous not in committed or
                    self._committed_static_traffic_envelope is None):
                self._committed_static_traffic_envelope=\
                    committed_static_traffic_envelope(self._hazards)
                self._committed_static_traffic_session=\
                    value.get('tracker_session_id')
                self._committed_static_alias_sources={}
        elif self.dynamic is None:
            self._committed_static_traffic_envelope=None
            self._committed_static_traffic_session=None
            self._committed_static_alias_sources={}
        return result

    def _committed_static_owned_ids(self,tracks,value):
        """Return bounded aliases without removing any collision geometry."""
        envelope=getattr(self,'_committed_static_traffic_envelope',None)
        session=value.get('tracker_session_id');source=value.get('source_stamp_ns')
        if (self.dynamic is not None or
                self.state not in ('AVOID_ENTRY','AVOID_HOLD','RETURN') or
                envelope is None or session!=getattr(
                    self,'_committed_static_traffic_session',None) or
                type(source) is not int):
            return set()
        aliases=getattr(self,'_committed_static_alias_sources',None)
        if not isinstance(aliases,dict):
            aliases={};self._committed_static_alias_sources=aliases
        current_ids=set();owned=set()
        for track in tracks:
            identity=track.get('id')
            if type(identity) is not int:continue
            current_ids.add(identity)
            if track.get('motion') not in ('UNKNOWN','MOVING'):continue
            if committed_static_track_is_owned(track,envelope,source):
                observed=track.get('observed_ns')
                aliases[identity]=observed
                owned.add(identity)
            else:
                # A current face outside (or without valid fresh geometry)
                # revokes ownership immediately; a real mover cannot inherit
                # the grace period of an earlier in-envelope fragment.
                aliases.pop(identity,None)
        for identity,observed in tuple(aliases.items()):
            if (type(observed) is not int or
                    not 0<=source-observed<=600_000_000):
                aliases.pop(identity,None)
            elif identity not in current_ids:
                owned.add(identity)
        if owned:
            self.dynamic_debug['committed_static_track_ownership']=dict(
                track_ids=sorted(owned),tracker_session_id=session,
                source_ns=source,basis='RAW_FOOTPRINT_COVERED_BY_FROZEN_ENTRY_BODY',
                support_tolerance_m=.6,
                current_raw_collision_safety_preserved=True)
        return owned

    def _committed_static_retained_owned_ids(self,records,value):
        """Match only fresh retained shapes inside the frozen static body."""
        envelope=getattr(self,'_committed_static_traffic_envelope',None)
        session=value.get('tracker_session_id');source=value.get('source_stamp_ns')
        if (self.dynamic is not None or
                self.state not in ('AVOID_ENTRY','AVOID_HOLD','RETURN') or
                envelope is None or session!=getattr(
                    self,'_committed_static_traffic_session',None) or
                type(source) is not int):
            return set()
        owned=set()
        for name,record in records:
            if (not isinstance(name,tuple) or len(name)!=2 or
                    name[0]!=session or type(name[1]) is not int or
                    record.get('motion') not in ('UNKNOWN','MOVING')):
                continue
            observed=record.get('observed_ns');shape=record.get('shape')
            if (type(observed) is not int or
                    not 0<=source-observed<=600_000_000 or
                    shape is None):
                continue
            try:
                if (not shape.is_empty and shape.is_valid and
                        envelope.covers(shape)):
                    owned.add(name[1])
            except (AttributeError,TypeError,ValueError,ShapelyError):
                continue
        return owned

    def _committed_static_stale_unknown_ids(self,tracks,value):
        """Retire expired traffic labels already contained by static ENTRY.

        This never makes stale tracking fresh and never removes its raw
        collision solid.  It only prevents the tracker's bounded 0.6--1.2 s
        missed-row retention from being interpreted as a new traffic actor
        after the 0.6 s freshness contract has already expired.
        """
        envelope=getattr(self,'_committed_static_traffic_envelope',None)
        session=value.get('tracker_session_id');source=value.get('source_stamp_ns')
        if (self.dynamic is not None or
                self.state not in ('AVOID_ENTRY','AVOID_HOLD','RETURN') or
                envelope is None or session!=getattr(
                    self,'_committed_static_traffic_session',None) or
                type(source) is not int):
            return set()
        retired=set()
        for track in tracks:
            age=track.get('age_s');identity=track.get('id')
            if (track.get('motion')!='UNKNOWN' or
                    track.get('missed') is not True or
                    track.get('usable') is not False or
                    track.get('velocity_valid') is not False or
                    type(identity) is not int or isinstance(age,bool) or
                    not isinstance(age,(int,float)) or not math.isfinite(age) or
                    not .6<age<=1.2):
                continue
            shape=_exact_track_raw_shape(track,0.)
            if shape is None:continue
            try:
                if envelope.covers(shape):retired.add(identity)
            except (AttributeError,TypeError,ValueError,ShapelyError):
                continue
        return retired
    def _stationary_continuity(self,value,tracks,stable_ids):
        session=value.get('tracker_session_id');source=value.get('source_stamp_ns')
        if getattr(self,'_stationary_history_session',None)!=session:
            self._stationary_history_session=session;self._stationary_track_history={}
        history=getattr(self,'_stationary_track_history',{})
        history_grace_ns=(STATIONARY_PARTIAL_AXIS_E_GRACE_NS
            if getattr(self,'stationary_body_envelope_enabled',False)
            else STATIONARY_IDENTITY_GRACE_NS)
        if type(source) is int:
            history={identity:row for identity,row in history.items()
                if type(row.get('last_static_source_ns')) is int and
                0<=source-row['last_static_source_ns']<=history_grace_ns}
        else:history={}
        for track in tracks:
            identity=track.get('id')
            if track.get('motion')=='MOVING':history.pop(identity,None)
            if identity in stable_ids:
                snapshot=stationary_identity_snapshot(track,session)
                if snapshot is not None:history[identity]=snapshot
        self._stationary_track_history=history
        return stationary_identity_continuity(tracks,history,session,
            phase_e_partial_view_bridge=getattr(
                self,'stationary_body_envelope_enabled',False))
    def _result(self,*args,**kwargs):
        result=super()._result(*args,**kwargs)
        result.update(phase_d_implementation_sha256=implementation_sha256(),dynamic_debug=self.dynamic_debug,dynamic_completed=self.dynamic_completed,collision_solids_never_removed=True)
        if self.dynamic is not None:result['selected_strategy']='DYNAMIC_OVERTAKE'
        return result
    def stop(self,reason):
        if getattr(self,'dynamic',None) is not None:
            self.dynamic_debug['stop_validation_context']=dict(getattr(self,'_collision_context',{}))
        return super().stop(reason)
    def begin_time_uncertainty_hold(self,reason,source_ns,session):
        """Close motion without discarding an already committed D path.

        This never admits an uncertain time estimate.  A new failing source
        resets all recovery progress and advances the validation watermark.
        """
        if self.dynamic is None:return False
        source_ns=source_ns if type(source_ns)is int else None
        changed=(not self._time_uncertainty_hold_active
            or session!=self._time_uncertainty_hold_session)
        self._time_uncertainty_hold_active=True
        self._time_uncertainty_reacquisition_active=True
        self._time_uncertainty_hold_session=session
        if (source_ns is not None and (self._time_uncertainty_hold_source_ns is None
                or source_ns>self._time_uncertainty_hold_source_ns)):
            self._time_uncertainty_hold_source_ns=source_ns
        self._time_uncertainty_validation_sources=[]
        event=dict(kind='hold',reason=reason,source_ns=source_ns,session=session,
                   zero_speed_required=True,precision_limit_unchanged=.15)
        if changed or not self._time_uncertainty_hold_events or self._time_uncertainty_hold_events[-1]!=event:
            self._time_uncertainty_hold_events.append(event)
            del self._time_uncertainty_hold_events[:-16]
        return True
    def validate_time_uncertainty_recovery(self,source_ns,session,
            recovery_validation_sources=None,now_ns=None):
        """Require three newer sources that passed the unchanged time gate.

        The owner calls this method only after ``active_time_rejection`` has
        accepted the current original source with the existing 0.15 precision
        limit.  Requiring Ego to be stationary here is a deadlock: the
        kinematic estimator intentionally grants no estimate at zero speed.
        Motion nevertheless remains closed through this validation cycle, and
        the following plan must pass every live gate before the post-HOLD
        steering-reacquisition cap can publish a positive target.
        """
        if not self._time_uncertainty_hold_active:return True
        if type(source_ns)is not int or session!=self._time_uncertainty_hold_session:
            return False
        sources=(source_ns,)
        if recovery_validation_sources is not None:
            if (type(now_ns)is not int or not isinstance(recovery_validation_sources,list)
                    or len(recovery_validation_sources)!=3):return False
            checked=[]
            for row in recovery_validation_sources:
                if not isinstance(row,dict):return False
                proof_source=row.get('source_ns');rate=row.get('rate');std=row.get('rate_std')
                if (type(proof_source)is not int or proof_source>source_ns
                        or not -.05<=(now_ns-proof_source)/1e9<=.6
                        or not 0.<=(source_ns-proof_source)/1e9<=.6
                        or row.get('basis')!=KINEMATIC_TIME_BASIS
                        or row.get('uncertainty_model')!=KINEMATIC_LONG_WINDOW
                        or type(rate)not in (int,float)or not math.isfinite(rate)
                        or not .2<=rate<=2.
                        or type(std)not in (int,float)or not math.isfinite(std)
                        or not 0.<=std<=.15):return False
                checked.append(proof_source)
            if any(b<=a for a,b in zip(checked,checked[1:])):return False
            sources=tuple(checked)
        accepted=False
        for candidate in sources:
            if (self._time_uncertainty_hold_source_ns is not None
                    and candidate<=self._time_uncertainty_hold_source_ns):continue
            self._time_uncertainty_hold_source_ns=candidate
            self._time_uncertainty_validation_sources.append(candidate)
            del self._time_uncertainty_validation_sources[:-3]
            accepted=True
        if not accepted:return False
        if len(self._time_uncertainty_validation_sources)<3:return False
        self._time_uncertainty_hold_active=False
        self._time_uncertainty_hold_events.append(dict(
            kind='released',source_ns=source_ns,session=session,
            validation_sources=list(self._time_uncertainty_validation_sources),
            validation_basis=('EXACT_EGO_SOURCE_BUNDLE'
                if recovery_validation_sources is not None else 'CURRENT_TRACKING_SOURCES'),
            current_time_gate_passed=True,
            full_planning_validation_still_required=True,
            precision_limit_unchanged=.15))
        del self._time_uncertainty_hold_events[:-16]
        return True
    def time_uncertainty_hold_snapshot(self):
        return dict(active=self._time_uncertainty_hold_active,
            session=self._time_uncertainty_hold_session,
            source_ns=self._time_uncertainty_hold_source_ns,
            validation_sources=list(self._time_uncertainty_validation_sources),
            required_distinct_valid_sources=3,
            recovery_validation_basis='EXACT_EGO_SOURCES_USING_UNCHANGED_LONG_WINDOW',
            events=list(self._time_uncertainty_hold_events),
            current_time_gate_required=True,
            steering_reacquisition_active=self._time_uncertainty_reacquisition_active,
            steering_reacquisition_speed_cap_kmh=TIME_HOLD_REACQUISITION_SPEED_KMH,
            target_speed_kmh=0.,precision_limit_unchanged=.15,
            committed_path_preserved=True)
    def _time_uncertainty_hold_result(self,reason):
        self.dynamic_debug=dict(getattr(self,'dynamic_debug',{}))
        self.dynamic_debug.update(kinematic_time_ready=False,
            kinematic_time_hold=self.time_uncertainty_hold_snapshot(),
            decision=self.state,reason=reason)
        result=self._result(self.dynamic['points'],speed_cap=0.)
        result.update(reason=reason,kinematic_time_hold=True,
                      kinematic_time_precision_limit=.15)
        return result
    def _inflate(self,points,margin):
        return exact_inflate(points,margin)
    def _rollout(self,*args,**kwargs):
        # Only the D validation copy is accelerated. The actual Control node
        # and completed A/B implementations retain their original PP object.
        original=self.pp;self.pp=PreparedPurePursuit(original)
        limit=getattr(self,'_d_command_limit',None)
        if limit is not None:self.pp=BoundedPurePursuit(self.pp,limit)
        try:return super()._rollout(*args,**kwargs)
        finally:self.pp=original
    def _dynamic_rollout(self,points,pose,speed,actual_curvature,obstacles,
            validation_speed_floor_kmh=None):
        previous=getattr(self,'_d_command_limit',None)
        floor=(self._dynamic_speed() if validation_speed_floor_kmh is None
               else validation_speed_floor_kmh)
        self._d_command_limit=command_limit(speed,floor,self.pp.wheelbase_m,
            self.pp.max_wheel_angle_rad,self.config.max_front_steer_normalized)
        original=self.pp;self.pp=VectorPreparedPurePursuit(original)
        previous_bounds=getattr(self,'_d_rollout_collision_bounds',None)
        bounds=RolloutCollisionBounds(obstacles);self._d_rollout_collision_bounds=bounds
        try:return dynamic_rollout(self,points,pose,speed,actual_curvature,
            obstacles,validation_speed_floor_kmh=validation_speed_floor_kmh)
        finally:
            self.pp=original;self._d_command_limit=previous
            self._d_rollout_collision_bounds=previous_bounds
            if isinstance(getattr(self,'dynamic_debug',None),dict):
                self.dynamic_debug['rollout_collision_work']=bounds.diagnostics()
                certificate=getattr(self,'_d_path_corridor',None)
                if certificate is not None:
                    self.dynamic_debug['rollout_map_certificate']=certificate.diagnostics()

    def _install_path_corridor(self,points):
        """Install an optimization certificate after exact path safety passed."""
        try:self._d_path_corridor=CertifiedPathCorridor(self,points)
        except (AttributeError,TypeError,ValueError,ArithmeticError,ShapelyError):
            self._d_path_corridor=None

    def _body_safety(self,first,second,obstacles,*,prepared=None):
        certificate=getattr(self,'_d_path_corridor',None)
        if self._check_phase=='PP_ROLLOUT' and certificate is not None:
            geometry=self._body_geometry(first,second) if prepared is None else prepared
            if certificate.covers(self,geometry):
                # The certified tube replaces immutable map/boundary work
                # only.  Every current LiDAR obstacle is still checked by the
                # unchanged owner method and rollout collision bounds.
                return self._obstacle_safety(first,second,obstacles,
                    prepared=geometry)
        return super()._body_safety(first,second,obstacles,prepared=prepared)
    def _validate_live_rollout(self,path,pose,speed,actual_curvature,obstacles,
            *,force_reacquisition_cap=False):
        """Validate full speed, or a strictly capped post-HOLD reacquisition.

        Only the delay-compensated PP tracking rejection may use the capped
        retry.  Every other rejection remains terminal, and the same 0.15 m
        tracking/body/steering gates run again at the exact commanded cap.
        """
        reason=self._dynamic_rollout(path,pose,speed,actual_curvature,obstacles)
        reacquiring=getattr(self,'_time_uncertainty_reacquisition_active',False)
        if not reason:
            if reacquiring and force_reacquisition_cap:
                cap=min(TIME_HOLD_REACQUISITION_SPEED_KMH,
                        self._dynamic_speed())
                low_reason=self._dynamic_rollout(
                    path,pose,speed,actual_curvature,obstacles,
                    validation_speed_floor_kmh=cap)
                self.dynamic_debug['tracking_reacquisition']=dict(
                    active=True,
                    full_speed_rejection='',
                    low_speed_time_reacquisition=True,
                    measured_speed_kmh=speed,
                    native_time_release_speed_kmh=
                        TIME_HOLD_REACQUISITION_RELEASE_SPEED_KMH,
                    validated_speed_cap_kmh=cap,
                    capped_validation_reason=low_reason,
                    actual_tracking_limit_m=self.config.tracking_limit_m,
                    precision_limit_unchanged=.15,
                    committed_path_preserved=True)
                if low_reason:return low_reason,None
                return '',cap
            if reacquiring:
                # Rollout success alone is not a complete reacquisition.  In
                # particular, a traffic prediction can still reject this
                # exact source.  Keep the zero-motion recovery ownership until
                # every live planning gate has passed in the owner thread.
                self.dynamic_debug['tracking_reacquisition']=dict(
                    active=True,full_speed_rollout_ready=True,
                    full_planning_validation_pending=True,
                    actual_tracking_limit_m=self.config.tracking_limit_m,
                    precision_limit_unchanged=.15,
                    committed_path_preserved=True)
            return '',None
        if reason!='TRACKING_ERROR' or not reacquiring:return reason,None
        full_context=dict(getattr(self,'_collision_context',{}))
        cap=min(TIME_HOLD_REACQUISITION_SPEED_KMH,self._dynamic_speed())
        low_reason=self._dynamic_rollout(path,pose,speed,actual_curvature,
            obstacles,validation_speed_floor_kmh=cap)
        low_context=dict(getattr(self,'_collision_context',{})) if low_reason else {}
        self.dynamic_debug['tracking_reacquisition']=dict(
            active=True,full_speed_rejection=reason,
            full_speed_context=full_context,validated_speed_cap_kmh=cap,
            capped_validation_reason=low_reason,
            capped_validation_context=low_context,
            actual_tracking_limit_m=self.config.tracking_limit_m,
            precision_limit_unchanged=.15,
            committed_path_preserved=True)
        if low_reason:return low_reason,None
        self._collision_context={}
        return '',cap
    def _complete_time_uncertainty_reacquisition(self):
        if not self._time_uncertainty_reacquisition_active:return
        self._time_uncertainty_reacquisition_active=False
        self._time_uncertainty_hold_events.append(dict(
            kind='steering_reacquired',
            source_ns=self._time_uncertainty_hold_source_ns,
            session=self._time_uncertainty_hold_session,
            full_speed_validation=True,
            full_planning_validation=True,
            live_prediction_ready=True,
            precision_limit_unchanged=.15))
        del self._time_uncertainty_hold_events[:-16]
        proof=self.dynamic_debug.setdefault('tracking_reacquisition',{})
        proof.update(active=False,full_speed_rollout_ready=True,
            full_planning_validation_pending=False,
            full_planning_validation_complete=True,
            live_prediction_ready=True)
    def _live_traffic_reacquisition_hold_result(self,path,risk):
        """Stop on a transient post-time-HOLD prediction without blocking.

        The current path remains committed and motion remains closed.  A
        newer source must rerun the unchanged map, obstacle, rollout and
        traffic gates before reacquisition can complete.
        """
        reason='D_LIVE_TRAFFIC_REACQUISITION_HOLD'
        proof=self.dynamic_debug.setdefault('tracking_reacquisition',{})
        proof.update(active=True,full_planning_validation_pending=True,
            live_prediction_ready=False,live_prediction_reason=risk.get('reason'),
            zero_speed_required=True,committed_path_preserved=True,
            precision_limit_unchanged=.15)
        self.dynamic_debug.update(decision=self.state,reason=reason,
            kinematic_time_ready=True,
            kinematic_time_hold=self.time_uncertainty_hold_snapshot())
        result=self._result(path,speed_cap=0.)
        result.update(reason=reason,kinematic_time_hold=True,
            kinematic_time_precision_limit=.15)
        return result
    def _obstacle_safety(self,first,second,obstacles,*,prepared=None):
        original=super()._obstacle_safety
        bounds=getattr(self,'_d_rollout_collision_bounds',None)
        if bounds is None:return original(first,second,obstacles,prepared=prepared)
        return bounds.evaluate(self,first,second,obstacles,prepared,original)
    def _follow(self,reference,groups,pose,kwargs,lead=None,
            reason='D_TRACK_WARMUP',native_clear=False,normal_clear=False):
        normal=self.normal_guard.plan(reference,groups,pose,**kwargs)
        self.dynamic_debug['normal_follow_safety']=normal.get('phase_a_normal_safety',{})
        self.dynamic_debug['normal_scene_memory_timing_ms']=dict(
            getattr(self.normal_guard.occupancy,'timing_ms',{}))
        self.dynamic_debug['normal_safety_timing_ms']=dict(
            getattr(self.normal_guard,'timing_ms',{}))
        self.dynamic_debug['mapped_filter_timing_ms']=dict(
            getattr(self,'_last_mapped_filter_timing_ms',{}))
        self.dynamic_debug['normal_follow_distance_context']=dict(getattr(self.normal_guard,'_distance_context',{}))
        if normal['blocked']:
            self.dynamic_debug['normal_follow_failure_context']=dict(
                normal.get('failure_context',{}))
            return self.stop('D_FOLLOW_'+normal['reason'])
        if lead is None:
            # The Phase A normal guard already converts every current or
            # retained raw conflict into its conservative braking cap.  A raw
            # polygon alone is not a measured vehicle and must not also be
            # promoted to F's six-metre vehicle headway rule.  That duplicate
            # classification made an old UNKNOWN polygon at A428 alternate a
            # safe 3.1 km/h crawl with a zero command forever.  A genuine
            # current-source lead still enters the branch below and retains
            # the unchanged stationary-lead headway cap.
            # A current/retained traffic hypothesis proved wholly behind Ego
            # must still keep lateral planning closed, but it is not a forward
            # speed hazard.  Phase F therefore leaves longitudinal speed to
            # the unchanged NORMAL curvature/conflict/visibility cap instead
            # of imposing the old 5/30 km/h traffic warmup limits.  Missing
            # geometry, any forward uncertainty, disarmed operation and D/E
            # continue through the existing conservative caps.
            normal_clear=bool(normal_clear and
                getattr(self,'mixed_traffic_normal_enabled',False) and
                kwargs.get('motion_authorized',False))
            cap=(None if normal_clear else
                self._dynamic_speed() if native_clear else 5.)
            if normal_clear:
                self.dynamic_debug['phase_f_behind_traffic_normal_speed']=dict(
                    basis='CURRENT_AND_RETAINED_TRAFFIC_STRICTLY_BEHIND_EGO',
                    lateral_planning_enabled=False,
                    normal_safety_speed_cap_unchanged=True,
                    forward_uncertainty_rejected=True)
        else:
            follow_context=dict(
                self.dynamic_debug['normal_follow_distance_context'])
            follow_context['normal_safety_cap_kmh']=normal.get(
                'speed_cap_kmh')
            cap,follow_proof=mixed_traffic_follow_speed_kmh(
                lead['gap_m'],lead['forward_speed_mps']*3.6,
                self._dynamic_speed(),getattr(
                    self,'maximum_rear_traffic_speed_kmh',
                    self._dynamic_speed()),
                follow_context,
                enabled=getattr(self,'mixed_traffic_normal_enabled',False))
            self.dynamic_debug['phase_f_known_lead_follow']=follow_proof
        if lead is None:
            # A one-source tracking gap must still command the conservative
            # no-lead cap, but need not destroy a current owner proof. Keep
            # only the proof token for the unchanged .6 s traffic freshness
            # window; it grants no motion while the lead is absent and can be
            # reused only if the same mature ID returns below.
            persisted=getattr(self,'_phase_f_longitudinal_recovery',None)
            if persisted is not None:
                if persisted.get('tracker_session')!=kwargs.get(
                        'tracker_session_id'):
                    self._phase_f_longitudinal_recovery=None
                else:
                    missing_since=persisted.setdefault(
                        'lead_missing_since_monotonic_s',time.monotonic())
                    if time.monotonic()-missing_since>.6:
                        self._phase_f_longitudinal_recovery=None
        current=normal.get('speed_cap_kmh')
        if current is not None:cap=current if cap is None else min(cap,current)
        if (lead is not None and
                getattr(self,'mixed_traffic_normal_enabled',False) and
                getattr(self,'_proposal_future',None) is not None):
            # Once a passing target is known, do not accelerate back toward
            # 60 km/h while its nonexecutable geometry is being prepared.
            # F detects a newly deployed high-speed scene before its track has
            # the repeated-source clearance proof used by D. Preserve the
            # immutable 12 m approach at the existing safe-reacquisition speed
            # while that proof matures; this grants neither lateral nor ENTRY
            # permission. Once every owner gate passes, the committed F path
            # may still accelerate to the separately verified dynamic speed.
            current_recovery=self.dynamic_debug.get(
                'proposal_kinematic_recovery') or {}
            persisted=getattr(self,
                '_phase_f_longitudinal_recovery',None) or {}
            lead_track=lead.get('track',{})
            source_motion=lead_track.get('d_source_motion') or {}
            identity_sigma=source_motion.get('motion_sigma_source_mps',
                lead_track.get('motion_sigma_mps',math.inf))
            identity_sigma_valid=(isinstance(identity_sigma,(int,float)) and
                not isinstance(identity_sigma,bool) and
                math.isfinite(identity_sigma) and identity_sigma>=0.)
            mature_lead=(lead_track.get('frames',0)>=25 and
                lead_track.get('usable',True) and
                not lead_track.get('missed',False) and
                identity_sigma_valid and identity_sigma<=.3)
            same_persisted_lead=(kwargs.get('motion_authorized',False) and
                reason in ('D_PASSING_UNPROVEN','D_KINEMATIC_TIME_WARMUP',
                    'D_VELOCITY_WARMUP') and mature_lead and
                persisted.get('lead_id')==lead_track.get('id') and
                persisted.get('tracker_session')==kwargs.get(
                    'tracker_session_id'))
            if not same_persisted_lead:
                self._phase_f_longitudinal_recovery=None
                persisted={}
            else:
                persisted.pop('lead_missing_since_monotonic_s',None)
            recovery=current_recovery or persisted
            recovery_ready=(recovery.get('ready') is True and
                recovery.get('lateral_permission') is False and
                recovery.get('entry_permission') is False)
            preparation_cap=(min(self._dynamic_speed(),
                self._entry_speed()) if recovery_ready else
                min(self._dynamic_speed(),self.config.avoid_speed_kmh,
                    TIME_HOLD_REACQUISITION_SPEED_KMH))
            cap=min(cap,preparation_cap)
            self.dynamic_debug['phase_f_known_lead_follow'].update(
                geometry_preparation_speed_cap_kmh=preparation_cap,
                committed_dynamic_speed_kmh=self._dynamic_speed(),
                preparation_speed_basis=(
                    ('CURRENT_OWNER_PROVED_ENTRY_SPEED_RECOVERY'
                     if current_recovery else
                     'PERSISTED_CURRENT_OWNER_ENTRY_SPEED_RECOVERY')
                    if recovery_ready else 'SAFE_REACQUISITION_ONLY'),
                kinematic_recovery_ready=recovery_ready,
                recovery_identity_motion_sigma_mps=(identity_sigma
                    if identity_sigma_valid else None),
                recovery_identity_sigma_basis=(
                    'ORIGINAL_SOURCE_TRACK' if
                    'motion_sigma_source_mps' in source_motion else
                    'CURRENT_TRACK'),
                persisted_kinematic_recovery=bool(
                    recovery_ready and not current_recovery),
                geometry_preparation_grants_no_lateral_permission=True,
                current_raw_stopping_cap_unchanged=True)
        self.dynamic_debug.update(decision='FOLLOW',reason=reason,following_speed_kmh=cap)
        self.state='NORMAL';self._last_pose=pose
        result=self._result(reference,speed_cap=cap);result['active']=False
        result['phase_a_normal_safety']=normal.get(
            'phase_a_normal_safety',{})
        authority=normal.get('phase_a_normal_visibility_authority')
        if authority is not None:
            result['phase_a_normal_visibility_authority']=authority
        return result
    def _forward_uncertainty(self,value,memory,pose,reference=None):
        forward=np.array((math.cos(pose[2]),math.sin(pose[2])))
        session=value.get('tracker_session_id') if isinstance(value,dict) else None
        vehicles=getattr(memory,'vehicles',{})
        route=None;required_route_clearance=None;route_clear=[]
        if reference is not None:
            try:
                route=LineString([(float(point[0]),float(point[1]))
                    for point in reference])
                required_route_clearance=(self.body.width_m/2.+
                    self.config.obstacle_margin_m+
                    self.config.tracking_limit_m)
                if (route.is_empty or not route.is_valid or route.length<=0. or
                        not math.isfinite(required_route_clearance) or
                        required_route_clearance<=0.):
                    route=None
            except (TypeError,ValueError,ShapelyError):route=None
        def route_clear_unknown(owner,shape=None,source='CURRENT_RAW'):
            if route is None or owner.get('motion')!='UNKNOWN':return False
            if shape is None:
                shape=_exact_track_raw_shape(owner,
                    self.config.observation_padding_m)
            try:
                if shape is None or shape.is_empty or not shape.is_valid:
                    return False
                distance=float(shape.distance(route))
            except (AttributeError,TypeError,ValueError,ShapelyError):
                return False
            if (not math.isfinite(distance) or
                    distance<required_route_clearance):return False
            route_clear.append(dict(track_id=owner.get('id'),source=source,
                route_distance_m=distance,
                required_clearance_m=required_route_clearance,
                bounds=tuple(float(value) for value in shape.bounds),
                current_raw_collision_safety_preserved=True,
                lateral_admission_allowed=False))
            return True
        for track in value.get('tracks',[]):
            if track.get('motion') not in ('UNKNOWN','MOVING'):continue
            # A never-classified UNKNOWN is raw collision evidence, not yet a
            # traffic actor.  Its exact current surface (or the bounded 0.6 s
            # retained surface for a missed row) is already checked by the
            # normal body/path/braking guard.  Do not additionally impose the
            # legacy 5 km/h traffic-reacquisition cap merely because its map
            # centroid is ahead.  Lateral D/F admission remains closed because
            # this method grants only NORMAL longitudinal speed.
            if (track.get('motion')=='UNKNOWN' and
                    track.get('usable') is False and
                    track.get('velocity_valid') is False):
                raw=track.get('source_footprints_raw')
                age=track.get('age_s')
                raw_valid=bool(isinstance(raw,(list,tuple)) and raw and
                    all(isinstance(piece,(list,tuple)) and len(piece)==8
                        for piece in raw) and
                    isinstance(age,(int,float)) and
                    not isinstance(age,bool) and math.isfinite(age) and
                    0.<=age<=.6)
                retained=(vehicles.get((session,track.get('id')),{}).get(
                    'unclassified_raw_collision_only') is True)
                if ((raw_valid and track.get('missed') is False) or
                        (retained and isinstance(age,(int,float)) and
                         not isinstance(age,bool) and math.isfinite(age) and
                         0.<=age<=.6)):
                    continue
            center=track.get('center_xy')
            if center is None:return True
            if float((np.asarray(center)-np.asarray(pose[:2]))@forward)<0.:
                continue
            if route_clear_unknown(track):continue
            return True
        for record in vehicles.values():
            if record.get('mapped_physical_infrastructure_raw_only') is True:
                continue
            if record.get('unclassified_raw_collision_only') is True:
                continue
            if record.get('motion') not in ('UNKNOWN','MOVING'):continue
            shape=record.get('shape')
            if shape is None or shape.is_empty:return True
            center=shape.centroid
            if float((np.array((center.x,center.y))-np.asarray(pose[:2]))@forward)<0.:
                continue
            owner=dict(record,id=(record.get('last_observed_track') or {}).get(
                'id'))
            if route_clear_unknown(owner,shape,'RETAINED_EXACT_SHAPE'):
                continue
            return True
        if route_clear:
            self.dynamic_debug['forward_unknown_route_clear']=dict(
                basis='EXACT_UNKNOWN_SHAPE_OUTSIDE_ORIGINAL_ROUTE_CORRIDOR',
                rows=route_clear,normal_guard_unchanged=True,
                moving_traffic_not_relaxed=True,
                missing_geometry_not_relaxed=True)
        return False
    def _revalidate_committed_static_unknown(self,reference,groups,pose,
            value,route_waypoints,static_kwargs,memory):
        """Keep a static maneuver live through unrelated UNKNOWN fragments.

        The complete B/E planner first repeats its current-source raw-body,
        committed-path, boundary and controller checks.  Only an exact UNKNOWN
        shape proved clear of that returned path may be ignored by the traffic
        label.  An UNKNOWN which is still forward-relevant closes motion until
        a newer source revalidates it, without terminally destroying the
        already-safe static maneuver.  Confirmed MOVING traffic never enters
        this helper and retains the existing terminal stop below.
        """
        previous_state=self.state
        result=self._run_static_plan(reference,groups,pose,value,
            route_waypoints,static_kwargs)
        self.dynamic_debug=dict(result.get('dynamic_debug',{}))
        self.dynamic_debug['normal_scene_memory_timing_ms']=dict(
            getattr(self.normal_guard.occupancy,'timing_ms',{}))
        self.dynamic_debug['normal_safety_timing_ms']=dict(
            getattr(self.normal_guard,'timing_ms',{}))
        self.dynamic_debug['mapped_filter_timing_ms']=dict(
            getattr(self,'_last_mapped_filter_timing_ms',{}))
        if result.get('blocked'):
            result['dynamic_debug']=self.dynamic_debug
            return result
        points=result.get('points')
        path=(points if isinstance(points,(list,tuple)) and len(points)>=2
            else reference)
        forward_relevant=self._forward_uncertainty(
            value,memory,pose,path)
        proof=dict(previous_stage=previous_state,current_stage=self.state,
            complete_static_plan_revalidated=True,
            current_raw_collision_safety_preserved=True,
            physical_boundary_checks_preserved=True,
            forward_relevant=forward_relevant,
            next_fresh_source_required=forward_relevant)
        if forward_relevant:
            proof.update(zero_speed_required=True,terminal_latch=False)
            result=dict(result,blocked=False,active=True,
                reason='D_COMMITTED_STATIC_UNKNOWN_REVALIDATION_HOLD',
                speed_cap_kmh=0.)
        else:
            proof.update(route_clear=True,normal_speed_cap_unchanged=True)
        self.dynamic_debug['committed_static_unknown_revalidation']=proof
        result['dynamic_debug']=self.dynamic_debug
        return result
    def _phase_f_adjacent_moving_traffic(self,value,reference,pose,
            fragment_partition,memory=None):
        """Prove current moving tracks are outside the original lane.

        This proof permits only the preserved NORMAL planner. It grants no
        lateral maneuver permission; D admission still repeats rear, timed
        traffic, raw-body and path checks when a same-lane lead appears.
        """
        proof=dict(enabled=getattr(self,'mixed_traffic_normal_enabled',False),
            proven=False,tracks=[])
        if not proof['enabled']:
            proof['reason']='F_MODE_DISABLED';return proof
        if (fragment_partition.get('stable_ids') or
                fragment_partition.get('recent_missed_static_owner_ids') or
                fragment_partition.get('stationary_hypothesis_ids') or
                fragment_partition.get('continuity_unknown')):
            proof['reason']='F_STATIC_OR_PARTIAL_BODY_PRESENT';return proof
        movers=[track for track in value.get('tracks',[])
            if track.get('motion') in ('MOVING','UNKNOWN')]
        index=PolylineIndex(reference);required=(self.config.obstacle_margin_m+
            self.config.tracking_limit_m);rows=[]
        for track in movers:
            row=dict(id=track.get('id'),motion=track.get('motion'))
            if (track.get('motion')!='MOVING' or not track.get('usable') or
                    track.get('missed') or
                    not track.get('road_motion_conditioned',False)):
                row['reason']='F_MOVING_TRACK_UNCERTAIN';rows.append(row)
                proof.update(reason=row['reason'],tracks=rows);return proof
            center=track.get('center_xy');width=track.get('vehicle_width_model_m')
            if (not isinstance(center,(list,tuple)) or len(center)!=2 or
                    isinstance(width,bool) or type(width)not in
                    (int,float,np.integer,np.floating) or
                    not all(math.isfinite(float(x)) for x in (*center,width)) or
                    width<=0.):
                row['reason']='F_MOVING_TRACK_GEOMETRY_UNPROVEN';rows.append(row)
                proof.update(reason=row['reason'],tracks=rows);return proof
            station=index.project(center);point,tangent=sample(reference,
                max(0.,min(index.lengths[-1],station)),index.lengths)
            delta=np.asarray(center,dtype=float)-np.asarray(point[:2],dtype=float)
            lateral=abs(float(delta@np.array((-tangent[1],tangent[0]))))
            clearance=lateral-(self.body.width_m+float(width))/2.
            row.update(station_m=station,lateral_m=lateral,
                body_clearance_m=clearance,required_clearance_m=required)
            if clearance<required:
                row['reason']='F_SAME_LANE_OR_INSUFFICIENT_CLEARANCE';rows.append(row)
                proof.update(reason=row['reason'],tracks=rows);return proof
            row['proven']=True;rows.append(row)
        retained=[];retained_forward=0
        forward=np.array((math.cos(pose[2]),math.sin(pose[2])))
        try:
            route=LineString([(float(point[0]),float(point[1]))
                for point in reference])
        except (TypeError,ValueError,ShapelyError):
            proof.update(reason='F_RETAINED_ROUTE_GEOMETRY_UNPROVEN',
                tracks=rows,retained_tracks=retained)
            return proof
        if route.is_empty or not route.is_valid or route.length<=0.:
            proof.update(reason='F_RETAINED_ROUTE_GEOMETRY_UNPROVEN',
                tracks=rows,retained_tracks=retained)
            return proof
        retained_required=(self.body.width_m/2.+required)
        for name,record in getattr(memory,'vehicles',{}).items():
            if record.get('mapped_physical_infrastructure_raw_only') is True:
                continue
            if record.get('motion') not in ('MOVING','UNKNOWN'):continue
            row=dict(tracker_session_id=name[0] if isinstance(name,tuple) else None,
                track_id=name[1] if isinstance(name,tuple) and len(name)>1 else name,
                motion=record.get('motion'))
            shape=record.get('shape')
            try:
                if shape is None or shape.is_empty or not shape.is_valid:
                    raise ValueError('invalid retained shape')
                center=shape.centroid
                ahead=float((np.array((center.x,center.y))-
                    np.asarray(pose[:2],dtype=float))@forward)>=0.
            except (AttributeError,TypeError,ValueError,ShapelyError):
                row['reason']='F_RETAINED_GEOMETRY_UNPROVEN';retained.append(row)
                proof.update(reason=row['reason'],tracks=rows,
                    retained_tracks=retained)
                return proof
            row['ahead']=ahead
            if not ahead:
                row['reason']='F_RETAINED_BEHIND';retained.append(row);continue
            retained_forward+=1
            try:distance=float(shape.distance(route))
            except (TypeError,ValueError,ShapelyError):
                row['reason']='F_RETAINED_GEOMETRY_UNPROVEN';retained.append(row)
                proof.update(reason=row['reason'],tracks=rows,
                    retained_tracks=retained)
                return proof
            row.update(distance_from_original_reference_m=distance,
                required_distance_m=retained_required,
                bounds=tuple(float(x) for x in shape.bounds))
            if not math.isfinite(distance) or distance<retained_required:
                row['reason']='F_RETAINED_SAME_LANE_OR_INSUFFICIENT_CLEARANCE'
                retained.append(row);proof.update(reason=row['reason'],
                    tracks=rows,retained_tracks=retained);return proof
            row['proven']=True;retained.append(row)
        if not movers and not retained_forward:
            proof.update(reason='F_NO_CURRENT_OR_FORWARD_RETAINED_MOVING_TRACK',
                tracks=rows,retained_tracks=retained)
            return proof
        proof.update(proven=True,reason='F_EXACT_ADJACENT_MOVING_TRAFFIC',
            tracks=rows,retained_tracks=retained,lateral_permission=False,
            current_raw_obstacles_still_validated=True,
            exact_retained_shapes_still_in_normal_guard=True,
            missing_vehicle_is_not_free_space=True)
        return proof
    def _lead(self,value,reference,pose):
        index=PolylineIndex(reference);ego=index.project(pose[:2]);candidates=[]
        for t in value.get('tracks',[]):
            if not t['usable'] or t['motion']!='MOVING' or t['missed'] or not t.get('road_motion_conditioned',False):continue
            s=index.project(t['center_xy']);point,tangent=sample(reference,max(0.,min(index.lengths[-1],s)))
            delta=np.asarray(t['center_xy'])-np.asarray(point[:2]);lateral=abs(float(delta@np.array((-tangent[1],tangent[0]))))
            gap=s-ego-t['vehicle_length_model_m']/2-self.body.wheelbase_m-self.body.front_overhang_m
            speed=float(np.asarray(t['velocity_xy_mps'])@np.asarray(tangent))
            if (gap>0 and self._same_lane_body_overlap(t,lateral) and
                    speed>.3):
                candidates.append(dict(track=t,gap_m=gap,
                    forward_speed_mps=speed))
        return min(candidates,key=lambda x:x['gap_m']) if candidates else None
    def _same_lane_body_overlap(self,track,lateral):
        """Conservatively classify a lead from measured vehicle envelopes.

        A clipped side/end face can bias the estimated vehicle center by more
        than the old fixed one-metre threshold.  Treat it as same-lane when
        the two modelled body widths overlap laterally.  A normal adjacent
        lane remains separated by a positive body gap, while an invalid width
        grants neither longitudinal nor lateral permission.
        """
        width=track.get('vehicle_width_model_m')
        body_width=getattr(self.body,'width_m',None)
        if (isinstance(width,bool) or isinstance(body_width,bool) or
                type(width) not in (int,float,np.integer,np.floating) or
                type(body_width) not in (int,float,np.integer,np.floating) or
                not math.isfinite(float(width)) or
                not math.isfinite(float(body_width)) or
                width<=0. or body_width<=0. or not math.isfinite(lateral)):
            return False
        return lateral<(float(width)+float(body_width))/2.
    def _stationary_time_warmup_lead(self,value,reference,pose):
        """Current-position lead used only while motion time is unproved.

        A forward-moving lead's last current position with zero assumed speed
        is conservative for same-lane braking.  It prevents the D-only clock
        warmup from alternating a 5 km/h blind cap with the normal 20 km/h
        follow command, which otherwise destroys the very continuous Ego
        motion needed to measure the unchanged kinematic-time contract.  Raw
        track velocity is deliberately not consumed, and this result can
        never grant lateral preparation or ENTRY.
        """
        source=value.get('source_stamp_ns')
        scene=value.get('observation_scene',{})
        if (value.get('ready') is not True or type(source) is not int or
                source<=0 or not isinstance(scene,dict) or
                scene.get('source_ns')!=source):
            return None
        index=PolylineIndex(reference);ego=index.project(pose[:2]);candidates=[]
        for track in value.get('tracks',[]):
            if (not track.get('usable') or track.get('missed') or
                    track.get('motion') not in ('MOVING','UNKNOWN') or
                    not track.get('road_motion_conditioned',False) or
                    track.get('observed_ns')!=source or
                    track.get('state_source_ns')!=source or
                    not track.get('source_footprints_raw')):
                continue
            center=track.get('center_xy');length=track.get('vehicle_length_model_m')
            if (not isinstance(center,(list,tuple)) or len(center)!=2 or
                    type(length)not in (int,float) or
                    not all(math.isfinite(float(x)) for x in (*center,length)) or
                    length<=0.):
                continue
            station=index.project(center);point,tangent=sample(
                reference,max(0.,min(index.lengths[-1],station)))
            delta=np.asarray(center,dtype=float)-np.asarray(point[:2],dtype=float)
            lateral=abs(float(delta@np.array((-tangent[1],tangent[0]))))
            gap=station-ego-length/2-self.body.wheelbase_m-self.body.front_overhang_m
            if gap>0. and self._same_lane_body_overlap(track,lateral):
                candidates.append(dict(track=track,gap_m=gap,
                    forward_speed_mps=0.))
        return min(candidates,key=lambda row:row['gap_m']) if candidates else None
    def _dynamic_speed(self):return getattr(self,'dynamic_avoid_speed_kmh',self.config.avoid_speed_kmh)
    def _entry_speed(self):return min(self._dynamic_speed(),getattr(self,'entry_speed_kmh',18.))
    def _entry_command_speed(self):return min(self._entry_speed(),getattr(self,'entry_command_speed_kmh',self._entry_speed()))
    def _parallel_selection_ready(self,proof):
        """Select a repeatable, return-feasible internal offset for F.

        The original D candidate gap reserve remains unchanged. Phase F's
        30 km/h repeated live view needs more lane-internal separation than
        the 20 km/h Case2 pass.  r133 at 0.85 m and r135 at 0.90 m both
        measured about 0.364 m against the unchanged 0.40 m live limit.
        Select the existing 0.95 m candidate, whose r134 current parallel
        proof retained 1.451 m; the separate r134 stop came from duplicate
        UNKNOWN memory and is handled by strict identity coalescing.  The
        1.0 m candidate remains excluded by the prior mapped-return result.
        Map, body, PP, completion and every original .7/.4 m gate are
        rechecked; naturally wide native lanes need no artificial offset.
        """
        if not isinstance(proof,dict) or proof.get('selection_ready') is not True:
            return False
        baseline=getattr(getattr(self,'config',None),'avoid_speed_kmh',None)
        phase_f=(getattr(self,'mixed_traffic_normal_enabled',False) and
            isinstance(baseline,(int,float,np.integer,np.floating)) and
            not isinstance(baseline,bool) and math.isfinite(float(baseline)) and
            getattr(self,'dynamic_avoid_speed_kmh',float(baseline))>
                float(baseline))
        if not phase_f:return True
        internal=proof.get('lane_internal_offset_applied') is True
        offset=proof.get('offset_m')
        ready=(not internal or
            isinstance(offset,(int,float,np.integer,np.floating)) and
            not isinstance(offset,bool) and math.isfinite(float(offset)) and
            PHASE_F_MINIMUM_PARALLEL_OFFSET_M<=float(offset)<=
                PHASE_F_MAXIMUM_PARALLEL_OFFSET_M)
        proof.update(
            phase_f_minimum_parallel_offset_m=
                PHASE_F_MINIMUM_PARALLEL_OFFSET_M,
            phase_f_maximum_parallel_offset_m=
                PHASE_F_MAXIMUM_PARALLEL_OFFSET_M,
            phase_f_selection_ready=ready,
            original_selection_ready_unchanged=True)
        return ready
    def _rear_proof(self,pair,pose,value,minimum_ego_speed_kmh=None,
            remaining_entry_distance_m=None):
        evidence=self.coverage_provider();stamp=value['source_stamp_ns'];now=time.time_ns()
        sensors=evidence.get('rear_sensors')
        if sensors is None:
            sensors=[dict(ray=evidence.get('ray'),ego_source_pose=evidence.get('ego_source_pose'),offset_x_m=1.19,offset_y_m=0.,minimum_belt_z=-.9,maximum_belt_z=-.4,name='original_main_lidar')]
        if evidence.get('auxiliary_ready') is False:return dict(proven=False,reason='D_AUXILIARY_REAR_SENSOR_UNPROVEN')
        sensors=[r for r in sensors if r.get('ray') is not None and r.get('ego_source_pose') is not None and abs(r['ray'].source_ns-stamp)<=200_000_000 and -.05<=(now-r['ray'].source_ns)/1e9<=.6]
        if not sensors:return dict(proven=False,reason='D_RAW_REAR_PAIR_UNAVAILABLE')
        station=pair.original_index.project(pose[:2]);p,tangent=sample(pair.original,station);adj=pair.adjacent_index.project(p[:2]);target=sample(pair.adjacent,adj)[0]
        # D/E retain the posted 30 km/h assumption. F explicitly selects the
        # 60 km/h mixed-traffic bound and must prove the longer raw rear area.
        ego=self._dynamic_speed()/3.6 if minimum_ego_speed_kmh is None else min(self._dynamic_speed(),minimum_ego_speed_kmh)/3.6
        if ego<1.:return dict(proven=False,reason='D_REAR_SLOW_EGO_DURATION_UNPROVEN')
        ego=min(ego,self._entry_speed()/3.6)
        entry_distance=((PHASE_F_PREPARED_APPROACH_M if getattr(
            self,'mixed_traffic_normal_enabled',False) else
            PREPARED_APPROACH_M)+
            transition_length(pair,pose,self._dynamic_speed()))
        distance_basis='FULL_PREPARED_ENTRY_FROM_CURRENT_POSE'
        if remaining_entry_distance_m is not None:
            if (isinstance(remaining_entry_distance_m,bool) or
                    not isinstance(remaining_entry_distance_m,
                        (int,float,np.integer,np.floating)) or
                    not math.isfinite(float(remaining_entry_distance_m)) or
                    remaining_entry_distance_m<=0.):
                return dict(proven=False,
                    reason='D_REAR_ENTRY_DISTANCE_UNPROVEN')
            # A prepared path has a fixed native-station entry end.  At owner
            # admission some of its original-lane approach has already been
            # consumed, so only the still-exposed distance to that fixed end
            # belongs in the rear closing-time proof.  The configured rear
            # speed bound and fixed 12 m buffer remain unchanged.
            entry_distance=float(remaining_entry_distance_m)
            distance_basis='PREPARED_PATH_REMAINING_TO_ENTRY_COMPLETION'
        duration=entry_distance/ego
        maximum_rear_speed=getattr(self,'maximum_rear_traffic_speed_kmh',30.)
        rear=required_rear_proof_distance_m(maximum_rear_speed,ego*3.6,duration);rows=[]
        reference=_rear_lane_reference(self.network,pair,target[:2],rear)
        if not reference['proven']:
            return dict(reference,reason=reference.get('reason',
                'D_REAR_SURVEYED_ROAD_UNPROVEN'),rear_distance_m=rear,
                entry_distance_m=entry_distance,
                rear_exposure_duration_s=duration,distance_basis=distance_basis,
                maximum_rear_speed_kmh=maximum_rear_speed)
        for distance in np.arange(2.,rear+1.,2.):
            at=reference['station_m']-distance
            rear_sample=sample(reference['points'],at)
            if rear_sample is None:
                return dict(proven=False,
                    reason='D_REAR_DIRECTED_PREDECESSOR_UNPROVEN',
                    rear_distance_m=rear,available_rear_m=reference['station_m'],
                    extension_link_ids=reference['extension_link_ids'])
            center=np.asarray(rear_sample[0][:2]);rear_tangent=rear_sample[1]
            road=getattr(self.network,'road_corridor',None)
            if road is None or not road.covers(rectangle(center,math.atan2(
                    rear_tangent[1],rear_tangent[0]),4.93,self.body.width_m)):
                return dict(proven=False,reason='D_REAR_SURVEYED_ROAD_UNPROVEN',
                    rear_distance_m=rear,failed_distance_m=distance,
                    available_rear_m=reference['station_m'],
                    extension_link_ids=reference['extension_link_ids'])
            for offset in (-self.body.width_m/2,0.,self.body.width_m/2):
                xy=center+offset*np.array((-rear_tangent[1],rear_tangent[0]));proof=[]
                for row in sensors:
                    epoch=row['ego_source_pose'];c=math.cos(epoch[2]);s=math.sin(epoch[2]);delta=xy-np.asarray(epoch[:2])
                    sensor=(delta[0]*c+delta[1]*s-row['offset_x_m'],-delta[0]*s+delta[1]*c-row['offset_y_m'])
                    hit=row['ray'].support(sensor,now_ns=now,minimum_belt_z=row['minimum_belt_z'],maximum_belt_z=row['maximum_belt_z']);hit['sensor']=row['name'];proof.append(hit)
                rows.append(dict(distance_m=float(distance),offset_m=float(offset),
                    proven=any(x['proven'] for x in proof),sensors=proof))
        first_unproven_distance=None;first_unproven_offsets=[]
        continuous_supported_through=0.
        for distance in sorted({row['distance_m'] for row in rows}):
            at_distance=[row for row in rows if row['distance_m']==distance]
            if all(row['proven'] for row in at_distance):
                if first_unproven_distance is None:
                    continuous_supported_through=distance
            elif first_unproven_distance is None:
                first_unproven_distance=distance
                first_unproven_offsets=[row['offset_m'] for row in at_distance
                    if not row['proven']]
        return dict(proven=bool(rows) and all(x['proven'] for x in rows),rear_distance_m=rear,entry_distance_m=entry_distance,rear_exposure_duration_s=duration,distance_basis=distance_basis,targets=len(rows),supported=sum(x['proven'] for x in rows),unproven=sum(not x['proven'] for x in rows),continuous_supported_through_m=continuous_supported_through,first_unproven_distance_m=first_unproven_distance,first_unproven_offsets_m=first_unproven_offsets,sensor_names=[r['name'] for r in sensors],maximum_rear_speed_kmh=maximum_rear_speed,assumption=('D_POSTED_SPEED_LANE_KEEPING_TRAFFIC' if maximum_rear_speed==30. else 'F_CONFIGURED_MIXED_TRAFFIC_REAR_SPEED_BOUND'),rear_reference_basis=reference['basis'],rear_extension_link_ids=reference['extension_link_ids'],available_rear_m=reference['available_rear_m'])
    def _native_entry_section(self,pair):
        from .native_section import (first_native_section,
            with_paired_native_handoff)
        if (getattr(self,'mixed_traffic_normal_enabled',False) and
                getattr(self,'native_global_handoff_m',0.)>0.):
            return with_paired_native_handoff(pair,self.network,
                min(self.native_global_handoff_m,
                    PHASE_F_PAIRED_NATIVE_HANDOFF_M))
        return first_native_section(pair,self.network)
    def _build_entry(self,reference,groups,pose,lead,value,kwargs,geometry_only=False):
        self._refresh_normal_bank(kwargs);snapshot=self._lane_snapshot;checks=[]
        # Keep worker diagnostics outside ``dynamic_debug`` too.  Deep
        # inherited geometry checks may replace that scratch dictionary, but
        # losing the candidate rejection would make an immutable proposal
        # indistinguishable from a missing lane-bank option.
        self._last_geometry_checks=checks
        self.dynamic_debug['candidates']=checks
        if snapshot is None:return False
        source_stamp=value.get('source_stamp_ns')
        parallel_age=.6
        if isinstance(source_stamp,int) and not isinstance(source_stamp,bool):
            measured_age=(time.time_ns()-source_stamp)/1e9
            if -.05<=measured_age<=.6:parallel_age=max(0.,measured_age)
        jobs=[(option,offset,None) for option in sorted(
            snapshot.options,key=lambda option:option.hops)
            for offset in sorted(self.lane_clearance_offsets_m,reverse=True)]
        if geometry_only and getattr(self,'independent_warmup_geometry',False):
            # This transient value changes calculation order only.  It is not
            # retained as a clearance certificate: the owner still reruns the
            # unchanged .7/.4 m, freshness, rear and timed-traffic gates on
            # the current source before ENTRY.
            ranked=[]
            for ordinal,(option,offset,_) in enumerate(jobs):
                hint=None
                if option.hops==1 and option.pair is not None and not option.exit_reason:
                    try:
                        native=self._native_entry_section(option.pair)
                        candidate=clearance_pair(native,offset,
                            maximum_offset_m=getattr(
                                self,'maximum_clearance_offset_m',.6))
                        hint=parallel_clearance(
                            candidate,lead['track'],self.body,parallel_age)
                    except (KeyError,TypeError,ValueError,ShapelyError):
                        hint=None
                gap=(hint.get('minimum_gap_m') if isinstance(hint,dict)
                     else None)
                score=(float(gap) if isinstance(
                    gap,(int,float,np.integer,np.floating))
                    and not isinstance(gap,(bool,np.bool_))
                    and math.isfinite(float(gap)) else -math.inf)
                proven=isinstance(hint,dict) and hint.get('proven') is True
                selection_ready=False
                if isinstance(hint,dict):
                    # An explicit owner result may carry candidate-specific
                    # repeatability reserve.  The legacy score fallback is
                    # only for old/test providers that omit selection_ready;
                    # it must never override an explicit False.
                    if 'selection_ready' in hint:
                        selection_ready=self._parallel_selection_ready(hint)
                    else:
                        selection_ready=(score>=float(
                            hint.get('selection_required_gap_m',.85)))
                if (getattr(self,'mixed_traffic_normal_enabled',False) and
                        offset!=0. and not (
                            PHASE_F_MINIMUM_PARALLEL_OFFSET_M<=offset<=
                            PHASE_F_MAXIMUM_PARALLEL_OFFSET_M)):
                    continue
                ranked.append((option,offset,hint,score,ordinal,proven,
                    selection_ready))
            # Prefer the smallest candidate that also carries the repeated-
            # view reserve.  A merely .7 m-proven smaller candidate cannot
            # displace it: r10 showed that its remaining gap can be consumed
            # while drawing alongside. Hints only order immutable geometry;
            # the owner repeats the current proof below before ENTRY.
            jobs=[(option,offset,hint) for option,offset,hint,_,_,_,_ in sorted(
                ranked,key=lambda row:((0,row[1],-row[3],row[4]) if row[6]
                    else ((1,row[1],-row[3],row[4]) if row[5]
                    else (2,-row[3],row[4],row[4]))))]
        for option,offset,priority_hint in jobs:
            if option.hops!=1 or option.pair is None or option.exit_reason:continue
            check=dict(lane=option.lane_id,clearance_offset_m=offset);checks.append(check)
            if priority_hint is not None:
                check['parallel_clearance_priority_only']=priority_hint
                check['parallel_clearance_priority_grants_no_permission']=True
            if reverse_crossing_reason(self.network,option.crossings):check['rejected']='D_RETURN_PERMISSION';continue
            try:native=self._native_entry_section(option.pair)
            except ValueError as error:
                check['rejected']=str(error);continue
            check['native_section']=dict(original_pair_length_m=option.pair.length,
                used_pair_length_m=native.length,used_native_ids=native.ids,
                later_sections_grant_no_lateral_permission=not hasattr(
                    native,'native_paired_handoff_evidence'))
            if hasattr(native,'native_paired_handoff_evidence'):
                check['native_section']['bounded_paired_handoff']=dict(
                    native.native_paired_handoff_evidence)
            pair=clearance_pair(native,offset,maximum_offset_m=getattr(self,'maximum_clearance_offset_m',.6))
            if getattr(self,'native_global_handoff_m',0.)>0.:
                from .native_handoff import with_native_handoff
                try:pair=with_native_handoff(pair,kwargs.get('global_reference',reference),self.native_global_handoff_m)
                except ValueError as error:
                    check['rejected']=str(error);continue
            if geometry_only and getattr(self,'independent_warmup_geometry',False):
                # Immutable map preparation grants no traffic permission. A
                # transient forecast must not invalidate reusable geometry;
                # the owner proves the SAME reservation on its current input.
                check['parallel_clearance_deferred_to_owner']=True
            else:
                parallel=parallel_clearance(pair,lead['track'],self.body,parallel_age);check['parallel_reservation']=parallel
                if not parallel['proven']:check['rejected']='D_PARALLEL_CLEARANCE_RESERVATION_UNPROVEN';continue
                if not self._parallel_selection_ready(parallel):check['rejected']='D_PARALLEL_SELECTION_RESERVE_UNPROVEN';continue
            if not geometry_only:
                rear=self._rear_proof(pair,pose,value,kwargs['speed_kmh']);check['rear']=rear
                if not rear['proven']:check['rejected']='D_REAR_UNPROVEN';continue
            else:check['rear_permission_not_evaluated']=True
            measured_speed=min(kwargs['speed_kmh'],self._dynamic_speed())
            entry_speed_kmh=self._entry_speed()
            independent_geometry=geometry_only and getattr(self,'independent_warmup_geometry',False)
            approach_m=getattr(self,'approach_distance_m',APPROACH_M)
            phase_f_preparation=(independent_geometry and getattr(
                self,'mixed_traffic_normal_enabled',False))
            if (independent_geometry and measured_speed>=entry_speed_kmh
                    or phase_f_preparation):
                # Preserve usable native approach while the isolated worker
                # computes.  This geometry is nonexecutable until the owner
                # repeats every live gate, including the conservative rear
                # exposure above and the unchanged 2.5 m remaining approach.
                # The owner still requires 2.5 m of approach and live clearance.
                approach_m=(PHASE_F_PREPARED_APPROACH_M if
                    phase_f_preparation else
                    (APPROACH_M if getattr(
                        self,'maximum_rear_traffic_speed_kmh',30.)>=60.
                        else PREPARED_APPROACH_M))
            try:m=maneuver(pair,pose,kwargs['actual_curvature'],self._dynamic_speed(),lead['track'],self.body,minimum_handoff_tail_m=self._rollout_distance(self._dynamic_speed())+3.,initial_speed_kmh=kwargs['speed_kmh'],entry_speed_kmh=entry_speed_kmh,approach_m=approach_m,geometry_only=independent_geometry,maximum_prepared_approach_m=(PHASE_F_PREPARED_APPROACH_M if phase_f_preparation else PREPARED_APPROACH_M),transition_reduction_m=(PHASE_F_TRANSITION_REDUCTION_M if phase_f_preparation else 0.))
            except ValueError as error:
                check['rejected']=str(error);check['infeasible_context']=getattr(error,'context',{});continue
            m['lane_clearance_offset_m']=offset
            # No mandatory route node may be skipped before this native return.
            ids=[a for a,b in pair.ids];ends=pair.section_ends
            crossed=[end for end in ends[:-1]
                if m['entry_end_s']<end<m['return_end_s']]
            paired_evidence=getattr(pair,
                'native_paired_handoff_evidence',None)
            if crossed and not (getattr(
                    self,'mixed_traffic_normal_enabled',False) and
                    isinstance(paired_evidence,dict) and
                    paired_evidence.get('basis')==
                    'EXACT_RECIPROCAL_ORDINARY_PAIRED_SUCCESSOR_PREFIX' and
                    len(crossed)==1 and math.isclose(crossed[0],
                        paired_evidence.get('first_section_end_s',math.nan),
                        rel_tol=0.,abs_tol=1e-7)):
                check['rejected']='D_INTERMEDIATE_MISSION_NODE';continue
            if crossed:
                check['bounded_paired_successor_return']=dict(
                    crossed_section_ends_m=crossed,
                    evidence=dict(paired_evidence),
                    all_map_body_controller_and_live_gates_retained=True)
            self.pair=pair;self._road_area=getattr(self.network,'road_corridor',None)
            self.selected=LatticeCandidate(pair.side,m['points'],m['entry_end_s'],m['return_start_s'],m['return_end_s'],m['transition_m'],0.,{},entry_path=m['entry'],return_path=m['back'],kinematic_points=m['points'],complete_return=True)
            self._boundary_check_mode='avoidance';self._observation_curvature_limit=None;self._min_clearance=math.inf
            # Moving vehicles occupy time-indexed space, not their present
            # position along the entire future return path. Geometry workers
            # grant no permission; the owner rechecks measured raw body safety,
            # fixed occupancy, PP rollout and timed traffic before admission.
            if geometry_only:
                # The worker returns immutable map/controller geometry only.
                # Copying and sweeping the current raw/static scene here was
                # duplicate transient work: the owner below rechecks the
                # latest raw body, future-fixed pieces and complete static
                # memory before any ENTRY permission.  Deferring it prevents
                # a dense 60 km/h observation history from consuming the
                # entire passing opportunity in the isolated process.
                safe_raw=();static=()
                check['transient_occupancy_deferred_to_owner']=True
                check['transient_occupancy_grants_no_permission']=True
            else:
                safe_raw=tuple(self._inflate(
                    p,self.config.observation_padding_m) for p in
                    future_fixed_pieces(obstacle_polygons(groups),value,
                        now_ns=value['published_ns']))
                static=tuple(tuple(part.exterior.coords)[:-1]
                    for record in self.normal_guard.occupancy.static.tracks
                    for part in collision_parts(record['shape'])
                    if part.geom_type=='Polygon')
            # Native HOLD/handoff polylines are PP references (as in the
            # preserved native-reference contract), not wheel trajectories.
            # All swept map/body/solid checks still cover the complete path.
            # Every generated C2 primitive separately retains the original
            # curvature and lateral-acceleration limits; live PP remains gated.
            reason=self._path_safety(m['points'],safe_raw+static,self._dynamic_speed(),native_reference=True)
            if not reason:
                for section in ('approach','entry','back'):
                    reason=self._path_safety(m[section],(),self._dynamic_speed(),geometry_check=False)
                    if reason:check['rejected_primitive']=section;break
            if not reason:
                # The complete immutable-map sweep above is the exact input
                # for CertifiedPathCorridor.  Reuse that certificate during
                # the worker's PP rollout as the owner already does.  Live
                # obstacle and admission checks remain deferred to (and
                # repeated by) the owner before ENTRY.
                self._install_path_corridor(m['points'])
                if geometry_only:
                    check['immutable_map_corridor_reused_for_rollout']=True
                reason=self._dynamic_rollout(m['points'],pose,
                    self._dynamic_speed(),kwargs['actual_curvature'],safe_raw)
            if not reason and hasattr(pair,'native_handoff_reference'):
                from edgenode_planning.lane_geometry import curvature_at
                point,tangent=sample(pair.original,m['return_end_s'])
                handoff_pose=(*point[:2],math.atan2(tangent[1],tangent[0]))
                reason=self._dynamic_rollout(m['points'],handoff_pose,self._dynamic_speed(),
                    curvature_at(pair.original,m['return_end_s']),safe_raw)
                check['native_handoff_controller_proof']=dict(ready=not reason,reason=reason,
                    all_original_gates_retained=True,no_current_motion_permission=True)
            if reason:check['rejected']=reason;self.selected=None;self.pair=None;self._road_area=None;self._d_path_corridor=None;continue
            if not geometry_only:
                risk=assess(m['points'],pose,max(kwargs['speed_kmh'],self._dynamic_speed()),[t for t in value['tracks'] if t.get('lane') is not None and t.get('heading_rad') is not None],self.body,now_ns=time.time_ns(),source_ns=value['source_stamp_ns'],minimum_speed_kmh=measured_speed,margin_m=self.config.obstacle_margin_m+self.config.tracking_limit_m)
                check['timed_prediction']=risk
                if not risk['ready']:check['rejected']=risk['reason'];self.selected=None;self.pair=None;self._road_area=None;self._d_path_corridor=None;continue
            else:check['timed_permission_not_evaluated']=True
            self._phase_f_longitudinal_recovery=None
            self.dynamic=dict(m,lead_id=lead['track']['id'],tracker_session=value['tracker_session_id'],original_ids=ids)
            self._original=pair.original;setattr(self,pair.side+'_lane',pair.adjacent);self.state='AVOID_ENTRY';self.reason='';self.entry_commits+=1;self.dynamic_pose=pose
            self.dynamic_debug.update(decision='ENTRY',plan={k:v for k,v in m.items() if k not in ['points','approach','entry','hold','back']},nominal_completion_is_not_live_permission=True)
            return True
        return False
    def _clear_proposed_selection(self):
        self.selected=None;self.pair=None;self._road_area=None;self._boundary_check_mode='diagnostic';self._d_path_corridor=None
    def _optional_source_budget(self,value,reserve_s):
        # Optional lateral work may yield, never publish a new command, when
        # the ORIGINAL source cannot cover the next measured work segment.
        # This preserves .5s admission and .6s safety; no clock is renewed.
        if (time.time_ns()-value['source_stamp_ns'])/1e9+reserve_s>.5:
            self._clear_proposed_selection()
            raise PlanningTransactionDeferred('D_OPTIONAL_NEXT_STAGE_SOURCE_BUDGET')
    def _admit_proposal(self,proposal,reference,groups,pose,lead,value,kwargs):
        if proposal['generation']!=self._proposal_generation:
            self.dynamic_debug['proposal_rejected']='D_PREPARED_GENERATION_CHANGED';return False
        if proposal['current_link']!=kwargs.get('current_link_id'):
            self.dynamic_debug['proposal_rejected']='D_PREPARED_CURRENT_LINK_CHANGED';return False
        if proposal['tracker_session']!=value['tracker_session_id']:
            self.dynamic_debug['proposal_rejected']='D_PREPARED_TRACKER_SESSION_CHANGED';return False
        if proposal['lead_id']!=lead['track']['id']:
            self.dynamic_debug['proposal_rejected']='D_PREPARED_LEAD_ID_CHANGED';return False
        d=proposal['dynamic']
        if not proposal['accepted_geometry'] or d is None:
            self.dynamic_debug['proposal_rejected']='D_PREPARED_GEOMETRY_UNAVAILABLE';return False
        index=PolylineIndex(d['points']);station=index.project(pose[:2]);nearest=sample(d['points'],max(0.,min(index.lengths[-1],station)),index.lengths)
        native_station=proposal['pair'].original_index.project(pose[:2])
        if d['approach_end_s']-native_station<2.5:
            self.dynamic_debug['proposal_rejected']='D_PREPARED_APPROACH_CONSUMED';return False
        if proposal.get('parallel_clearance_deferred_to_owner',False):
            source_stamp=value.get('source_stamp_ns')
            measured_age=((time.time_ns()-source_stamp)/1e9
                if isinstance(source_stamp,int) and not isinstance(source_stamp,bool)
                else .6)
            if not -.05<=measured_age<=.6:
                self.dynamic_debug['proposal_rejected']='D_TRAFFIC_SOURCE_STALE';return False
            parallel=parallel_clearance(proposal['pair'],lead['track'],self.body,
                max(0.,measured_age))
            self.dynamic_debug['current_parallel_reservation']=parallel
            if not parallel['proven']:
                self.dynamic_debug['proposal_rejected']='D_CURRENT_PARALLEL_CLEARANCE_UNPROVEN';return False
            if not self._parallel_selection_ready(parallel):
                self.dynamic_debug['proposal_rejected']='D_CURRENT_PARALLEL_SELECTION_RESERVE_UNPROVEN';return False
        if getattr(self,'independent_warmup_geometry',False):
            from .completion_space import current_completion_space
            feasibility=current_completion_space(d,proposal['pair'],pose,lead['track'],self.body,
                kwargs['speed_kmh'],self._dynamic_speed(),self._entry_speed())
            self.dynamic_debug['current_completion_space']=feasibility
            if not feasibility['proven']:
                if (getattr(self,'mixed_traffic_normal_enabled',False) and
                        feasibility.get('reason')==
                        'D_FRESH_PASSING_SPACE_UNPROVEN' and
                        kwargs['speed_kmh']<self._entry_speed()):
                    recovery=current_completion_space(d,proposal['pair'],pose,
                        lead['track'],self.body,self._entry_speed(),
                        self._dynamic_speed(),self._entry_speed())
                    self.dynamic_debug[
                        'entry_speed_completion_space']=recovery
                    if recovery['proven']:
                        # This is longitudinal speed permission only.  The
                        # same fixed geometry has already passed the current
                        # repeated-view parallel reservation above, but every
                        # rear, raw-body, map, controller and timed-traffic
                        # gate remains pending and is repeated before ENTRY.
                        self.dynamic_debug['proposal_kinematic_recovery']=dict(
                            ready=True,speed_cap_kmh=self._entry_speed(),
                            basis='CURRENT_OWNER_ENTRY_SPEED_COMPLETION_SPACE',
                            fixed_geometry_reused=True,
                            lateral_permission=False,entry_permission=False,
                            normal_guard_unchanged=True)
                        self._phase_f_longitudinal_recovery=dict(
                            self.dynamic_debug['proposal_kinematic_recovery'],
                            lead_id=lead['track']['id'],
                            tracker_session=value['tracker_session_id'])
                self.dynamic_debug['proposal_rejected']=feasibility['reason'];return False
        if math.dist(pose[:2],nearest[0][:2])>self.config.tracking_limit_m:
            self.dynamic_debug['proposal_rejected']='D_PREPARED_GEOMETRY_TRACKING_UNPROVEN';return False
        pair=proposal['pair']
        if (getattr(self,'independent_warmup_geometry',False) and
                getattr(self,'mixed_traffic_normal_enabled',False) and
                kwargs['speed_kmh']<self._entry_speed()):
            # This token authorizes only native-lane longitudinal recovery.
            # The prepared path is aligned to the measured pose and the
            # repeated-view parallel/completion gates above already passed,
            # but rear coverage, current raw bodies, map adoption, PP rollout
            # and timed traffic are still rechecked before any ENTRY.  Keeping
            # rear-lane evidence out of current-lane acceleration prevents the
            # fixed approach from expiring while retaining fail-closed lateral
            # admission.
            self.dynamic_debug['proposal_kinematic_recovery']=dict(
                ready=True,speed_cap_kmh=self._entry_speed(),
                basis='CURRENT_OWNER_ALIGNED_COMPLETION_SPACE',
                fixed_geometry_reused=True,lateral_permission=False,
                entry_permission=False,rear_permission_pending=True,
                actual_speed_rear_recheck_required=True,
                normal_guard_unchanged=True)
            self._phase_f_longitudinal_recovery=dict(
                self.dynamic_debug['proposal_kinematic_recovery'],
                lead_id=lead['track']['id'],
                tracker_session=value['tracker_session_id'])
        started=time.perf_counter();timing={};mark=started
        entry_end=d.get('entry_end_s')
        if (isinstance(entry_end,(int,float,np.integer,np.floating)) and
                not isinstance(entry_end,bool) and math.isfinite(float(entry_end))):
            rear=self._rear_proof(pair,pose,value,kwargs['speed_kmh'],
                float(entry_end)-native_station)
        else:
            # Preserve the original D caller contract for synthetic/legacy
            # proposals that have no immutable prepared entry endpoint.
            rear=self._rear_proof(pair,pose,value,kwargs['speed_kmh'])
        self.dynamic_debug['latest_rear']=rear
        timing['rear_ms']=(time.perf_counter()-mark)*1000;mark=time.perf_counter();self.dynamic_debug['admission_timing_ms']=timing
        if not rear['proven']:
            if (getattr(self,'mixed_traffic_normal_enabled',False) and
                    kwargs['speed_kmh']<self._entry_speed()):
                if (isinstance(entry_end,(int,float,np.integer,np.floating)) and
                        not isinstance(entry_end,bool) and
                        math.isfinite(float(entry_end))):
                    recovery_rear=self._rear_proof(pair,pose,value,
                        self._entry_speed(),float(entry_end)-native_station)
                else:
                    recovery_rear=self._rear_proof(pair,pose,value,
                        self._entry_speed())
                self.dynamic_debug['entry_speed_rear_coverage']=recovery_rear
                if recovery_rear['proven']:
                    # Hypothetical entry-speed coverage grants only native
                    # longitudinal acceleration.  ENTRY still requires the
                    # original rear proof above to pass again using the
                    # measured speed on a fresh source.
                    self.dynamic_debug['proposal_kinematic_recovery']=dict(
                        ready=True,speed_cap_kmh=self._entry_speed(),
                        basis='CURRENT_OWNER_ENTRY_SPEED_REAR_COVERAGE',
                        fixed_geometry_reused=True,
                        lateral_permission=False,entry_permission=False,
                        actual_speed_rear_recheck_required=True,
                        maximum_rear_speed_kmh=getattr(
                            self,'maximum_rear_traffic_speed_kmh',30.),
                        normal_guard_unchanged=True)
                    self._phase_f_longitudinal_recovery=dict(
                        self.dynamic_debug['proposal_kinematic_recovery'],
                        lead_id=lead['track']['id'],
                        tracker_session=value['tracker_session_id'])
            self.dynamic_debug['proposal_rejected']='D_CURRENT_REAR_COVERAGE_UNPROVEN'
            return False
        command_speed=self._entry_command_speed()
        if command_speed<self._entry_speed():
            # The fixed geometry and timed traffic remain certified at the
            # nominal entry speed.  A lower command can only be issued after
            # the same fresh raw/map rear proof covers its longer exposure.
            if (isinstance(entry_end,(int,float,np.integer,np.floating)) and
                    not isinstance(entry_end,bool) and
                    math.isfinite(float(entry_end))):
                command_rear=self._rear_proof(pair,pose,value,command_speed,
                    float(entry_end)-native_station)
            else:
                command_rear=self._rear_proof(pair,pose,value,command_speed)
            self.dynamic_debug['entry_command_rear_coverage']=command_rear
            if not command_rear['proven']:
                self.dynamic_debug['proposal_rejected']=\
                    'D_ENTRY_COMMAND_REAR_COVERAGE_UNPROVEN'
                return False
        self._optional_source_budget(value,.16)
        self.selected=proposal['selected'];self.pair=pair;self._road_area=getattr(self.network,'road_corridor',None);self._boundary_check_mode='avoidance';self._observation_curvature_limit=None;self._min_clearance=math.inf
        if proposal['owner_map_context']!=self._map_identity() or proposal['config']!=self.config or proposal['body']!=self.body:
            self._clear_proposed_selection();return False
        context=self._geometry_context()
        self._map_sweep_cache.update(((context,first,second),result) for first,second,result in proposal['map_proofs'])
        self._fixed_sweep_cache.update(proposal['fixed_sweeps'])
        timing['map_proof_adoption_ms']=(time.perf_counter()-mark)*1000;mark=time.perf_counter()
        window=control_local_path(d['points'],pose,max(20.,kwargs['speed_kmh']/3.6*3.))
        # Prepared GEOS/map objects remain in ONE owner thread. The separate
        # geometry worker owns its process-local copies; no map is queried by
        # the old NORMAL/PP ThreadPool concurrently after D62's native crash.
        normal=self.normal_guard.plan(window,groups,pose,**kwargs)
        timing['normal_ms']=(time.perf_counter()-mark)*1000;mark=time.perf_counter()
        if normal['blocked']:
            self._clear_proposed_selection();self.stop('D_ADMISSION_'+normal['reason']);return False
        self._optional_source_budget(value,.12)
        all_raw=tuple(self._inflate(p,self.config.observation_padding_m) for p in obstacle_polygons(groups))
        measured_reason=self._body_safety(pose,pose,all_raw)
        if measured_reason:
            self.dynamic_debug['proposal_rejected']='D_MEASURED_'+measured_reason;self._clear_proposed_selection();return False
        raw=tuple(self._inflate(p,self.config.observation_padding_m) for p in future_fixed_pieces(obstacle_polygons(groups),value,now_ns=time.time_ns()))
        static=tuple(tuple(part.exterior.coords)[:-1] for record in self.normal_guard.occupancy.static.tracks for part in collision_parts(record['shape']) if part.geom_type=='Polygon')
        speed=max(kwargs['speed_kmh'],self._dynamic_speed())
        reason=self._path_safety(d['points'],raw+static,speed,native_reference=True)
        timing['path_ms']=(time.perf_counter()-mark)*1000;mark=time.perf_counter()
        self._optional_source_budget(value,.085)
        if not reason:
            self._install_path_corridor(d['points'])
            reason=self._dynamic_rollout(d['points'],pose,speed,kwargs['actual_curvature'],raw)
        timing['rollout_ms']=(time.perf_counter()-mark)*1000;mark=time.perf_counter()
        self._optional_source_budget(value,.025)
        if reason:
            self.dynamic_debug['proposal_rejected']=reason;self._clear_proposed_selection();return False
        memory=getattr(getattr(self,'normal_guard',None),'occupancy',None)
        memory_debug=getattr(memory,'debug',{}) if memory is not None else {}
        prediction_tracks,prediction_aliases=_live_prediction_tracks(
            value['tracks'],memory_debug.get(
                'coalesced_missed_alias_owners',[]),
            value['source_stamp_ns'],getattr(
                self,'mixed_traffic_normal_enabled',False))
        if prediction_aliases:
            self.dynamic_debug['timed_prediction_coalesced_aliases']=dict(
                aliases=prediction_aliases,
                only_proven_missed_aliases_excluded=True,
                all_other_stale_tracks_fail_closed=True)
        prediction_options=dict(now_ns=time.time_ns(),source_ns=value['source_stamp_ns'],minimum_speed_kmh=min(kwargs['speed_kmh'],self._entry_speed()),horizon_s=2.3,margin_m=self.config.obstacle_margin_m+self.config.tracking_limit_m)
        risk=assess(d['points'],pose,speed,prediction_tracks,self.body,**prediction_options)
        self.dynamic_debug['latest_admission_prediction']=risk
        timing['timed_ms']=(time.perf_counter()-mark)*1000;timing['total_ms']=(time.perf_counter()-started)*1000
        observer=getattr(self,'admission_prediction_observer',None)
        if observer is not None:observer(d['points'],pose,speed,prediction_tracks,self.body,prediction_options,risk)
        if reason or not risk['ready'] or (time.time_ns()-value['source_stamp_ns'])/1e9>.5:
            self.dynamic_debug['proposal_rejected']=reason or (risk['reason'] if not risk['ready'] else 'D_ADMISSION_SOURCE_AGE_MARGIN')
            self._clear_proposed_selection();return False
        self._phase_f_longitudinal_recovery=None
        self.dynamic=d;self.state='AVOID_ENTRY';self.reason='';self.entry_commits+=1;self.dynamic_pose=pose;self._last_pose=pose
        self._original=self.pair.original;setattr(self,self.pair.side+'_lane',self.pair.adjacent)
        self.dynamic_debug.update(decision='ENTRY',geometry_prepared_off_callback=True,latest_observations_revalidated=True,plan={k:v for k,v in d.items() if k not in ('points','approach','entry','hold','back')},nominal_completion_is_not_live_permission=True)
        return True
    def _map_identity(self):
        return (self.network,getattr(self.network,'boundaries',None),getattr(self.network,'road_corridor',None),self.config,self.body)
    def _try_entry(self,reference,groups,pose,lead,value,kwargs):
        if not self.lateral_admission_allowed:
            self.dynamic_debug['lateral_admission_deferred_for_safe_follow']=True
            if value is not None and lead is not None:
                if getattr(self,'refresh_prepared_geometry_during_follow',False):
                    # Geometry can expire while optional admission is deferred.
                    # Apply the existing identity/remaining-distance checks;
                    # every live admission gate still runs after this branch.
                    self._prepare_during_warmup(reference,groups,pose,lead,value,kwargs)
                    self.dynamic_debug['follow_geometry_grants_no_permission']=True
                else:
                    self._refresh_normal_bank(kwargs)
                    self._prepare_proposal_if_idle(reference,groups,pose,lead,value,kwargs)
            return False
        self._refresh_normal_bank(kwargs)
        pending=self._proposal_future
        if pending is not None and pending.done():
            proposal=pending.result();proposal['owner_map_context']=self._proposal_map_context;self._proposal_future=None
            self.dynamic_debug['prepared_geometry_checks']=proposal['checks']
            self.dynamic_debug['prepared_geometry_rejections']=[
                {key:check[key] for key in
                 ('lane','clearance_offset_m','rejected',
                  'rejected_primitive') if key in check}
                for check in proposal['checks'] if isinstance(check,dict)]
            self.dynamic_debug['prepared_geometry_options']=proposal.get(
                'lane_options',[])
            try:
                if self._admit_proposal(proposal,reference,groups,pose,lead,value,kwargs):return True
            except PlanningTransactionDeferred:
                # Immutable geometry grants no permission. Reuse it only by
                # re-running ALL owner admission gates on a new source/pose.
                self._proposal_future=pending
                self.dynamic_debug['prepared_geometry_retained_for_fresh_revalidation']=True
                raise
            if self.state=='BLOCKED':return False
            if self.dynamic_debug.get('proposal_rejected')=='D_CURRENT_PARALLEL_CLEARANCE_UNPROVEN':
                self._proposal_future=pending
                self.dynamic_debug['prepared_geometry_retained_for_current_parallel_proof']=True
                return False
            if self.dynamic_debug.get('proposal_rejected')=='D_CURRENT_PARALLEL_SELECTION_RESERVE_UNPROVEN':
                self._proposal_future=pending
                self.dynamic_debug['prepared_geometry_retained_for_current_parallel_selection_reserve']=True
                return False
            if self.dynamic_debug.get('proposal_rejected')=='D_FRESH_PASSING_SPACE_UNPROVEN':
                self._proposal_future=pending
                self.dynamic_debug['prepared_geometry_retained_for_current_kinematic_proof']=True
                return False
            if self.dynamic_debug.get('proposal_rejected')=='D_CURRENT_REAR_COVERAGE_UNPROVEN':
                # Rear occupancy is live evidence. Keep the nonexecutable
                # geometry and rerun all admission gates on the next frame.
                self._proposal_future=pending
                self.dynamic_debug['prepared_geometry_retained_for_current_rear_proof']=True
                return False
            if self.dynamic_debug.get('proposal_rejected')=='D_ADMISSION_SOURCE_AGE_MARGIN' or (value is not None and (time.time_ns()-value['source_stamp_ns'])/1e9>.5):
                self._proposal_future=pending
                self.dynamic_debug['prepared_geometry_retained_for_fresh_revalidation']=True
                raise PlanningTransactionDeferred('D_ADMISSION_SOURCE_AGE_MARGIN_NO_SECOND_FOLLOW_COMPUTATION')
        self._prepare_proposal_if_idle(reference,groups,pose,lead,value,kwargs)
        return False
    def _prepare_proposal_if_idle(self,reference,groups,pose,lead,value,kwargs):
        # Preparation owns process-local geometry and grants no permission.
        # Safe following must not prevent future geometry from being ready.
        if self._proposal_future is None and self._lane_snapshot is not None:
            self._proposal_map_context=self._map_identity()
            # Node-bound asynchronous search helpers are not geometry inputs.
            arguments={k:v for k,v in kwargs.items() if k not in ('entry_search','return_search')}
            # Geometry-only preparation defers all transient/raw occupancy to
            # the owner. Avoid copying those large objects to the worker only
            # to discard them there; retain the exact lead and identity fields
            # consumed by immutable map/controller preparation.
            worker_lead=dict(track=dict(lead['track']))
            worker_value={key:value[key] for key in
                ('tracker_session_id','source_stamp_ns')}
            self._proposal_future=self._proposal_executor.submit(
                prepare_current,self._lane_snapshot,self.config,(),reference,
                (),pose,worker_lead,worker_value,arguments,
                self._proposal_generation)
        self.dynamic_debug['geometry_preparation_pending']=self._proposal_future is not None
    def _prepare_during_warmup(self,reference,groups,pose,lead,value,kwargs):
        self._refresh_normal_bank(kwargs)
        pending=self._proposal_future
        if pending is not None and pending.done():
            proposal=pending.result();plan=proposal.get('dynamic');pair=proposal.get('pair')
            keep=(proposal.get('accepted_geometry') and plan is not None and pair is not None
                and proposal.get('generation')==self._proposal_generation
                and proposal.get('tracker_session')==value['tracker_session_id']
                and proposal.get('lead_id')==lead['track']['id']
                and plan['approach_end_s']-pair.original_index.project(pose[:2])>=2.5)
            if not keep:self._proposal_future=None
        self._prepare_proposal_if_idle(reference,groups,pose,lead,value,kwargs)
        self.dynamic_debug['warmup_geometry_grants_no_permission']=True
    def plan(self,reference,groups,pose,*,route_waypoints=(),**kwargs):
        horizon=kwargs.get('control_horizon_m',
            getattr(self,'_control_horizon_m',20.))
        if (isinstance(horizon,bool) or not isinstance(horizon,(int,float)) or
                not math.isfinite(horizon) or horizon<=0.):
            return self.stop('D_INVALID_CONTROL_HORIZON')
        # DynamicPlanner owns its rollout instead of entering the base
        # ``plan`` wrapper that normally copies this callback input.  Keep the
        # owner on the same exact horizon already passed to the isolated
        # geometry worker and later used by Control. D/E continue receiving
        # their unchanged 20 m value; F receives its configured 25 m value.
        self._control_horizon_m=float(horizon)
        self._planning_transaction_value=None
        try:return self._plan(reference,groups,pose,route_waypoints=route_waypoints,**kwargs)
        except Exception:
            import traceback
            traceback.print_exc()
            raise
        finally:self._planning_transaction_value=None
    def _plan(self,reference,groups,pose,*,route_waypoints=(),**kwargs):
        if self.state=='BLOCKED':return self._result()
        self.dynamic_debug=dict(getattr(self,'dynamic_debug',{}))
        if getattr(self,'input_admitter',None) is not None:self.input_admitter()
        coverage=self.coverage_provider()
        if coverage.get('fixed_sensor_faults'):return self.stop('D_FIXED_SENSOR_INSTALLATION_CONTRACT_FAILED')
        if self.dynamic is not None and coverage.get('auxiliary_ready') is False:
            self.dynamic_debug=dict(getattr(self,'dynamic_debug',{}))
            self.dynamic_debug['auxiliary_failure']={k:v for k,v in coverage.items() if k not in ('rear_sensors','auxiliary_groups')}|dict(now_ns=time.time_ns(),sensor_sources=[(row['name'],row['ray'].source_ns) for row in coverage.get('rear_sensors',[])])
            return self.stop('D_AUXILIARY_REAR_SENSOR_STALE')
        groups=tuple(groups)+tuple(coverage.get('auxiliary_groups',[]))
        rear_sources=[dict(name=row['name'],source_ns=row['ray'].source_ns,sha256=row.get('ray_content_sha256')) for row in coverage.get('rear_sensors',[])]
        value=self.traffic_provider()
        value=self._prepare_mapped_normal_view(reference,groups,value)
        # Bind every safety consumer in this transaction to the exact mapped
        # tracking snapshot admitted above. Taking the latest mailbox again
        # inside SceneMemory can mix newer tracks with already captured raw
        # groups, defeat same-source geometry reuse and extend the serialized
        # callback. The outer ``plan`` finally block releases this pin before
        # the next transaction; all freshness and final publication gates stay
        # unchanged.
        self._planning_transaction_value=value
        now=time.time_ns();source=value.get('source_stamp_ns');age=(now-source)/1e9 if type(source)is int else math.inf
        valid=bool(value.get('ready') and -.05<=age<=.6 and kwargs.get('observation_valid',False))
        if not valid:
            self.dynamic_debug=dict(decision=(
                'RAW_NORMAL_TRACKING_UNAVAILABLE'
                if self.dynamic is None and self.state=='NORMAL' else
                'WAIT_TRACKING_SOURCE'),
                source_age_s=age if math.isfinite(age) else None,
                lateral_admission_allowed=False,
                current_raw_collision_safety_preserved=True)
            if self.dynamic is None and self.state=='NORMAL':
                return self._follow(reference,groups,pose,kwargs,
                    reason='D_TRACKING_UNAVAILABLE_RAW_NORMAL',
                    normal_clear=True)
            path=self.dynamic['points'] if self.dynamic is not None else reference
            result=self._result(path,speed_cap=0.);result['active']=self.dynamic is not None;return result
        if (not self.lateral_admission_allowed and self.dynamic is None
                and self.state=='NORMAL'):
            self.dynamic_debug=dict(
                decision='RAW_NORMAL_LATERAL_ADMISSION_DEFERRED',
                tracking_source_ns=source,
                tracking_source_age_s=age,
                current_raw_collision_safety_preserved=True)
            return self._follow(reference,groups,pose,kwargs,
                reason='D_TRACKING_LATERAL_PERMISSION_PENDING',
                normal_clear=True)
        # Bind any persisted Phase-F longitudinal-only recovery proof to the
        # current tracker owner session.  A tracker reset must never revive a
        # same-numbered lead ID from an earlier session.
        kwargs['tracker_session_id']=value.get('tracker_session_id')
        static_kwargs=dict(kwargs)
        static_kwargs.pop('tracker_session_id',None)
        if self.dynamic is not None:self.dynamic_debug['admitted_rear_sources']=rear_sources
        # A missing/expired moving track is uncertainty, never a static target.
        # Phase E additionally prevents a one-frame far-face fragment of one
        # already stable static vehicle from cancelling B's static maneuver.
        # The association grants no free space: all original LiDAR polygons
        # continue through the unchanged static collision validation.
        source_tracks=tuple(value.get('tracks',[]))
        tracks=list(source_tracks)
        moving_split_ids=moving_same_body_split_ids(tracks)
        if moving_split_ids:
            # Tracker ID splits may expose one mature MOVING owner and one
            # short missed UNKNOWN birth for the same physical body.  Remove
            # only that proven duplicate from traffic-state reasoning.  Raw
            # LiDAR groups and all path/body collision checks stay unchanged.
            tracks=[track for track in tracks
                if track.get('id') not in moving_split_ids]
            value=dict(value,tracks=tracks)
            self.dynamic_debug=dict(getattr(self,'dynamic_debug',{}))
            self.dynamic_debug.update(
                coalesced_moving_same_body_split_ids=sorted(moving_split_ids),
                moving_split_raw_obstacles_preserved=True)
        stale_static_unknown_ids=self._committed_static_stale_unknown_ids(
            tracks,value)
        if stale_static_unknown_ids:
            tracks=[track for track in tracks
                if track.get('id') not in stale_static_unknown_ids]
            self.dynamic_debug=dict(getattr(self,'dynamic_debug',{}))
            self.dynamic_debug.update(
                retired_stale_committed_static_unknown_ids=sorted(
                    stale_static_unknown_ids),
                stale_tracking_not_revalidated=True,
                current_raw_collision_safety_preserved=True)
        stationary_body_envelope_enabled=getattr(
            self,'stationary_body_envelope_enabled',False)
        fragment_partition=stationary_fragment_partition(tracks,
            phase_e_fragment_bridge=stationary_body_envelope_enabled)
        continuity_unknown=self._stationary_continuity(
            value,tracks,set(fragment_partition['stable_ids']))
        if continuity_unknown:
            continuity_ids={row['id'] for row in continuity_unknown}
            fragment_partition=dict(fragment_partition,
                continuity_unknown=continuity_unknown,
                unresolved_unknown=[row for row in fragment_partition['unresolved_unknown']
                    if row['id'] not in continuity_ids])
        memory=getattr(getattr(self,'normal_guard',None),'occupancy',None)
        retained_records=tuple((name,record) for name,record in
            getattr(memory,'vehicles',{}).items()
            if record.get('mapped_physical_infrastructure_raw_only') is not True)
        committed_static_owned_ids=(self._committed_static_owned_ids(
            tracks,value)|self._committed_static_retained_owned_ids(
                retained_records,value))
        if committed_static_owned_ids:
            fragment_partition=dict(fragment_partition,
                committed_static_owned_track_ids=sorted(
                    committed_static_owned_ids),
                unresolved_unknown=[row for row in
                    fragment_partition['unresolved_unknown']
                    if row['id'] not in committed_static_owned_ids],
                raw_obstacle_geometry_preserved=True)
        current_moving=any(t.get('motion')=='MOVING' and
            t.get('id') not in committed_static_owned_ids for t in tracks)
        current_unknown=bool(fragment_partition['unresolved_unknown'])
        traffic_risk=current_moving or current_unknown
        retained_values=tuple(record for _,record in retained_records)
        retained_moving=any(record.get('motion')=='MOVING' and
            name[1] not in committed_static_owned_ids
            for name,record in retained_records)
        retained_unknown=any(record.get('motion')=='UNKNOWN' and
            name[1] not in committed_static_owned_ids
            for name,record in retained_records)
        stable_static_dispatch=bool(fragment_partition['stable_ids'] or
            fragment_partition['recent_missed_static_owner_ids'] or
            fragment_partition['stationary_hypothesis_ids'] or
            continuity_unknown) and not traffic_risk
        if stationary_body_envelope_enabled and stable_static_dispatch:
            admitted_ids=(set(fragment_partition['stable_ids'])|
                set(fragment_partition['recent_missed_static_owner_ids'])|
                set(fragment_partition['stationary_hypothesis_ids'])|
                {row['id'] for row in continuity_unknown})
            envelopes=stationary_body_envelopes(tracks,admitted_ids)
            if envelopes:
                groups=groups+tuple(row['polygon'] for row in envelopes)
                fragment_partition=dict(fragment_partition,
                    conservative_body_envelope_ids=[row['id'] for row in envelopes],
                    body_envelope_support_tolerance_m=.6,
                    raw_obstacle_geometry_preserved=True)
        retained_mover=(retained_moving or
            (retained_unknown and not stable_static_dispatch))
        if fragment_partition['shadowed_unknown'] or continuity_unknown:
            self.dynamic_debug=dict(getattr(self,'dynamic_debug',{}))
            self.dynamic_debug['stationary_fragment_dispatch']=fragment_partition
        if self.dynamic is None and self.state!='NORMAL':
            if not (traffic_risk or retained_mover):
                result=self._run_static_plan(reference,groups,pose,value,
                    route_waypoints,static_kwargs)
                self.dynamic_debug=dict(result.get('dynamic_debug',{}))
                self.dynamic_debug['normal_scene_memory_timing_ms']=dict(
                    getattr(self.normal_guard.occupancy,'timing_ms',{}))
                self.dynamic_debug['normal_safety_timing_ms']=dict(
                    getattr(self.normal_guard,'timing_ms',{}))
                self.dynamic_debug['mapped_filter_timing_ms']=dict(
                    getattr(self,'_last_mapped_filter_timing_ms',{}))
                result['dynamic_debug']=self.dynamic_debug
                return result
            if self.state!='DETECT':
                unknown_only=(not current_moving and not retained_moving and
                    (current_unknown or retained_unknown))
                if unknown_only:
                    return self._revalidate_committed_static_unknown(
                        reference,groups,pose,value,route_waypoints,
                        static_kwargs,memory)
                envelope=getattr(self,'_committed_static_traffic_envelope',None)
                current=[]
                for track in tracks:
                    if track.get('motion') not in ('UNKNOWN','MOVING'):continue
                    shape=_exact_track_raw_shape(track,0.)
                    current.append(dict(id=track.get('id'),
                        motion=track.get('motion'),missed=track.get('missed'),
                        age_s=track.get('age_s'),observed_ns=track.get('observed_ns'),
                        raw_bounds=(tuple(float(x) for x in shape.bounds)
                            if shape is not None else None),
                        frozen_body_covers_raw=(bool(envelope.covers(shape))
                            if envelope is not None and shape is not None else False)))
                retained=[dict(track_id=name[1],tracker_session_id=name[0],
                    motion=row.get('motion'),source_ns=row.get('source_ns'),
                    observed_ns=row.get('observed_ns'),
                    frozen_body_covers_shape=(bool(envelope.covers(
                        row.get('shape'))) if envelope is not None and
                        row.get('shape') is not None else False))
                    for name,row in retained_records
                    if row.get('motion') in ('UNKNOWN','MOVING')]
                self.dynamic_debug['committed_static_traffic_stop']=dict(
                    stage=self.state,current_moving=current_moving,
                    current_unknown=current_unknown,
                    retained_moving=retained_moving,
                    retained_unknown=retained_unknown,
                    owned_track_ids=sorted(committed_static_owned_ids),
                    frozen_body_available=envelope is not None,
                    frozen_body_bounds=(tuple(float(x) for x in envelope.bounds)
                        if envelope is not None else None),
                    current_tracks=current,retained_tracks=retained,
                    current_raw_collision_safety_preserved=True)
                return self.stop('D_TRAFFIC_DURING_COMMITTED_STATIC_MANEUVER')
            # A one-source UNKNOWN ownership change must not destroy an
            # isolated entry search that is already computing.  Keep lateral
            # authority closed and run the normal raw-obstacle safety path;
            # a confirmed current/retained MOVING track still cancels the
            # static search immediately below.  No stale path is published:
            # the worker result remains private until a later fresh source
            # re-enters super().plan and passes its full live validation.
            unconfirmed_only=(not current_moving and not retained_moving and
                (current_unknown or retained_unknown))
            if unconfirmed_only:
                ahead=self._forward_uncertainty(value,memory,pose,reference)
                pending_state=self.state
                result=self._follow(reference,groups,pose,kwargs,
                    reason=('D_UNKNOWN_DURING_STATIC_SEARCH'
                        if ahead else 'D_UNKNOWN_BEHIND_STATIC_SEARCH'),
                    native_clear=not ahead,
                    normal_clear=(not ahead and getattr(
                        self,'mixed_traffic_normal_enabled',False)))
                if result.get('blocked'):return result
                self.state=pending_state
                proof=dict(
                    basis='ISOLATED_ENTRY_FUTURE_WITH_LATERAL_AUTHORITY_CLOSED',
                    current_source_unknown=current_unknown,
                    retained_unknown=retained_unknown,
                    current_moving=False,retained_moving=False,
                    forward_uncertainty=ahead,
                    current_raw_collision_safety_preserved=True,
                    future_result_not_published=True)
                self.dynamic_debug['static_entry_search_preserved']=proof
                result.update(state=pending_state,stage='DETECT',active=False,
                    dynamic_debug=self.dynamic_debug,
                    static_entry_search_preserved=proof)
                return result
            # Cancel only uncommitted static search; retain the normal guard,
            # its exact static history and last observed vehicle solids.
            completed=self.dynamic_completed;LaneCandidatePlanner.reset(self);self.dynamic_completed=completed
        if getattr(self,'reported_time_enabled',False) and (traffic_risk or retained_mover or self.dynamic is not None):
            from .reported_time import reported_time_view
            converted=reported_time_view(value)
            if converted is None:
                if self.dynamic is not None:
                    reason='D_KINEMATIC_TIME_UNPROVEN_DURING_MANEUVER'
                    self.begin_time_uncertainty_hold(reason,value.get('source_stamp_ns'),
                        value.get('tracker_session_id'))
                    return self._time_uncertainty_hold_result(reason)
                self.dynamic_debug=dict(kinematic_time_ready=False,
                    coalesced_moving_same_body_split_ids=sorted(moving_split_ids),
                    moving_split_raw_obstacles_preserved=True)
                lead=(self._stationary_time_warmup_lead(value,reference,pose)
                      if kwargs.get('motion_authorized',False) else None)
                if lead is not None:
                    self.dynamic_debug['time_warmup_longitudinal_proof']=dict(
                        basis='CURRENT_POSITION_STATIONARY_LEAD_BRAKING_V1',
                        lead_id=lead['track'].get('id'),gap_m=lead['gap_m'],
                        assumed_lead_speed_kmh=0.,raw_velocity_not_used=True,
                        current_source_only=True,lateral_permission=False,
                        entry_permission=False)
                normal_clear=(lead is None and
                    getattr(self,'mixed_traffic_normal_enabled',False) and
                    kwargs.get('motion_authorized',False) and
                    not self._forward_uncertainty(
                        value,memory,pose,reference))
                return self._follow(reference,groups,pose,kwargs,lead,
                    reason='D_KINEMATIC_TIME_WARMUP',
                    normal_clear=normal_clear)
            value=select_basis(converted,getattr(self,'prediction_time_basis',SOURCE_CLOCK))
            if self.dynamic is not None and self._time_uncertainty_hold_active:
                return self._time_uncertainty_hold_result(
                    'D_KINEMATIC_TIME_RECOVERY_VALIDATION')
        lead=self._lead(value,reference,pose)
        if self.dynamic is None and not kwargs.get('motion_authorized',False):
            self._refresh_normal_bank(kwargs)
            return self._follow(reference,groups,pose,kwargs,lead,'D_DISARMED_NO_LATERAL_PREPARATION')
        if self.dynamic is None:
            if lead is None:
                if traffic_risk or retained_mover:
                    adjacent=self._phase_f_adjacent_moving_traffic(
                        value,reference,pose,fragment_partition,memory)
                    if moving_split_ids:
                        adjacent.update(
                            coalesced_same_body_split_ids=sorted(moving_split_ids),
                            raw_obstacle_geometry_preserved=True)
                    self.dynamic_debug['phase_f_adjacent_traffic']=adjacent
                    if adjacent['proven']:
                        return self._run_static_plan(reference,groups,pose,
                            value,route_waypoints,static_kwargs)
                    ahead=self._forward_uncertainty(
                        value,memory,pose,reference)
                    normal_clear=(not ahead and getattr(
                        self,'mixed_traffic_normal_enabled',False))
                    return self._follow(reference,groups,pose,kwargs,
                        reason=('D_MOVING_OR_UNKNOWN_OBSERVATION_UNCERTAIN'
                            if ahead else 'D_TRAFFIC_BEHIND_KEEP_NATIVE'),
                        native_clear=not ahead,
                        normal_clear=normal_clear)
                result=self._run_static_plan(reference,groups,pose,value,
                    route_waypoints,static_kwargs)
                self.dynamic_debug=dict(result.get('dynamic_debug',{}))
                self.dynamic_debug['normal_scene_memory_timing_ms']=dict(
                    getattr(self.normal_guard.occupancy,'timing_ms',{}))
                self.dynamic_debug['normal_safety_timing_ms']=dict(
                    getattr(self.normal_guard,'timing_ms',{}))
                self.dynamic_debug['mapped_filter_timing_ms']=dict(
                    getattr(self,'_last_mapped_filter_timing_ms',{}))
                result['dynamic_debug']=self.dynamic_debug
                return result
            self.dynamic_debug=dict(lead_id=lead['track']['id'],gap_m=lead['gap_m'],lead_speed_kmh=lead['forward_speed_mps']*3.6,relative_speed_mps=kwargs['speed_kmh']/3.6-lead['forward_speed_mps'])
            if not kwargs.get('motion_authorized',False):return self._follow(reference,groups,pose,kwargs,lead,'D_DRIVE_DISABLED')
            if lead['track']['frames']<25 or lead['track'].get('motion_sigma_mps',1.)>.3:
                if getattr(self,'independent_warmup_geometry',False):
                    self._prepare_during_warmup(reference,groups,pose,lead,value,kwargs)
                return self._follow(reference,groups,pose,kwargs,lead,'D_VELOCITY_WARMUP')
            if not self._try_entry(reference,groups,pose,lead,value,kwargs):
                if self.state=='BLOCKED':return self._result()
                return self._follow(reference,groups,pose,kwargs,lead,'D_PASSING_UNPROVEN')
            self.dynamic_debug['admitted_rear_sources']=rear_sources
            return self._result(self.dynamic['points'],
                speed_cap=self._entry_command_speed()) # Admission checked the nominal geometry and lower-command rear exposure.
        d=self.dynamic
        if value['tracker_session_id']!=d['tracker_session']:return self.stop('D_TRACKER_SESSION_CHANGED')
        target=next((t for t in value['tracks'] if
            t['id']==d['lead_id'] and t['usable']),None)
        lead_identity_bridge=None;return_lead_handoff=None
        if target is None or target['missed']:
            handoff=_return_lead_handoff(self.state,d,
                getattr(self,'mixed_traffic_normal_enabled',False))
            if handoff is not None:
                return_lead_handoff=handoff
                self.dynamic_debug['return_lead_handoff']=handoff
            else:
                memory_debug=getattr(memory,'debug',{}) if memory is not None else {}
                replacement,replacement_proof=_phase_f_lead_handoff_target(
                    source_tracks,memory_debug.get(
                        'coalesced_missed_alias_owners',[]),d['lead_id'],
                    value['source_stamp_ns'],getattr(
                        self,'mixed_traffic_normal_enabled',False))
                if replacement is not None:
                    d['lead_id']=replacement['id'];target=replacement
                    self.dynamic_debug['lead_identity_handoff']=replacement_proof
                else:
                    target,lead_identity_bridge=_phase_f_lead_split_bridge(
                        source_tracks,d['lead_id'],value['source_stamp_ns'],
                        getattr(self,'mixed_traffic_normal_enabled',False))
                    if target is None:
                        return self.stop('D_LEAD_TRACK_UNAVAILABLE')
                    self.dynamic_debug['lead_identity_split_bridge']=\
                        lead_identity_bridge
        observed=obstacle_polygons(groups)
        raw=tuple(self._inflate(p,self.config.observation_padding_m) for p in observed);self._detected_count=len(raw);self._last_pose=pose;self._min_clearance=math.inf
        reason=self._body_safety(self.dynamic_pose or pose,pose,raw);self.dynamic_pose=pose
        if reason:return self.stop('D_MEASURED_'+reason)
        raw=tuple(self._inflate(p,self.config.observation_padding_m) for p in future_fixed_pieces(observed,value,now_ns=now))
        station=self.pair.original_index.project(pose[:2]);self._last_progress=station
        if self.state=='AVOID_ENTRY' and station>=d['entry_end_s']-.4:self.state='AVOID_HOLD'
        if self.state=='AVOID_HOLD' and station>=d['return_start_s']-.5:
            proof=return_clearance(self.pair.original_index,station,self.body,target,time.time_ns())
            if lead_identity_bridge is not None:
                proof['lead_identity_split_bridge']=dict(
                    lead_identity_bridge)
            self.dynamic_debug['return_gap_proof']=proof;gap=proof.get('conservative_gap_m')
            self.dynamic_debug['actual_estimated_front_gap_m']=gap
            if not proof['ready'] or gap<d['required_return_gap_m']:return self.stop('D_RETURN_FRONT_GAP_UNPROVEN')
            d['return_commit_proof']=dict(proof)
            self.state='RETURN';self.return_commits+=1
        path=d['points'];index=polyline_index(path);progress=index.project(pose[:2]);row=sample(path,max(0.,min(index.lengths[-1],progress)))
        if math.dist(pose[:2],row[0][:2])>self.config.tracking_limit_m:return self.stop('D_TRACKING_ERROR')
        window=control_local_path(path,pose,max(20.,kwargs['speed_kmh']/3.6*3.))
        mark=time.perf_counter();timing={};self.dynamic_debug['live_validation_timing_ms']=timing
        # ``observed`` was validated from these exact raw groups above.  The
        # preserved NORMAL safety function consumes the same tuple without
        # rebuilding every convex hull; all memory/body/path/visibility gates
        # still execute in their original order in this owner thread.
        retained=self.normal_guard.plan(
            window,prepared_obstacle_groups(observed),pose,**kwargs)
        self.dynamic_debug['retained_normal_safety']=retained.get('phase_a_normal_safety',{})
        timing['retained_normal_ms']=(time.perf_counter()-mark)*1000;mark=time.perf_counter()
        if retained['blocked']:return self.stop('D_RETAINED_'+retained['reason'])
        reason=self._path_safety(window,raw,kwargs['speed_kmh'],native_reference=True)
        timing['path_ms']=(time.perf_counter()-mark)*1000;mark=time.perf_counter()
        reacquisition_cap=None
        if not reason:
            time_evidence=value.get('kinematic_time') or {}
            force_reacquisition_cap=bool(
                self._time_uncertainty_reacquisition_active and
                (time_evidence.get('low_speed_continuation') is not None or
                 kwargs['speed_kmh']<
                    TIME_HOLD_REACQUISITION_RELEASE_SPEED_KMH))
            reason,reacquisition_cap=self._validate_live_rollout(
                path,pose,kwargs['speed_kmh'],kwargs['actual_curvature'],raw,
                force_reacquisition_cap=force_reacquisition_cap)
        timing['pp_rollout_ms']=(time.perf_counter()-mark)*1000;mark=time.perf_counter()
        prediction_speed=max(kwargs['speed_kmh'],self._dynamic_speed())
        memory_debug=getattr(memory,'debug',{}) if memory is not None else {}
        prediction_tracks,prediction_aliases=_live_prediction_tracks(
            value['tracks'],memory_debug.get(
                'coalesced_missed_alias_owners',[]),
            value['source_stamp_ns'],getattr(
                self,'mixed_traffic_normal_enabled',False))
        prediction_tracks,return_prediction_handoff=\
            _phase_f_return_prediction_tracks(prediction_tracks,source_tracks,
                memory_debug.get('coalesced_missed_alias_owners',[]),
                d['lead_id'],return_lead_handoff)
        if return_prediction_handoff:
            self.dynamic_debug['timed_prediction_return_lead_handoff']=\
                return_prediction_handoff[0]
        if lead_identity_bridge is not None:
            prediction_tracks=[target if track.get('id')==d['lead_id'] else
                track for track in prediction_tracks]
        if prediction_aliases:
            self.dynamic_debug['timed_prediction_coalesced_aliases']=dict(
                aliases=prediction_aliases,
                only_proven_missed_aliases_excluded=True,
                all_other_stale_tracks_fail_closed=True)
        prediction_options=dict(now_ns=now,source_ns=value['source_stamp_ns'],minimum_speed_kmh=min(kwargs['speed_kmh'],self._entry_speed() if self.state=='AVOID_ENTRY' else self._dynamic_speed()),margin_m=self.config.obstacle_margin_m+self.config.tracking_limit_m)
        risk=assess(path,pose,prediction_speed,prediction_tracks,self.body,**prediction_options);self.dynamic_debug['live_prediction']=risk
        timing['timed_traffic_ms']=(time.perf_counter()-mark)*1000
        if not risk['ready']:
            observer=getattr(self,'live_prediction_failure_observer',None)
            if observer is not None:observer(path,pose,prediction_speed,prediction_tracks,self.body,prediction_options,risk)
        if reason:return self.stop('D_LIVE_'+reason)
        if not risk['ready']:
            if self._time_uncertainty_reacquisition_active:
                return self._live_traffic_reacquisition_hold_result(path,risk)
            return self.stop('D_LIVE_'+risk['reason'])
        if (self._time_uncertainty_reacquisition_active and
                reacquisition_cap is None):
            self._complete_time_uncertainty_reacquisition()
        if self.state=='RETURN' and station>=d['return_end_s']:
            original=sample(self.pair.original,station);lateral=math.dist(pose[:2],original[0][:2]);heading=abs(heading_error(pose[2],math.atan2(original[1][1],original[1][0])))
            if lateral<=.15 and heading<=math.radians(8):
                self.dynamic=None;self.dynamic_completed+=1;self.state='NORMAL';self.selected=None;self.pair=None;self._road_area=None;self._d_path_corridor=None;self.normal_guard.previous_pose=pose
                self.dynamic_debug.update(decision='COMPLETED',actual_return_lateral_m=lateral)
                return self._result(reference)
        self.dynamic_debug['decision']=self.state
        cap=stage_speed_cap(self.state,self._dynamic_speed(),
            self._entry_command_speed(),retained.get('speed_cap_kmh'))
        if self.state=='AVOID_ENTRY' and self._entry_command_speed()<self._entry_speed():
            self.dynamic_debug['entry_command_regulation']=dict(
                commanded_speed_cap_kmh=self._entry_command_speed(),
                certified_geometry_speed_kmh=self._entry_speed(),
                rear_exposure_proved_at_command_speed=True)
        if reacquisition_cap is not None:
            cap=min(cap,reacquisition_cap)
            self.dynamic_debug['decision']='D_TRACKING_REACQUISITION'
            self.dynamic_debug['tracking_reacquisition']['commanded_speed_cap_kmh']=cap
        return self._result(path,speed_cap=cap)
