"""D-only dynamic passing; B static behavior is delegated outside an episode."""
import math,time
from concurrent.futures import ProcessPoolExecutor,TimeoutError as FutureTimeoutError
from multiprocessing import get_context
from copy import copy
import os
from shapely.errors import ShapelyError
from shapely.geometry import LineString,Polygon
from shapely.ops import unary_union
from .preparation import (initialize,prepare_current,filter_mapped_snapshot,
    validate_live_current,regenerate_phase_f_current)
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
    MAXIMUM_PREPARED_APPROACH_M,transition_length,ManeuverInfeasible)
from .traffic import assess,rectangle
from .scene_memory import (SceneMemory,DrivableStaticHistoryFilter,collision_parts,
    historical_unknowns_resolved_by_current_islands,
    moving_same_body_split_ids,moving_same_body_split_owners,
    _exact_track_raw_shape)
from .lane_clearance import clearance_pair,parallel_clearance
from .source_body_prior import observed_body_priors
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

# r222 measured a 6.39 km/h actual peak from the former 5 km/h command,
# crossing the unchanged 1.7 m/s continuation ceiling before the 2.4 s native
# window completed.  Keep more than 2 km/h of closed-loop overshoot margin
# instead of widening that evidence ceiling.
TIME_HOLD_REACQUISITION_SPEED_KMH=4.0
TIME_HOLD_STATIONARY_LIMIT_KMH=.15
TIME_HOLD_REACQUISITION_RELEASE_SPEED_KMH=3.5
PHASE_F_MINIMUM_PARALLEL_OFFSET_M=.95
PHASE_F_MAXIMUM_PARALLEL_OFFSET_M=.95
# Keep the lateral return boundary one metre inside the separately certified
# 16 m NORMAL handoff preview.  In the K-City F run the outermost 16 m paired
# vertex put the completed return at native station 169.034 m, where the
# unchanged 30 km/h delay-compensated PP proof measured 0.1599 m against the
# 0.15 m limit.  The preceding exact 15 m vertex passes that same proof while
# retaining the full 16 m Global Path preview and every live admission gate.
PHASE_F_PAIRED_NATIVE_HANDOFF_M=15.
# F keeps one full control horizon on the native lane for the measured
# acceleration to the 30 km/h ENTRY command plus the unchanged source-age
# reserve.  The same distance is included in the lead-gap proof below.
PHASE_F_PREPARED_APPROACH_M=30.0
# The current-owner rebuild already uses this bounded reduction while keeping
# the complete body, boundary, curvature and PP proofs.  Use the identical
# geometry in the independent preparation worker so D does not discard a
# repeatable larger-offset candidate that the owner itself can certify.
INDEPENDENT_PREPARED_TRANSITION_REDUCTION_M=2.

def _minimum_hold_transition_reduction(error):
    """Return only the transition shortening needed to recover mapped HOLD."""
    if (not isinstance(error,ManeuverInfeasible) or
            str(error)!='D_GEOMETRY_HOLD_SPACE_UNPROVEN'):
        return None
    context=getattr(error,'context',{})
    try:
        deficit=(float(context['entry_end_s'])+
            float(context['minimum_hold_m'])-
            float(context['latest_return_start_s']))
    except (KeyError,TypeError,ValueError):
        return None
    if not math.isfinite(deficit) or deficit<=0.:
        return None
    needed=deficit/2.
    if needed>INDEPENDENT_PREPARED_TRANSITION_REDUCTION_M:
        return None
    # Shortening moves ENTRY earlier and RETURN later by the same amount.
    # Keep a two-centimetre numerical reserve while choosing the smallest
    # possible change; every body, boundary, curvature and PP proof reruns.
    return min(INDEPENDENT_PREPARED_TRANSITION_REDUCTION_M,needed+.02)

def _parallel_source_body_priors(value,track):
    """Expose only validated same-source body evidence to clearance proof."""
    try:
        return tuple(proof for _,proof in observed_body_priors(value,track))
    except (KeyError,TypeError,ValueError,ShapelyError):
        return ()
# This is only the point at which the expensive physical rear proof becomes
# useful.  It grants no ENTRY permission: that proof still uses the exact
# measured speed and the unchanged 60 km/h rear-traffic/freshness contracts.
# The small band accommodates normal closed-loop speed tracking around the
# 30 km/h command (the successful r143 entry was measured at 28.65 km/h).
PHASE_F_REAR_PROOF_SPEED_BAND_KMH=1.5
# One 10 Hz owner turn plus the isolated live-worker handoff is observed
# before command-speed admission.  Reserve two turns only while physical
# acceleration is still pending; it is travel space, not extra source age.
PHASE_F_COMMAND_PREVALIDATION_RESERVE_S=.2
# A command-ready path can finish its first exact-source transaction just as
# the current traffic track enters a legitimate one-source gap. Keep one
# additional unchanged 0.6 s traffic-freshness lifetime as physical native-
# lane prefix. This changes no timestamp or permission threshold.
PHASE_F_COMMAND_SOURCE_RETRY_RESERVE_S=.6
# A committed F entry may meet a newly close lead prediction before lateral
# separation is complete. Re-prove only a small measured-speed envelope; the
# current source, 2 s horizon, collision margin and every prior live gate stay
# unchanged. The cap cannot jump directly back to the 30 km/h command.
PHASE_F_LIVE_TRAFFIC_SPEED_STEP_KMH=1.5
PHASE_F_MINIMUM_CONFLICT_ENTRY_SPEED_KMH=20.0
PHASE_F_CONFLICT_ENTRY_SPEED_STEP_KMH=5.0


def phase_f_prepared_link_continuation(pair,prepared_link,current_link,
        enabled):
    """Accept only forward progress inside the immutable paired corridor."""
    if (not enabled or pair is None or not isinstance(prepared_link,str) or
            not isinstance(current_link,str) or
            prepared_link==current_link):return False
    ids=[first for first,_ in getattr(pair,'ids',())]
    try:
        prepared_index=ids.index(prepared_link)
        current_index=ids.index(current_link)
    except ValueError:return False
    return current_index>=prepared_index

def phase_f_longitudinal_staging_gap(gap_m,lead_speed_mps,motion_sigma_mps,
        current_speed_kmh,command_speed_kmh,acceleration_mps2,
        remaining_approach_m):
    """Prove native-lane room before accelerating toward an F entry.

    This grants no lateral permission. It retains the existing six-metre
    standstill gap plus 1.5 s headway after the fastest configured
    acceleration through the still-native approach. A slower real
    acceleration lets the lead travel farther and is conservative here;
    every raw/timed/rear gate still runs before ENTRY.
    """
    values=(gap_m,lead_speed_mps,motion_sigma_mps,current_speed_kmh,
        command_speed_kmh,acceleration_mps2,remaining_approach_m)
    if (any(isinstance(value,bool) or not isinstance(value,(int,float,
            np.integer,np.floating)) or not math.isfinite(float(value))
            for value in values) or gap_m<0. or lead_speed_mps<0. or
            motion_sigma_mps<0. or current_speed_kmh<0. or
            command_speed_kmh<=0. or acceleration_mps2<=0. or
            remaining_approach_m<=0.):
        return dict(proven=False,
            reason='D_LONGITUDINAL_STAGING_INPUT_INVALID')
    initial=min(float(command_speed_kmh),float(current_speed_kmh))/3.6
    command=float(command_speed_kmh)/3.6
    acceleration=float(acceleration_mps2)
    distance=float(remaining_approach_m)
    acceleration_time=max(0.,(command-initial)/acceleration)
    acceleration_distance=(initial+command)*acceleration_time/2.
    if distance<=acceleration_distance and initial<command:
        travel_time=(-initial+math.sqrt(initial*initial+
            2.*acceleration*distance))/acceleration
    else:
        travel_time=(acceleration_time+
            max(0.,distance-acceleration_distance)/command)
    lead_upper=float(lead_speed_mps)+min(.3,float(motion_sigma_mps))
    closure=max(0.,distance-lead_upper*travel_time)
    retained_gap=6.+1.5*lead_upper
    required=retained_gap+closure
    proven=float(gap_m)>=required
    return dict(proven=proven,
        reason=('D_LONGITUDINAL_STAGING_GAP_PROVEN' if proven else
            'D_LONGITUDINAL_STAGING_GAP_UNPROVEN'),
        current_gap_m=float(gap_m),required_gap_m=required,
        retained_follow_gap_m=retained_gap,approach_closure_m=closure,
        approach_travel_time_s=travel_time,remaining_approach_m=distance,
        current_speed_kmh=float(current_speed_kmh),
        command_speed_kmh=float(command_speed_kmh),
        acceleration_mps2=acceleration,lead_upper_speed_mps=lead_upper,
        lateral_permission=False,entry_permission=False,
        normal_guard_unchanged=True)

def phase_f_staging_follow_speed_kmh(gap_m,lead_speed_kmh,required_gap_m):
    """Grow a proved F staging gap without stop/go against a moving lead."""
    if not all(isinstance(value,(int,float,np.integer,np.floating)) and
            not isinstance(value,bool) and math.isfinite(float(value))
            for value in (gap_m,lead_speed_kmh,required_gap_m)):
        raise ValueError('finite F staging follow inputs required')
    lead=max(0.,float(lead_speed_kmh))
    proportional=lead+.3*(float(gap_m)-float(required_gap_m))
    return max(0.,min(lead,max(.4*lead,proportional)))


def phase_f_preparation_reservation_speed_kmh(gap_m,lead_speed_kmh,
        required_gap_m,command_speed_kmh):
    """Continuously preserve the gap only while F geometry is unready."""
    values=(gap_m,lead_speed_kmh,required_gap_m,command_speed_kmh)
    if not all(isinstance(value,(int,float,np.integer,np.floating)) and
            not isinstance(value,bool) and math.isfinite(float(value))
            for value in values):
        raise ValueError('finite F preparation reservation inputs required')
    gap=float(gap_m);lead=max(0.,float(lead_speed_kmh))
    required=max(0.,float(required_gap_m));command=float(command_speed_kmh)
    if gap<required:
        return phase_f_staging_follow_speed_kmh(gap,lead,required)
    return max(0.,min(command,lead+.3*(gap-required)))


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


def _phase_f_prediction_moving_split_handoff(owner,alias,source_ns):
    """Use the newer measured face of one previously proved split body.

    SceneMemory first proves the identity while the new face is UNKNOWN and
    preserves that edge only while body and motion stay coincident.  Once the
    short face has a MOVING fit, its newer observation supersedes the older
    missed identity for timed prediction.  Its covariance is enlarged to
    enclose both filter centres; current raw and retained collision solids are
    still evaluated independently by the unchanged path/body checks.
    """
    if not isinstance(owner,dict) or not isinstance(alias,dict):return None
    owner_sigma=owner.get('motion_sigma_mps')
    if (owner.get('missed') is not True or owner.get('motion')!='MOVING' or
            owner.get('velocity_valid') is not True or
            owner.get('road_motion_conditioned') is not True or
            not isinstance(owner.get('frames'),int) or owner['frames']<10 or
            isinstance(owner_sigma,bool) or
            not isinstance(owner_sigma,(int,float)) or
            not math.isfinite(owner_sigma) or owner_sigma>.3 or
            type(owner.get('observed_ns'))is not int or
            owner.get('state_source_ns')!=source_ns or
            alias.get('motion')!='MOVING' or not alias.get('usable') or
            alias.get('velocity_valid') is not True or
            alias.get('road_motion_conditioned') is not True or
            not isinstance(alias.get('frames'),int) or
            not 5<=alias['frames']<=20 or
            type(alias.get('observed_ns'))is not int or
            alias.get('state_source_ns')!=source_ns or
            not owner['observed_ns']<alias['observed_ns']<=source_ns or
            source_ns-alias['observed_ns']>1_200_000_000):
        return None
    values=[];velocities=[]
    for track in (owner,alias):
        center=track.get('center_xy');length=track.get(
            'vehicle_length_model_m');width=track.get(
            'vehicle_width_model_m');heading=track.get('heading_rad')
        velocity=track.get('velocity_xy_mps')
        if (not isinstance(center,(list,tuple)) or len(center)!=2 or
                not isinstance(velocity,(list,tuple)) or len(velocity)!=2 or
                any(isinstance(value,bool) or
                    not isinstance(value,(int,float)) or not math.isfinite(value)
                    for value in (*center,*velocity,length,width,heading))):
            return None
        values.append((np.asarray(center,dtype=float),float(length),
                       float(width),float(heading)))
        velocities.append(np.asarray(velocity,dtype=float))
    first,second=values;delta=second[0]-first[0]
    first_speed=float(np.linalg.norm(velocities[0]))
    second_speed=float(np.linalg.norm(velocities[1]))
    heading_delta=abs(math.atan2(math.sin(first[3]-second[3]),
        math.cos(first[3]-second[3])))
    if (abs(first[1]-second[1])>.3 or abs(first[2]-second[2])>.3 or
            float(np.linalg.norm(delta))>min(first[1],second[1])/2.+.5 or
            heading_delta>math.radians(15.) or
            first_speed<=.3 or second_speed<=.3 or
            float(np.dot(velocities[0],velocities[1])/
                  (first_speed*second_speed))<math.cos(math.radians(20.))):
        return None
    try:covariance=np.asarray(alias['covariance'],dtype=float).copy()
    except (KeyError,TypeError,ValueError):return None
    if covariance.shape!=(4,4) or not np.isfinite(covariance).all():return None
    covariance[:2,:2]+=np.outer(delta,delta)/4.
    handed=dict(alias,covariance=covariance.tolist())
    source_motion=alias.get('d_source_motion')
    if isinstance(source_motion,dict):
        try:source_covariance=np.asarray(
            source_motion['covariance'],dtype=float).copy()
        except (KeyError,TypeError,ValueError):return None
        if (source_covariance.shape!=(4,4) or
                not np.isfinite(source_covariance).all()):return None
        source_covariance[:2,:2]+=np.outer(delta,delta)/4.
        handed['d_source_motion']=dict(source_motion,
            covariance=source_covariance.tolist())
    return handed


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
    excluded=set();proof=[];replacements={};bridges={};moving_handoffs={}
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
        handed=_phase_f_prediction_moving_split_handoff(
            owner,alias,source_ns)
        if handed is not None:
            moving_handoffs.setdefault(owner_id,[]).append((alias_id,handed))
            continue
        bridged=_phase_f_prediction_split_bridge(owner,alias,source_ns)
        if bridged is not None:
            bridges.setdefault(owner_id,[]).append((alias_id,bridged))
    for owner_id,candidates in moving_handoffs.items():
        # More than one newer face is ambiguous and therefore retains every
        # stale identity in the original fail-closed prediction.
        if len(candidates)!=1:continue
        alias_id,handed=candidates[0]
        replacements[alias_id]=handed;excluded.add(owner_id)
        proof.append(dict(alias_id=owner_id,owner_id=alias_id,
            kind='same_body_split_moving_handoff',
            older_observed_ns=by_id[owner_id].get('observed_ns'),
            newer_observed_ns=by_id[alias_id].get('observed_ns'),
            covariance_encloses_both_identity_centres=True,
            current_raw_solids_preserved=True,
            retained_collision_memory_preserved=True,
            stale_prediction_used_as_free_space=False))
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
    """Adopt only a current owner from SceneMemory's identity proof.

    A normal handoff uses a fully mature replacement.  A previously proved
    same-body UNKNOWN split may also become a short current MOVING face before
    the old lead's missed lease ends.  Reuse the stricter timed-prediction
    handoff for that transition so lead ownership and collision prediction do
    not disagree about the same physical body.
    """
    if (not enabled or type(lead_id)is not int or type(source_ns)is not int or
            not isinstance(alias_owners,list)):
        return None,None
    rows=[row for row in alias_owners if isinstance(row,dict) and
        row.get('alias_id')==lead_id and row.get('kind')=='track_handoff' and
        type(row.get('owner_id'))is int and row['owner_id']!=lead_id]
    split_rows=[row for row in alias_owners if isinstance(row,dict) and
        row.get('owner_id')==lead_id and row.get('kind')=='same_body_split' and
        type(row.get('alias_id'))is int and row['alias_id']!=lead_id]
    if len(rows)+len(split_rows)!=1:return None,None
    by_id={track.get('id'):track for track in tracks}
    if split_rows:
        alias_id=split_rows[0]['alias_id'];owner=by_id.get(lead_id)
        alias=by_id.get(alias_id)
        if (not isinstance(alias,dict) or alias.get('missed') is not False or
                alias.get('observed_ns')!=source_ns):
            return None,None
        handed=_phase_f_prediction_moving_split_handoff(
            owner,alias,source_ns)
        if handed is None:return None,None
        return handed,dict(ready=True,
            basis='SCENE_MEMORY_PROVEN_SPLIT_MOVING_HANDOFF',
            previous_lead_id=lead_id,current_lead_id=alias_id,
            source_ns=source_ns,current_owner_observed=True,
            identity_edge_established_while_unknown=True,
            covariance_encloses_both_identity_centres=True,
            same_body_motion_continuity_required=True,
            current_raw_solids_preserved=True,
            missing_vehicle_is_not_free_space=True,
            full_live_path_body_pp_and_traffic_validation_required=True)
    owner_id=rows[0]['owner_id'];owner=by_id.get(owner_id)
    if not isinstance(owner,dict):return None,None
    sigma=owner.get('motion_sigma_mps')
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
            basis='CURRENT_PAIRED_ADJACENT_LINK',
            lengths=tuple(pair.adjacent_index.lengths))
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
        basis='UNIQUE_DIRECTED_MGEO_PREDECESSOR_CHAIN',
        lengths=tuple(index.lengths))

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
    def __init__(self,*args,traffic_provider,coverage_provider,input_admitter=None,rear_commit_admitter=None,rear_evidence_refresher=None,rear_evidence_cost_observer=None,entry_speed_kmh=None,lane_clearance_offsets_m=(0.,.2,.35,.5),reported_time_enabled=False,prediction_time_basis=SOURCE_CLOCK,approach_distance_m=APPROACH_M,maximum_clearance_offset_m=.6,independent_warmup_geometry=False,native_global_handoff_m=0.,refresh_prepared_geometry_during_follow=False,cached_observation_properties=False,native_lane_clearance_headroom_m=0.,stationary_body_envelope_enabled=False,measured_steering_recovery_tolerance_rad=0.,early_road_offset_entry=False,minimum_road_offset_transition_m=0.,road_offset_proof_speed_cap_kmh=0.,maximum_rear_traffic_speed_kmh=30.,mixed_traffic_normal_enabled=False,dynamic_avoid_speed_kmh=None,entry_command_speed_kmh=0.,speed_recovery_acceleration_mps2=0.,active_source_reserve_s=.4,obstacle_worker_cpu_affinity=(),**kwargs):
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
        if (isinstance(active_source_reserve_s,bool) or
                not isinstance(active_source_reserve_s,(int,float)) or
                not math.isfinite(active_source_reserve_s) or
                not 0.<=active_source_reserve_s<=.6):
            raise ValueError('D active source reserve outside freshness bound')
        self.active_source_reserve_s=float(active_source_reserve_s)
        if (isinstance(speed_recovery_acceleration_mps2,bool) or
                not math.isfinite(speed_recovery_acceleration_mps2) or
                not 0.<=speed_recovery_acceleration_mps2<=5.):
            raise ValueError('D speed recovery acceleration invalid')
        self.speed_recovery_acceleration_mps2=float(
            speed_recovery_acceleration_mps2)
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
        self.input_admitter=input_admitter;self.rear_commit_admitter=rear_commit_admitter
        self.rear_evidence_refresher=rear_evidence_refresher
        self.rear_evidence_cost_observer=rear_evidence_cost_observer
        self.lateral_admission_allowed=True
        self.preparation_only=False
        self._time_uncertainty_hold_active=False;self._time_uncertainty_hold_session=None
        self._time_uncertainty_hold_source_ns=None;self._time_uncertainty_validation_sources=[]
        self._time_uncertainty_hold_events=[]
        self._time_uncertainty_reacquisition_active=False
        self.lane_clearance_offsets_m=tuple(lane_clearance_offsets_m)
        if not self.lane_clearance_offsets_m or any(not 0.<=x<=maximum_clearance_offset_m for x in self.lane_clearance_offsets_m):raise ValueError('D lane clearance offsets outside supported bound')
        self._proposal_executor=None;self._proposal_future=None
        self._proposal_refresh_future=None
        self._geometry_executor=None
        self._live_validation_executor=None
        self._owner_regeneration_future=None
        self._owner_regeneration_context=None
        self._proposal_generation=0;self._proposal_map_context=None
        self._proposal_refresh_map_context=None
        self._mapped_filter_future=None;self._mapped_filter_future_key=None
        self._mapped_filter_future_historical=False;self._mapped_filter_completed=None
        self._rear_commit_proof=None
        self._rear_proof_cache=None
        self._raw_traffic_provider=traffic_provider
        self._mapped_physical_filter=None;self._mapped_traffic_cache=None
        self._mapped_full_refresh=None;self._mapped_fast_path_key=None
        self._mapped_force_key=None
        self._planning_transaction_value=None
        self.traffic_provider=self._mapped_traffic_value;self.coverage_provider=coverage_provider;self.dynamic=None;self.dynamic_debug={};self.dynamic_completed=0;self.dynamic_pose=None
        self._phase_f_longitudinal_recovery=None
        self._phase_f_staging_gap=None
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
        state=super().__getstate__();state['traffic_provider']=None;state['_raw_traffic_provider']=None;state['_mapped_physical_filter']=None;state['_mapped_traffic_cache']=None;state['_mapped_filter_future']=None;state['_mapped_filter_future_key']=None;state['_mapped_filter_completed']=None;state['_rear_commit_proof']=None;state['_rear_proof_cache']=None;state['coverage_provider']=None;state['input_admitter']=None;state['rear_commit_admitter']=None;state['rear_evidence_refresher']=None;state['rear_evidence_cost_observer']=None;state['dynamic']=None;state['_proposal_executor']=None;state['_geometry_executor']=None;state['_live_validation_executor']=None;state['_owner_regeneration_future']=None;state['_owner_regeneration_context']=None;state['_proposal_future']=None;state['_proposal_refresh_future']=None;state['_proposal_warmup']=None;state['_proposal_map_context']=None;state['_proposal_refresh_map_context']=None;state['_stationary_history_session']=None;state['_stationary_track_history']={};state['_phase_f_longitudinal_recovery']=None;state['_phase_f_staging_gap']=None;state['_static_history_filter']=None;state['_planning_transaction_value']=None;state['_committed_static_traffic_envelope']=None;state['_committed_static_traffic_session']=None;state['_committed_static_alias_sources']={}
        return state
    def _async_mapped_traffic_value(self,value,key,historical_records,force):
        """Use only completed exact-source map results on the ROS owner.

        Until the isolated worker finishes, current raw polygons still enter
        NORMAL collision/visibility safety while this derived snapshot is
        marked unavailable.  Thus lateral admission stays closed without
        blocking fresh native-lane path and speed output.
        """
        future=getattr(self,'_mapped_filter_future',None);collected=False
        if future is not None and future.done():
            future_key=self._mapped_filter_future_key
            historical=self._mapped_filter_future_historical
            try:
                filtered,timing=future.result()
                self._mapped_filter_completed=(future_key,filtered,
                    dict(timing),historical)
            except Exception as error:
                self._mapped_filter_completed=None
                self._last_mapped_filter_timing_ms=dict(
                    async_worker_error=type(error).__name__,
                    raw_collision_geometry_preserved=True,
                    lateral_admission_allowed=False)
            self._mapped_filter_future=None
            self._mapped_filter_future_key=None
            self._mapped_filter_future_historical=False
            future=None;collected=True
        now_ns=time.time_ns();completed=self._mapped_filter_completed
        usable=None
        if completed is not None:
            completed_key,filtered,timing,historical=completed
            completed_source=completed_key[1]
            current_source=key[1]
            age=((now_ns-completed_source)/1e9
                if type(completed_source)is int else math.inf)
            usable=bool(completed_key[0]==key[0]
                and type(current_source)is int
                and type(completed_source)is int
                and completed_source<=current_source
                and 0<=current_source-completed_source<=600_000_000
                and -.05<=age<=.6
                and (not historical_records or historical))
            if usable:
                timing=dict(timing,async_worker=True,
                    completed_source_ns=completed_source,
                    current_source_ns=current_source,
                    completed_source_age_s=age,
                    raw_collision_geometry_preserved=True)
                self._last_mapped_filter_timing_ms=timing
        # Do not immediately put a renewal in front of geometry which the
        # just-completed snapshot may launch. The following owner cycle queues
        # it behind that proposal, preserving one bounded worker queue.
        if (future is None and not collected and
                (completed is None or completed[0]!=key)):
            executor=getattr(self,'_proposal_executor',None)
            if executor is not None:
                self._mapped_filter_future=executor.submit(
                    filter_mapped_snapshot,value,bool(historical_records))
                self._mapped_filter_future_key=key
                self._mapped_filter_future_historical=bool(
                    historical_records)
                future=self._mapped_filter_future
        if usable:
            self._mapped_traffic_cache=(completed[0][0],
                completed[0][1],completed[1])
            self._mapped_fast_path_key=None
            if force:self._mapped_force_key=None
            return completed[1]
        source=value.get('source_stamp_ns') if isinstance(value,dict) else None
        self._last_mapped_filter_timing_ms=dict(
            early='ASYNC_MAPPED_TRAFFIC_PENDING',async_worker=True,
            source_ns=source,historical_record_count=len(historical_records),
            raw_collision_geometry_preserved=True,
            lateral_admission_allowed=False)
        self._mapped_fast_path_key=None
        if force:self._mapped_force_key=None
        return dict(value,ready=False,
            reason='D_MAPPED_TRAFFIC_FILTER_PENDING',
            mapped_filter_pending=True)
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
        # MappedPhysicalInfrastructureFilter can reclassify only an exact
        # current-source UNKNOWN without valid velocity. If none exists and
        # SceneMemory has no such retained owner, its complete C3 scan cannot
        # change the traffic set. Keep every proved actor and every original
        # raw polygon; defer only map-history annotation until a real mapped
        # candidate appears. This removes the 300+ ms scan from ordinary F
        # traffic without granting free space or lateral permission.
        mapped_candidate=any(isinstance(track,dict)
            and track.get('motion')=='UNKNOWN'
            and track.get('velocity_valid') is not True
            and track.get('missed') is False
            and track.get('observed_ns')==source
            and track.get('state_source_ns')==source
            for track in tracks)
        if (traffic_hypothesis and not mapped_candidate
                and not historical_records and not force):
            timing=dict(early='PROVED_TRAFFIC_NO_MAPPED_CANDIDATE',
                source_age_s=source_age_s,
                raw_collision_geometry_preserved=True,
                tracked_actors_preserved=True,
                mapped_filter_cannot_change_traffic_set=True,
                historical_record_count=0,
                total=(time.perf_counter()-began)*1000.)
            self._last_mapped_filter_timing_ms=timing
            self._mapped_no_candidate_key=key
            self._mapped_fast_path_key=None
            self._mapped_traffic_cache=(session,source,value)
            return value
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
        if getattr(self,'_proposal_executor',None) is not None:
            return self._async_mapped_traffic_value(
                value,key,historical_records,force)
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
        if getattr(self,'_mapped_no_candidate_key',None)==key:return False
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
        refresh=getattr(self,'_proposal_refresh_future',None)
        if refresh is not None:refresh.cancel()
        owner_regeneration=getattr(
            self,'_owner_regeneration_future',None)
        if owner_regeneration is not None:owner_regeneration.cancel()
        self._proposal_future=None
        self._proposal_refresh_future=None
        self._proposal_refresh_map_context=None
        self._owner_regeneration_future=None
        self._owner_regeneration_context=None
        super().reset();self.dynamic=None;self.dynamic_debug={};self.dynamic_completed=0;self.dynamic_pose=None
        self._d_path_corridor=None
        self._time_uncertainty_hold_active=False;self._time_uncertainty_hold_session=None
        self._time_uncertainty_hold_source_ns=None;self._time_uncertainty_validation_sources=[]
        self._time_uncertainty_reacquisition_active=False
        self._phase_f_longitudinal_recovery=None
        self._phase_f_staging_gap=None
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

    def _hold_committed_static_tracking_gap(self,reference,groups,pose,
            value,route_waypoints,kwargs,age):
        """Keep a revalidated B/E path for steering while speed stays zero.

        Tracking is needed to distinguish moving traffic, but a transient gap
        cannot replace an already committed static path with the NORMAL
        reference at road speed. Repeat the static raw-body, map, boundary and
        controller checks, then require a newer ready source before motion.
        """
        static_kwargs=dict(kwargs);static_kwargs.pop('tracker_session_id',None)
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
        self.dynamic_debug['committed_static_tracking_source_hold']=dict(
            previous_stage=previous_state,current_stage=self.state,
            complete_static_plan_revalidated=True,
            current_raw_collision_safety_preserved=True,
            physical_boundary_checks_preserved=True,
            tracking_source_age_s=age if math.isfinite(age) else None,
            zero_speed_required=True,next_fresh_source_required=True,
            terminal_latch=False,normal_reference_not_substituted=True)
        result['dynamic_debug']=self.dynamic_debug
        if result.get('blocked'):
            return result
        return dict(result,blocked=False,active=True,
            reason='D_COMMITTED_STATIC_TRACKING_SOURCE_HOLD',
            speed_cap_kmh=0.)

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
    def begin_low_speed_time_reacquisition(self,source_ns,session):
        """Own a continuation immediately, before it can outrun its bound.

        A tracking or traffic hold can slow an already committed maneuver below
        the native estimator's observability floor without first creating a
        time-uncertainty hold.  The carried rate is valid only inside its fixed
        low-speed envelope, so start capped reacquisition as soon as that
        continuation appears.  This is not a zero-speed hold and grants no
        recovery source; every live planning gate still runs below.
        """
        if self.dynamic is None:return False
        if self._time_uncertainty_reacquisition_active:return True
        source_ns=source_ns if type(source_ns)is int else None
        self._time_uncertainty_reacquisition_active=True
        self._time_uncertainty_hold_session=session
        self._time_uncertainty_hold_source_ns=source_ns
        self._time_uncertainty_validation_sources=[]
        self._time_uncertainty_hold_events.append(dict(
            kind='low_speed_continuation_reacquisition',source_ns=source_ns,
            session=session,zero_speed_required=False,
            speed_cap_kmh=TIME_HOLD_REACQUISITION_SPEED_KMH,
            continuation_counts_as_native_recovery=False,
            full_live_validation_required=True,precision_limit_unchanged=.15))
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

    def _install_path_corridor(self,points,prepared_wkb=None):
        """Install an optimization certificate after exact path safety passed."""
        try:
            self._d_path_corridor=(CertifiedPathCorridor(self,points)
                if prepared_wkb is None else
                CertifiedPathCorridor.from_prepared_wkb(
                    self,points,prepared_wkb))
        except (AttributeError,TypeError,ValueError,ArithmeticError,ShapelyError):
            self._d_path_corridor=None

    def _body_safety(self,first,second,obstacles,*,prepared=None):
        certificate=getattr(self,'_d_path_corridor',None)
        if (self._check_phase in ('PATH_SWEEP','PP_ROLLOUT')
                and certificate is not None):
            geometry=self._body_geometry(first,second) if prepared is None else prepared
            if certificate.covers(self,geometry):
                # The certified tube replaces immutable map/boundary work
                # only. Every current LiDAR obstacle is still checked by the
                # unchanged owner method in path and rollout phases.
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
    def _live_traffic_stale_hold_result(self,path,risk):
        """Keep a committed path stopped while a missed track expires.

        ``D_TRAFFIC_TRACK_STALE`` means the unchanged 0.6 s contract cannot
        prove the timed sweep clear; it is not a predicted collision.  A
        terminal BLOCKED state prevented the next fresh tracking transaction
        from recovering even though motion had already been closed.  Preserve
        the fixed path (and therefore steering), command zero speed, and make
        every later source rerun the complete live safety chain.  Actual
        predicted conflicts and every raw-sensor/path fault remain terminal.
        """
        reason='D_LIVE_TRAFFIC_TRACK_STALE_HOLD'
        self.dynamic_debug['traffic_stale_hold']=dict(
            active=True,live_prediction_reason=risk.get('reason'),
            track=risk.get('track'),zero_speed_required=True,
            committed_path_preserved=True,
            source_freshness_limit_unchanged_s=.6,
            full_live_validation_required_for_release=True)
        self.dynamic_debug.update(decision=self.state,reason=reason)
        result=self._result(path,speed_cap=0.)
        result.update(reason=reason,live_traffic_stale_hold=True)
        return result
    def _phase_f_adaptive_live_prediction(self,path,pose,prediction_speed,
            prediction_tracks,prediction_options,risk,measured_speed):
        """Re-prove a bounded speed for the committed F pass/hold.

        This applies only to the overtaken lead before RETURN. A different
        vehicle, stale evidence, or any non-traffic live fault keeps its
        original response.  The exact source, horizon and margin are reused;
        an unresolved conflict still commands the existing zero-speed hold.
        """
        dynamic=getattr(self,'dynamic',None) or {}
        eligible=(getattr(self,'mixed_traffic_normal_enabled',False) and
            self.state in ('AVOID_ENTRY','AVOID_HOLD') and
            risk.get('reason')=='D_PREDICTED_TRAFFIC_CONFLICT' and
            risk.get('track')==dynamic.get('lead_id'))
        if not eligible:return risk,None,False
        adaptive_speed=min(float(prediction_speed),max(0.,float(
            measured_speed))+PHASE_F_LIVE_TRAFFIC_SPEED_STEP_KMH)
        adaptive_options=dict(prediction_options,
            minimum_speed_kmh=min(max(0.,float(measured_speed)),
                adaptive_speed))
        adaptive=assess(path,pose,adaptive_speed,prediction_tracks,
            self.body,**adaptive_options)
        self.dynamic_debug['phase_f_live_lead_speed_adaptation']=dict(
            full_command_rejection=dict(risk),
            measured_speed_kmh=float(measured_speed),
            validated_speed_cap_kmh=adaptive_speed,
            adaptive_prediction=dict(adaptive),
            same_source_and_horizon=True,
            collision_margin_unchanged=True,
            committed_path_unchanged=True)
        if adaptive.get('ready') is True:
            return adaptive,adaptive_speed,False
        return risk,None,True
    def _phase_f_adaptive_entry_command(self,proposal,d,pose,
            prediction_tracks,prediction_options,risk,command_speed,
            lead,value):
        """Select a lower conflict-only ENTRY cap without granting ENTRY."""
        eligible=(getattr(self,'mixed_traffic_normal_enabled',False) and
            risk.get('reason')=='D_PREDICTED_TRAFFIC_CONFLICT' and
            risk.get('track')==lead['track'].get('id') and
            command_speed>PHASE_F_MINIMUM_CONFLICT_ENTRY_SPEED_KMH)
        if not eligible:return None
        candidate=command_speed-PHASE_F_CONFLICT_ENTRY_SPEED_STEP_KMH
        candidates=[]
        while candidate>=PHASE_F_MINIMUM_CONFLICT_ENTRY_SPEED_KMH-1e-6:
            candidates.append(max(
                PHASE_F_MINIMUM_CONFLICT_ENTRY_SPEED_KMH,candidate))
            candidate-=PHASE_F_CONFLICT_ENTRY_SPEED_STEP_KMH
        proofs=[];selected=None
        for candidate in candidates:
            options=dict(prediction_options,
                minimum_speed_kmh=float(candidate))
            proof=assess(d['points'],pose,float(candidate),
                prediction_tracks,self.body,**options)
            proofs.append(dict(speed_kmh=float(candidate),result=proof))
            if proof.get('ready') is True:
                selected=float(candidate);break
        self.dynamic_debug['phase_f_adaptive_entry_command']=dict(
            nominal_command_speed_kmh=command_speed,
            minimum_conflict_entry_speed_kmh=
                PHASE_F_MINIMUM_CONFLICT_ENTRY_SPEED_KMH,
            candidates=proofs,selected_speed_kmh=selected,
            current_source_only=True,lateral_permission=False,
            entry_permission=False,collision_margin_unchanged=True,
            source_freshness_unchanged=True)
        if selected is None:return None
        proposal['adaptive_entry_command_speed_kmh']=selected
        d['adaptive_entry_command_speed_kmh']=selected
        self._set_phase_f_longitudinal_recovery(lead,value,selected,
            'TIMED_LEAD_CONFLICT_ADAPTIVE_ENTRY_NATIVE_ONLY',
            nominal_geometry_speed_kmh=self._entry_speed(),
            candidate_timed_prediction_proven=True,
            final_current_speed_prediction_required=True,
            final_current_speed_rear_recheck_required=True)
        return selected
    def _live_traffic_conflict_hold_result(self,path,risk):
        """Brake on a current predicted lead conflict and retry safely."""
        reason='D_LIVE_TRAFFIC_CONFLICT_HOLD'
        self.dynamic_debug['traffic_conflict_hold']=dict(
            active=True,live_prediction_reason=risk.get('reason'),
            track=risk.get('track'),time_s=risk.get('time_s'),
            gap_m=risk.get('gap_m'),zero_speed_required=True,
            committed_path_preserved=True,
            full_live_validation_required_for_release=True,
            collision_margin_unchanged=True,
            source_freshness_limit_unchanged_s=.6)
        self.dynamic_debug.update(decision=self.state,reason=reason)
        result=self._result(path,speed_cap=0.)
        result.update(reason=reason,live_traffic_conflict_hold=True)
        return result
    def _obstacle_safety(self,first,second,obstacles,*,prepared=None):
        original=super()._obstacle_safety
        bounds=getattr(self,'_d_rollout_collision_bounds',None)
        if bounds is None:return original(first,second,obstacles,prepared=prepared)
        return bounds.evaluate(self,first,second,obstacles,prepared,original)
    def _follow(self,reference,groups,pose,kwargs,lead=None,
            reason='D_TRACK_WARMUP',native_clear=False,normal_clear=False):
        phase_f_longitudinal_preparation=False
        phase_f_preparation_target_kmh=None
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
            distance_context=self.dynamic_debug[
                'normal_follow_distance_context']
            raw_available=distance_context.get('available_distance_m')
            raw_cap=normal.get('speed_cap_kmh')
            phase_f_forward_distance_proven=bool(
                getattr(self,'mixed_traffic_normal_enabled',False) and
                kwargs.get('motion_authorized',False) and
                reason=='D_MOVING_OR_UNKNOWN_OBSERVATION_UNCERTAIN' and
                getattr(self,'_phase_f_longitudinal_recovery',None) is None and
                isinstance(raw_available,(int,float)) and
                not isinstance(raw_available,bool) and
                math.isfinite(raw_available) and raw_available>0. and
                isinstance(raw_cap,(int,float)) and
                not isinstance(raw_cap,bool) and
                math.isfinite(raw_cap) and raw_cap>=0.)
            cap=(None if normal_clear else
                self._dynamic_speed() if native_clear else
                min(self._dynamic_speed(),self._entry_speed(),
                    self.config.avoid_speed_kmh,raw_cap)
                if phase_f_forward_distance_proven else 5.)
            if normal_clear:
                self.dynamic_debug['phase_f_behind_traffic_normal_speed']=dict(
                    basis='CURRENT_AND_RETAINED_TRAFFIC_STRICTLY_BEHIND_EGO',
                    lateral_planning_enabled=False,
                    normal_safety_speed_cap_unchanged=True,
                    forward_uncertainty_rejected=True)
            elif phase_f_forward_distance_proven:
                # A newly visible F vehicle has no velocity authority yet,
                # so lateral permission stays closed.  When (and only when)
                # Phase-A has already measured a finite current raw-body
                # conflict distance and produced its stopping/visibility cap,
                # use that stricter cap beneath F's configured 30 km/h
                # approach instead of imposing an unrelated 5 km/h drop.
                self.dynamic_debug[
                    'phase_f_forward_uncertainty_distance_proof']=dict(
                        available_distance_m=raw_available,
                        raw_safety_speed_cap_kmh=raw_cap,
                        unproven_motion_approach_cap_kmh=
                            self.config.avoid_speed_kmh,
                        selected_speed_cap_kmh=cap,
                        lateral_permission=False,entry_permission=False,
                        raw_collision_and_visibility_cap_unchanged=True,
                        tracking_freshness_limit_unchanged_s=.6)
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
            self._phase_f_staging_gap=None
        current=normal.get('speed_cap_kmh')
        if current is not None:cap=current if cap is None else min(cap,current)
        if reason=='D_KINEMATIC_TIME_REACQUISITION':
            cap=(TIME_HOLD_REACQUISITION_SPEED_KMH if cap is None else
                min(cap,TIME_HOLD_REACQUISITION_SPEED_KMH))
            self.dynamic_debug['kinematic_time_reacquisition']=dict(
                self.dynamic_debug.get('kinematic_time_reacquisition',{}),
                speed_cap_kmh=cap,lateral_permission=False,
                entry_permission=False,precision_limit_unchanged=.15,
                current_raw_lead_and_normal_safety_unchanged=True)
        if (lead is not None and
                getattr(self,'mixed_traffic_normal_enabled',False) and
                (getattr(self,'_proposal_future',None) is not None or
                 getattr(self,'_proposal_refresh_future',None) is not None)):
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
            recovery_cap=recovery.get('speed_cap_kmh')
            recovery_cap_valid=(isinstance(recovery_cap,(int,float)) and
                not isinstance(recovery_cap,bool) and
                math.isfinite(recovery_cap) and recovery_cap>0.)
            if recovery_ready and recovery_cap_valid:
                preparation_cap=min(self._dynamic_speed(),
                    self._entry_speed(),float(recovery_cap))
                preparation_reservation=None
                # Native-lane command-speed preparation grants no lateral or
                # ENTRY permission. Expose its exact target so Control can
                # settle at that target without weakening a lower NORMAL
                # collision or visibility cap.
                phase_f_longitudinal_preparation=True
                phase_f_preparation_target_kmh=preparation_cap
            else:
                preparation_cap=min(self._dynamic_speed(),
                    self._entry_speed(),self._entry_command_speed(),
                    self.config.avoid_speed_kmh)
                preparation_reservation=phase_f_longitudinal_staging_gap(
                    lead.get('gap_m'),max(0.,lead.get(
                        'forward_speed_mps',0.)),identity_sigma,
                    kwargs.get('speed_kmh',0.),
                    self._entry_command_speed(),
                    getattr(self,'speed_recovery_acceleration_mps2',0.),
                    PHASE_F_PREPARED_APPROACH_M)
                required=preparation_reservation.get('required_gap_m')
                if (isinstance(required,(int,float,np.integer,np.floating))
                        and not isinstance(required,bool) and
                        math.isfinite(float(required))):
                    reserved=phase_f_preparation_reservation_speed_kmh(
                        lead['gap_m'],lead['forward_speed_mps']*3.6,
                        required,self._entry_command_speed())
                    preparation_cap=min(preparation_cap,reserved)
                    preparation_reservation.update(
                        selected_speed_cap_kmh=preparation_cap,
                        instantaneous_strategy_only=True,
                        retained_as_permission=False,
                        lateral_permission=False,entry_permission=False)
            cap=min(cap,preparation_cap)
            self.dynamic_debug['phase_f_known_lead_follow'].update(
                geometry_preparation_speed_cap_kmh=preparation_cap,
                committed_dynamic_speed_kmh=self._dynamic_speed(),
                preparation_speed_basis=(
                    ('CURRENT_OWNER_PROVED_COMMAND_SPEED_RECOVERY'
                     if current_recovery else
                     'PERSISTED_CURRENT_OWNER_COMMAND_SPEED_RECOVERY')
                    if recovery_ready else
                    'CURRENT_RAW_FOLLOW_WITH_BOUNDED_PREPARATION_CAP'),
                kinematic_recovery_ready=recovery_ready,
                recovery_identity_motion_sigma_mps=(identity_sigma
                    if identity_sigma_valid else None),
                recovery_identity_sigma_basis=(
                    'ORIGINAL_SOURCE_TRACK' if
                    'motion_sigma_source_mps' in source_motion else
                    'CURRENT_TRACK'),
                persisted_kinematic_recovery=bool(
                    recovery_ready and not current_recovery),
                preparation_gap_reservation=preparation_reservation,
                geometry_preparation_grants_no_lateral_permission=True,
                current_raw_stopping_cap_unchanged=True)
        if lead is not None and getattr(
                self,'mixed_traffic_normal_enabled',False):
            staging=getattr(self,'_phase_f_staging_gap',None)
            track=lead.get('track',{})
            same=(isinstance(staging,dict) and
                staging.get('lead_id')==track.get('id') and
                staging.get('tracker_session')==kwargs.get(
                    'tracker_session_id'))
            if same and reason in ('D_KINEMATIC_TIME_WARMUP',
                    'D_VELOCITY_WARMUP'):
                # This token only reserves a useful future passing gap; it is
                # not a collision-safety authority.  During motion-time
                # warmup the current lead is deliberately represented as
                # stationary, so feeding that synthetic zero velocity into a
                # reservation made from an earlier moving estimate creates a
                # self-sustaining zero-speed deadlock.  Drop the strategy
                # token and keep the current-source stationary-lead headway,
                # NORMAL raw-body stopping cap and 5 km/h reacquisition cap.
                # A fresh measured source must rebuild staging before ENTRY.
                self._phase_f_staging_gap=None
                self.dynamic_debug['phase_f_known_lead_follow'].update(
                    longitudinal_staging_invalidated=True,
                    longitudinal_staging_invalidation_reason=reason,
                    current_raw_lead_and_normal_safety_unchanged=True,
                    lateral_permission=False,entry_permission=False)
            elif same:
                staging_cap=phase_f_staging_follow_speed_kmh(
                    lead['gap_m'],lead['forward_speed_mps']*3.6,
                    staging['required_gap_m'])
                cap=min(cap,staging_cap)
                self.dynamic_debug['phase_f_known_lead_follow'].update(
                    longitudinal_staging_active=True,
                    longitudinal_staging_required_gap_m=
                        staging['required_gap_m'],
                    longitudinal_staging_current_gap_m=lead['gap_m'],
                    longitudinal_staging_speed_cap_kmh=staging_cap,
                    staging_grants_no_lateral_permission=True)
            elif staging is not None:
                self._phase_f_staging_gap=None
        self.dynamic_debug.update(decision='FOLLOW',reason=reason,following_speed_kmh=cap)
        self.state='NORMAL';self._last_pose=pose
        result=self._result(reference,speed_cap=cap);result['active']=False
        result['phase_f_longitudinal_preparation']=\
            phase_f_longitudinal_preparation
        result['phase_f_preparation_target_kmh']=\
            phase_f_preparation_target_kmh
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
                    # Normal speed is safe only after this exact raw shape is
                    # proved behind Ego or outside the original route.  The
                    # previous unconditional continue fixed an off-corridor
                    # A428 fragment, but also ignored a newly deployed,
                    # same-lane Phase-F vehicle until its velocity classifier
                    # matured.  At 60 km/h that consumed the only safe entry
                    # approach before the unchanged tracking gates completed.
                    # Keep legacy callers without route geometry unchanged;
                    # production F always supplies its current reference.
                    if route is None:
                        continue
                    shape=_exact_track_raw_shape(track,
                        self.config.observation_padding_m)
                    if shape is None or shape.is_empty or not shape.is_valid:
                        return True
                    center=np.array((shape.centroid.x,shape.centroid.y))
                    if float((center-np.asarray(pose[:2]))@forward)<0.:
                        continue
                    if route_clear_unknown(track,shape):
                        continue
                    return True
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
    def _entry_command_speed(self):
        configured=min(self._entry_speed(),getattr(
            self,'entry_command_speed_kmh',self._entry_speed()))
        dynamic=getattr(self,'dynamic',None)
        adaptive=(dynamic.get('adaptive_entry_command_speed_kmh')
            if self.state=='AVOID_ENTRY' and isinstance(dynamic,dict)
            else None)
        if (isinstance(adaptive,(int,float)) and
                not isinstance(adaptive,bool) and math.isfinite(adaptive) and
                0.<adaptive<=configured):
            return float(adaptive)
        return configured
    def _proposal_entry_command_speed(self,proposal):
        configured=min(self._entry_speed(),getattr(
            self,'entry_command_speed_kmh',self._entry_speed()))
        adaptive=proposal.get('adaptive_entry_command_speed_kmh')
        if (isinstance(adaptive,(int,float)) and
                not isinstance(adaptive,bool) and math.isfinite(adaptive) and
                PHASE_F_MINIMUM_CONFLICT_ENTRY_SPEED_KMH<=adaptive<=configured):
            return float(adaptive)
        return configured
    def _active_prediction_command_speed(self):
        # ENTRY may deliberately command below its nominal 30 km/h geometry
        # certificate.  Its longer rear exposure is proved during admission;
        # the live forecast must therefore model the command Control actually
        # enforces, while measured speed remains the fail-closed upper bound.
        return (self._entry_command_speed() if self.state=='AVOID_ENTRY'
            else self._dynamic_speed())
    def _set_phase_f_longitudinal_recovery(self,lead,value,speed,basis,**evidence):
        """Publish native-lane speed recovery without lateral permission."""
        token=dict(ready=True,speed_cap_kmh=speed,basis=basis,
            fixed_geometry_reused=True,
            certified_geometry_speed_kmh=self._entry_speed(),
            lateral_permission=False,entry_permission=False,
            actual_speed_rear_recheck_required=True,
            maximum_rear_speed_kmh=getattr(
                self,'maximum_rear_traffic_speed_kmh',30.),
            normal_guard_unchanged=True,**evidence)
        self.dynamic_debug['proposal_kinematic_recovery']=token
        self._phase_f_longitudinal_recovery=dict(token,
            lead_id=lead['track']['id'],
            tracker_session=value['tracker_session_id'])
    def _phase_f_staging_proof(self,lead,value,current_speed_kmh,
            command_speed_kmh,remaining_approach_m):
        track=lead['track'];sigma=track.get('motion_sigma_mps')
        if (not isinstance(sigma,(int,float,np.integer,np.floating)) or
                isinstance(sigma,bool) or not math.isfinite(float(sigma))):
            sigma=math.inf
        proof=phase_f_longitudinal_staging_gap(
            lead.get('gap_m'),max(0.,lead.get('forward_speed_mps',0.)),sigma,
            current_speed_kmh,command_speed_kmh,
            self.speed_recovery_acceleration_mps2,remaining_approach_m)
        proof.update(lead_id=track.get('id'),
            tracker_session=value.get('tracker_session_id'))
        self.dynamic_debug['phase_f_longitudinal_staging']=proof
        self._phase_f_staging_gap=(None if proof['proven'] else dict(proof))
        if not proof['proven']:
            self._phase_f_longitudinal_recovery=None
        return proof
    def _phase_f_recovery_rear_window(self,pair,pose,value,command_speed_kmh,
            remaining_entry_distance_m,staging):
        """Defer rear permission to the single final ENTRY transaction.

        Native-lane acceleration remains governed by the current raw NORMAL
        collision, curvature, visibility and lead-follow caps.  The former
        strategy-only ray sweep granted no lateral permission, yet consumed
        the same short source lifetime immediately before the authoritative
        final sweep.  Keep the strategy certificate explicit but perform no
        duplicate physical calculation here; final admission still requires
        a fresh measured-speed sweep and exact-source commit reserve.
        """
        proof=dict(proven=True,
            reason='D_RECOVERY_REAR_PERMISSION_DEFERRED_TO_FINAL_ENTRY',
            recovery_strategy_only=True,
            physical_rear_sweep_deferred_to_final_entry=True,
            command_speed_kmh=command_speed_kmh,
            remaining_entry_distance_m=remaining_entry_distance_m,
            staging_proven=staging.get('proven') is True,
            lateral_permission=False,entry_permission=False,
            final_measured_speed_rear_recheck_required=True)
        self.dynamic_debug['phase_f_recovery_rear_window']=proof
        return proof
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
        if internal:
            ready=(isinstance(offset,(int,float,np.integer,np.floating)) and
                not isinstance(offset,bool) and math.isfinite(float(offset)) and
                PHASE_F_MINIMUM_PARALLEL_OFFSET_M<=float(offset)<=
                    PHASE_F_MAXIMUM_PARALLEL_OFFSET_M)
        else:
            # An unshifted adjacent centreline is safe for F only when it is
            # naturally wide enough to retain the same repeated-view reserve
            # required from an internal-offset candidate.  Treating
            # ``clearance_offset_m is None`` as automatically repeatable let
            # a marginal native lane win during warmup and then fail every
            # current owner proof while Ego drew alongside.
            gap=proof.get('minimum_gap_m')
            base=proof.get('selection_required_gap_m',.85)
            reserve=proof.get('repeated_view_evolution_reserve_m',.35)
            native_required=(float(base)+float(reserve)
                if all(isinstance(value,(int,float,np.integer,np.floating))
                    and not isinstance(value,(bool,np.bool_)) and
                    math.isfinite(float(value)) for value in (base,reserve))
                else math.inf)
            ready=(isinstance(gap,(int,float,np.integer,np.floating)) and
                not isinstance(gap,(bool,np.bool_)) and
                math.isfinite(float(gap)) and float(gap)>=native_required)
            proof['phase_f_native_candidate_selection_required_gap_m']=\
                native_required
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
        # One owner transaction can ask the same immutable ray/pose geometry
        # for actual-speed, recovery and final-commit decisions.  The old path
        # rebuilt every target and repeated every ray query, consuming the
        # source lifetime it was about to validate.  Reuse only an exact-key
        # successful physical certificate inside this transaction.  A newer
        # rear epoch, tracking source, pose, pair or distance is a cache miss;
        # freshness is rechecked above and the exact 0.4 s commit gate remains
        # authoritative after this function.
        sources=tuple(sorted((str(r['name']),int(r['ray'].source_ns))
            for r in sensors))
        cache=getattr(self,'_rear_proof_cache',None)
        cache_key=(id(pair),tuple(map(float,pose)),stamp,
            None if minimum_ego_speed_kmh is None else
                float(minimum_ego_speed_kmh),
            None if remaining_entry_distance_m is None else
                float(remaining_entry_distance_m),sources,
            evidence.get('auxiliary_source_ns'),
            evidence.get('evidence_published_ns'))
        if isinstance(cache,dict) and cache_key in cache:
            return dict(cache[cache_key],
                transaction_rear_certificate_reused=True)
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
        target_rows=[]
        for distance in np.arange(2.,rear+1.,2.):
            at=reference['station_m']-distance
            rear_sample=sample(reference['points'],at,reference['lengths'])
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
                xy=center+offset*np.array((-rear_tangent[1],rear_tangent[0]))
                sensor_targets=[]
                for row in sensors:
                    epoch=row['ego_source_pose'];c=math.cos(epoch[2]);s=math.sin(epoch[2]);delta=xy-np.asarray(epoch[:2])
                    sensor=(delta[0]*c+delta[1]*s-row['offset_x_m'],-delta[0]*s+delta[1]*c-row['offset_y_m'])
                    sensor_targets.append(sensor)
                target_rows.append(dict(distance_m=float(distance),
                    offset_m=float(offset),sensor_targets=sensor_targets))
        sensor_proofs=[]
        for sensor_index,row in enumerate(sensors):
            targets=[target['sensor_targets'][sensor_index]
                     for target in target_rows]
            batched=getattr(row['ray'],'support_many',None)
            if callable(batched):
                proofs=batched(targets,now_ns=now,
                    minimum_belt_z=row['minimum_belt_z'],
                    maximum_belt_z=row['maximum_belt_z'])
            else:
                proofs=[row['ray'].support(target,now_ns=now,
                    minimum_belt_z=row['minimum_belt_z'],
                    maximum_belt_z=row['maximum_belt_z'])
                    for target in targets]
            if len(proofs)!=len(target_rows):
                raise ValueError('D_REAR_BATCH_RESULT_SIZE_MISMATCH')
            sensor_proofs.append([
                dict(proof,sensor=row['name']) for proof in proofs])
        for index,target in enumerate(target_rows):
            proof=[values[index] for values in sensor_proofs]
            rows.append(dict(distance_m=target['distance_m'],
                offset_m=target['offset_m'],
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
        result=dict(proven=bool(rows) and all(x['proven'] for x in rows),rear_distance_m=rear,entry_distance_m=entry_distance,rear_exposure_duration_s=duration,distance_basis=distance_basis,targets=len(rows),supported=sum(x['proven'] for x in rows),unproven=sum(not x['proven'] for x in rows),continuous_supported_through_m=continuous_supported_through,first_unproven_distance_m=first_unproven_distance,first_unproven_offsets_m=first_unproven_offsets,sensor_names=[r['name'] for r in sensors],rear_evidence_sources=sorted((str(r['name']),int(r['ray'].source_ns)) for r in evidence.get('rear_sensors',sensors)),auxiliary_source_ns=evidence.get('auxiliary_source_ns'),evidence_published_ns=evidence.get('evidence_published_ns'),maximum_rear_speed_kmh=maximum_rear_speed,assumption=('D_POSTED_SPEED_LANE_KEEPING_TRAFFIC' if maximum_rear_speed==30. else 'F_CONFIGURED_MIXED_TRAFFIC_REAR_SPEED_BOUND'),rear_reference_basis=reference['basis'],rear_extension_link_ids=reference['extension_link_ids'],available_rear_m=reference['available_rear_m'])
        if isinstance(cache,dict) and result['proven']:
            cache[cache_key]=result
        return result
    def _observed_rear_proof(self,*args,**kwargs):
        """Measure successful physical sweeps for the final-source scheduler.

        Cached certificates do not represent the work that a fresh final rear
        epoch must still complete, and failed/partial sweeps must not train a
        smaller positive-proof budget.
        """
        started=time.perf_counter()
        result=self._rear_proof(*args,**kwargs)
        elapsed=time.perf_counter()-started
        if (result.get('proven') and
                not result.get('transaction_rear_certificate_reused')):
            observer=getattr(self,'rear_evidence_cost_observer',None)
            if observer is not None:observer(elapsed)
        return result
    def _native_entry_section(self,pair):
        from .native_section import (first_native_section,
            with_paired_native_handoff)
        extension=getattr(self,'native_global_handoff_m',0.)
        if (extension>0. and getattr(
                self,'mixed_traffic_normal_enabled',False)):
            return with_paired_native_handoff(pair,self.network,
                min(extension,PHASE_F_PAIRED_NATIVE_HANDOFF_M))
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
        source_body_priors=_parallel_source_body_priors(value,lead['track'])
        refresh_floor=kwargs.get(
            'proposal_clearance_offset_exclusive_floor_m')
        if (refresh_floor is not None and
                (isinstance(refresh_floor,bool) or
                 not isinstance(refresh_floor,(int,float)) or
                 not math.isfinite(refresh_floor) or refresh_floor<0.)):
            raise ValueError('D_INVALID_PROPOSAL_CLEARANCE_OFFSET_FLOOR')
        jobs=[(option,offset,None) for option in sorted(
            snapshot.options,key=lambda option:option.hops)
            for offset in sorted(self.lane_clearance_offsets_m,reverse=True)
            if refresh_floor is None or offset>refresh_floor+1e-9]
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
                            candidate,lead['track'],self.body,parallel_age,
                            source_body_priors=source_body_priors,
                            source_stamp_ns=source_stamp)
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
                preferred_offset=.5
                if isinstance(hint,dict):
                    hinted_preferred=hint.get(
                        'preferred_repeatable_offset_m',preferred_offset)
                    if (isinstance(hinted_preferred,
                            (int,float,np.integer,np.floating)) and
                            not isinstance(hinted_preferred,(bool,np.bool_)) and
                            math.isfinite(float(hinted_preferred)) and
                            float(hinted_preferred)>=0.):
                        preferred_offset=float(hinted_preferred)
                repeatable_width=(proven and
                    offset>=preferred_offset-1e-9)
                if (getattr(self,'mixed_traffic_normal_enabled',False) and
                        offset!=0. and not (
                            PHASE_F_MINIMUM_PARALLEL_OFFSET_M<=offset<=
                            PHASE_F_MAXIMUM_PARALLEL_OFFSET_M)):
                    continue
                ranked.append((option,offset,hint,score,ordinal,proven,
                    selection_ready,repeatable_width))
            # Prefer the smallest candidate that already carries the
            # repeated-view reserve.  If none is ready in this immutable
            # view, start at the smallest proven repeatable-width offset and
            # increase only as map/body preparation rejects it.  Scanning
            # from 1.0 m downward consumed usable link distance on boundary
            # checks before reaching the 0.5--0.6 m candidates.  Subpreferred
            # candidates still fall back to largest measured gap so refresh
            # cannot become pinned on a 0.2 m .7 m-only path.  This changes
            # search order only: every candidate still has to pass map/body/
            # PP preparation, and the owner repeats the full current-source
            # selection, rear and timed-traffic proofs before ENTRY.
            phase_f=getattr(self,'mixed_traffic_normal_enabled',False)
            def preparation_rank(row):
                if not phase_f:
                    # D's worker grants no traffic permission. Prepare the
                    # smallest already-proven repeatable width first; owner
                    # admission will apply the current selection reserve and
                    # request a larger configured offset only if needed.
                    # This avoids spending the finite approach checking wider
                    # candidates that the immutable map rejects at its outer
                    # boundary.
                    if row[7]:return (0,row[1],not row[6],-row[3],row[4])
                    if row[5]:return (1,-row[3],-row[1],row[4])
                    return (2,-row[3],-row[1],row[4])
                if row[6]:return (0,row[1],-row[3],row[4])
                if row[7]:return (1,row[1],-row[3],row[4])
                if row[5]:return (2,-row[3],-row[1],row[4])
                return (3,-row[3],-row[1],row[4])
            jobs=[(option,offset,hint)
                for option,offset,hint,_,_,_,_,_ in sorted(
                    ranked,key=preparation_rank)]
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
                parallel=parallel_clearance(pair,lead['track'],self.body,
                    parallel_age,source_body_priors=source_body_priors,
                    source_stamp_ns=source_stamp)
                check['parallel_reservation']=parallel
                if not parallel['proven']:check['rejected']='D_PARALLEL_CLEARANCE_RESERVATION_UNPROVEN';continue
                if not self._parallel_selection_ready(parallel):check['rejected']='D_PARALLEL_SELECTION_RESERVE_UNPROVEN';continue
            if not geometry_only:
                rear=self._observed_rear_proof(
                    pair,pose,value,kwargs['speed_kmh']);check['rear']=rear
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
            maneuver_options=dict(minimum_handoff_tail_m=
                self._rollout_distance(self._dynamic_speed())+3.,
                initial_speed_kmh=kwargs['speed_kmh'],
                entry_speed_kmh=entry_speed_kmh,approach_m=approach_m,
                geometry_only=independent_geometry,
                maximum_prepared_approach_m=(PHASE_F_PREPARED_APPROACH_M
                    if phase_f_preparation else PREPARED_APPROACH_M))
            transition_reduction=(INDEPENDENT_PREPARED_TRANSITION_REDUCTION_M
                if phase_f_preparation else 0.)
            try:
                m=maneuver(pair,pose,kwargs['actual_curvature'],
                    self._dynamic_speed(),lead['track'],self.body,
                    transition_reduction_m=transition_reduction,
                    **maneuver_options)
            except ManeuverInfeasible as error:
                retry=(_minimum_hold_transition_reduction(error)
                    if independent_geometry and not phase_f_preparation
                    else None)
                if retry is None:
                    check['rejected']=str(error)
                    check['infeasible_context']=getattr(error,'context',{})
                    continue
                check['adaptive_hold_transition_reduction_m']=retry
                check['adaptive_hold_original_context']=dict(error.context)
                try:
                    m=maneuver(pair,pose,kwargs['actual_curvature'],
                        self._dynamic_speed(),lead['track'],self.body,
                        transition_reduction_m=retry,**maneuver_options)
                except ValueError as retry_error:
                    check['rejected']=str(retry_error)
                    check['infeasible_context']=getattr(
                        retry_error,'context',{})
                    continue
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
                risk=assess(m['points'],pose,max(kwargs['speed_kmh'],self._dynamic_speed()),[t for t in value['tracks'] if t.get('lane') is not None and t.get('heading_rad') is not None],self.body,now_ns=time.time_ns(),source_ns=value['source_stamp_ns'],minimum_speed_kmh=measured_speed,margin_m=self.config.obstacle_margin_m+self.config.tracking_limit_m,maximum_stale_track_speed_kmh=(self.maximum_rear_traffic_speed_kmh if getattr(self,'mixed_traffic_normal_enabled',False) else None),protected_track_ids=(lead['track']['id'],))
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
    def _regenerate_phase_f_owner_plan(self,proposal,pose,lead,value,kwargs):
        """Build the executable path from current state, never worker time.

        The process worker selects and map-checks an immutable lane pair.  Its
        pose-relative approach can be consumed before the serialized owner
        receives the result.  Rebuilding only the inexpensive trajectory here
        removes that stale-state coupling; caller-side map/body/primitive/PP,
        timed-traffic, rear and freshness proofs still run before ENTRY.
        """
        pair=proposal.get('pair')
        if pair is None:
            self.dynamic_debug['proposal_rejected']=\
                'D_PREPARED_PAIR_UNAVAILABLE'
            return None
        # The worker's 30 m horizon is preparation lifetime, not executable
        # straight travel.  Reusing all 30 m here delayed the 24 m transition
        # until after a safely detected lead and correctly failed the live
        # BODY_COLLISION sweep.  Size the frozen owner approach from physical
        # acceleration plus two unchanged 0.6 s source transactions: one at
        # the measured speed and one at the ENTRY command.  The terminal 2.5 m
        # reserve and the 30 m upper bound are unchanged.
        measured=max(0.,float(kwargs['speed_kmh']))/3.6
        entry=self._entry_command_speed()/3.6
        acceleration=max(0.,getattr(
            self,'speed_recovery_acceleration_mps2',0.))
        acceleration_distance=(max(0.,entry*entry-measured*measured)/
            (2.*acceleration) if acceleration>0. else 0.)
        command_ready_compaction=(
            proposal.get('command_ready_compaction') is True)
        active_source_reserve=getattr(self,'active_source_reserve_s',.4)
        if command_ready_compaction:
            # The first owner path reserves acceleration and source retries
            # while Ego is still below the 30 km/h ENTRY command. Once that
            # command is measured, keeping the old long straight prefix only
            # increases rear-lane exposure and can exceed real LiDAR range.
            # The process starts from the scheduling pose, so reserve the
            # complete unchanged 0.6 s source lifetime here.  Collection then
            # proves that the configured active-source reserve still remains;
            # this accounts for worker execution without weakening either
            # freshness threshold. The owner-side recovery-distance gate
            # remeasures any still-required acceleration after collection;
            # embedding the scheduling-time acceleration here duplicated it
            # even when Ego had already reached 30 km/h, lengthening rear
            # exposure by two metres in r209. Every live collision, boundary,
            # rear and freshness gate still reruns.
            owner_required=entry*(.6+
                PHASE_F_COMMAND_SOURCE_RETRY_RESERVE_S)+2.5
            owner_approach=max(4.,math.ceil(owner_required*2.)/2.)
        else:
            prevalidation_reserve=(entry*
                PHASE_F_COMMAND_PREVALIDATION_RESERVE_S
                if acceleration_distance>0. else 0.)
            owner_required=(acceleration_distance+measured*.6+
                entry*.6+prevalidation_reserve+2.5)
            owner_approach=min(PHASE_F_PREPARED_APPROACH_M,
                max(PREPARED_APPROACH_M,owner_required))
        prepared_reduction=(proposal.get('dynamic') or {}).get(
            'transition_reduction_m',
            INDEPENDENT_PREPARED_TRANSITION_REDUCTION_M)
        if (isinstance(prepared_reduction,bool) or not isinstance(
                prepared_reduction,(int,float)) or not math.isfinite(
                prepared_reduction) or not 0.<=prepared_reduction<=
                INDEPENDENT_PREPARED_TRANSITION_REDUCTION_M):
            prepared_reduction=INDEPENDENT_PREPARED_TRANSITION_REDUCTION_M
        try:
            plan=maneuver(pair,pose,kwargs['actual_curvature'],
                self._dynamic_speed(),lead['track'],self.body,
                minimum_handoff_tail_m=
                    self._rollout_distance(self._dynamic_speed())+3.,
                initial_speed_kmh=kwargs['speed_kmh'],
                entry_speed_kmh=self._entry_speed(),
                approach_m=owner_approach,geometry_only=False,
                maximum_prepared_approach_m=PHASE_F_PREPARED_APPROACH_M,
                transition_reduction_m=(
                    INDEPENDENT_PREPARED_TRANSITION_REDUCTION_M
                    if getattr(self,'mixed_traffic_normal_enabled',False)
                    else prepared_reduction),
                owner_current_pose_rebuild=True)
        except ValueError as error:
            self.dynamic_debug['proposal_rejected']=str(error)
            self.dynamic_debug['owner_regeneration_context']=getattr(
                error,'context',{})
            return None
        ids=[first for first,_ in pair.ids]
        crossed=[end for end in pair.section_ends[:-1]
            if plan['entry_end_s']<end<plan['return_end_s']]
        paired=getattr(pair,'native_paired_handoff_evidence',None)
        allowed=(isinstance(paired,dict) and
            paired.get('basis')==
                'EXACT_RECIPROCAL_ORDINARY_PAIRED_SUCCESSOR_PREFIX' and
            len(crossed)==1 and math.isclose(crossed[0],
                paired.get('first_section_end_s',math.nan),
                rel_tol=0.,abs_tol=1e-7))
        if crossed and not allowed:
            self.dynamic_debug['proposal_rejected']=\
                'D_INTERMEDIATE_MISSION_NODE'
            return None
        selected=LatticeCandidate(pair.side,plan['points'],
            plan['entry_end_s'],plan['return_start_s'],
            plan['return_end_s'],plan['transition_m'],0.,{},
            entry_path=plan['entry'],return_path=plan['back'],
            kinematic_points=plan['points'],complete_return=True)
        dynamic=dict(plan,lead_id=lead['track']['id'],
            tracker_session=value['tracker_session_id'],original_ids=ids,
            command_ready_owner_path=command_ready_compaction)
        self.dynamic_debug['owner_regenerated_geometry']=dict(
            approach_m=plan['approach_m'],
            prepared_horizon_m=PHASE_F_PREPARED_APPROACH_M,
            measured_source_travel_reserve_m=measured*.6,
            entry_source_travel_reserve_m=entry*.6,
            acceleration_distance_m=acceleration_distance,
            prevalidation_travel_reserve_m=(entry*
                PHASE_F_COMMAND_PREVALIDATION_RESERVE_S
                if not command_ready_compaction and
                acceleration_distance>0. else 0.),
            terminal_reserve_m=2.5,
            active_source_reserve_s=active_source_reserve,
            command_source_retry_reserve_s=(
                PHASE_F_COMMAND_SOURCE_RETRY_RESERVE_S
                if command_ready_compaction else 0.),
            command_ready_compaction=command_ready_compaction,
            prepared_source_ns=proposal.get('prepared_source_ns'),
            current_source_ns=value.get('source_stamp_ns'),
            worker_path_grants_no_permission=True,
            all_owner_safety_proofs_pending=True)
        return dynamic,selected
    def _schedule_phase_f_owner_plan(self,proposal,pose,lead,value,kwargs):
        """Warm one non-executable current-pose path on the maneuver worker."""
        executor=getattr(self,'_geometry_executor',None)
        if executor is None:return None
        pair=proposal.get('pair')
        context=(proposal.get('generation'),proposal.get('prepared_source_ns'),
            value.get('tracker_session_id'),lead['track'].get('id'),
            tuple(getattr(pair,'ids',())),
            proposal.get('command_ready_compaction') is True)
        future=getattr(self,'_owner_regeneration_future',None)
        if (future is not None and
                getattr(self,'_owner_regeneration_context',None)!=context):
            future.cancel();future=None
            self._owner_regeneration_future=None
            self._owner_regeneration_context=None
        if future is None:
            future=executor.submit(regenerate_phase_f_current,pair,
                proposal.get('prepared_source_ns'),pose,lead['track'],
                value.get('tracker_session_id'),value.get('source_stamp_ns'),
                kwargs['actual_curvature'],kwargs['speed_kmh'],
                proposal.get('command_ready_compaction') is True)
            self._owner_regeneration_future=future
            self._owner_regeneration_context=context
        return future
    def _phase_f_owner_plan(self,proposal,pose,lead,value,kwargs):
        """Collect or schedule one current-pose path without blocking ROS."""
        executor=getattr(self,'_geometry_executor',None)
        if executor is None:
            return self._regenerate_phase_f_owner_plan(
                proposal,pose,lead,value,kwargs)
        future=self._schedule_phase_f_owner_plan(
            proposal,pose,lead,value,kwargs)
        if not future.done():
            self.dynamic_debug['owner_regeneration_pending']=dict(
                worker_queue='MANEUVER_ISOLATED_PROCESS',
                current_source_ns=value.get('source_stamp_ns'),
                current_pose=tuple(float(v) for v in pose),
                normal_follow_remains_live=True,
                lateral_permission=False,entry_permission=False)
            self.dynamic_debug['proposal_rejected']=\
                'D_OWNER_REGENERATION_PENDING'
            return None
        self._owner_regeneration_future=None
        self._owner_regeneration_context=None
        try:current,worker_debug=future.result()
        except Exception as error:
            self.dynamic_debug['owner_regeneration_error']=repr(error)
            self.dynamic_debug['proposal_rejected']=\
                'D_OWNER_REGENERATION_FAILED'
            return None
        if isinstance(worker_debug,dict):
            self.dynamic_debug.update(worker_debug)
        if current is None:
            self.dynamic_debug.setdefault('proposal_rejected',
                'D_OWNER_REGENERATION_UNAVAILABLE')
            return None
        self.dynamic_debug['owner_regeneration_collected']=dict(
            source_independent_geometry=True,
            every_live_owner_gate_pending=True,
            source_clocks_renewed=False,motion_permission=False)
        return current
    def _schedule_phase_f_speed_recovery_validation(self,proposal,d,pair,
            pose,groups,value,kwargs,owner_regenerated):
        """Warm immutable path proofs while longitudinal recovery runs.

        This worker result never grants motion.  It only prepares the path
        corridor and conservative obstacle certificate which the later exact
        current-source admission revalidates.  Starting it before Ego reaches
        the entry command prevents serialized validation from consuming the
        short fixed approach after acceleration is complete.
        """
        executor=getattr(self,'_live_validation_executor',None)
        if executor is None or not owner_regenerated:return False
        path_key=tuple(tuple(float(item) for item in point)
            for point in d['points'])
        pending=proposal.get('_live_validation_pending')
        if isinstance(pending,dict):
            future=pending.get('future')
            if pending.get('path_key')==path_key and future is not None:
                self.dynamic_debug['speed_recovery_live_validation']=dict(
                    pending=not future.done(),completed=future.done(),
                    source_clocks_renewed=False,motion_permission=False,
                    current_source_revalidation_required=True)
                return True
            if future is not None:future.cancel()
            proposal.pop('_live_validation_pending',None)
        observed=obstacle_polygons(groups)
        raw=tuple(self._inflate(p,self.config.observation_padding_m)
            for p in future_fixed_pieces(observed,value,
                now_ns=time.time_ns()))
        static=tuple(tuple(part.exterior.coords)[:-1]
            for record in self.normal_guard.occupancy.static.tracks
            for part in collision_parts(record['shape'])
            if part.geom_type=='Polygon')
        owner_certificate_matches=(proposal.get('owner_live_path_key')==
            path_key)
        corridor=(proposal.get('owner_path_corridor_wkb')
            if owner_certificate_matches else None)
        certificate=(proposal.get('owner_path_obstacle_certificate_wkb')
            if owner_certificate_matches else None)
        handoff=None
        if hasattr(pair,'native_handoff_reference'):
            from edgenode_planning.lane_geometry import curvature_at
            point,tangent=sample(pair.original,d['return_end_s'])
            handoff_pose=(*point[:2],math.atan2(tangent[1],tangent[0]))
            handoff=(handoff_pose,
                curvature_at(pair.original,d['return_end_s']))
        speed=max(kwargs['speed_kmh'],self._dynamic_speed())
        future=executor.submit(validate_live_current,d['points'],
            {name:d[name] for name in ('approach','entry','back')},pose,
            raw+static,raw,speed,kwargs['actual_curvature'],
            control_horizon_m=self._control_horizon_m,
            owner_regenerated=True,handoff=handoff,
            path_corridor_wkb=corridor,
            path_obstacle_certificate_wkb=certificate)
        proposal['_live_validation_pending']=dict(
            future=future,path_key=path_key)
        self.dynamic_debug['speed_recovery_live_validation']=dict(
            pending=True,completed=False,source_clocks_renewed=False,
            motion_permission=False,current_source_revalidation_required=True)
        return True
    def _retain_command_ready_owner_continuation(self,proposal,d,
            remaining_approach_m,current_speed_kmh,command_speed_kmh):
        """Keep an already regenerated path when its live onset is usable.

        The original owner path was built with the full 0.6 s source-life
        reserve.  Once its physically remaining prefix also covers the
        unchanged active-cycle reserve plus any acceleration still required,
        replacing it with an almost identical compact path only invalidates
        the path-specific live certificate.  This marker grants no motion;
        all exact-current path, traffic, rear and source gates still follow.
        """
        acceleration=getattr(self,'speed_recovery_acceleration_mps2',0.)
        reserve=getattr(self,'active_source_reserve_s',.4)
        if (acceleration<=0. or reserve<=0. or
                not all(math.isfinite(float(value)) for value in (
                    remaining_approach_m,current_speed_kmh,
                    command_speed_kmh))):return False
        current=max(0.,float(current_speed_kmh)/3.6)
        command=max(0.,float(command_speed_kmh)/3.6)
        acceleration_distance=max(0.,
            (command*command-current*current)/(2.*acceleration))
        # Retaining an old path must cover the same complete first source
        # lifetime and one traffic-source retry as a compact latest-pose path.
        # The 0.4 s active reserve remains the final admission contract; this
        # larger value is only physical straight-prefix lifetime.
        source_lifetime=.6
        required=(acceleration_distance+current*(source_lifetime+
            PHASE_F_COMMAND_SOURCE_RETRY_RESERVE_S)+2.5)
        compact_required=(command*(source_lifetime+
            PHASE_F_COMMAND_SOURCE_RETRY_RESERVE_S)+2.5)
        compact_approach=max(4.,math.ceil(compact_required*2.)/2.)
        # Reuse only when the frozen onset is within one rear-proof grid step
        # of the latest-pose command-ready path. A longer prefix can add a new
        # 2 m row to the unchanged 60 km/h rear sweep (r229 added 70 -> 74 m)
        # while providing no safety benefit. Compaction remains non-executable
        # and repeats every current-source/live/rear gate before ENTRY.
        maximum_extra_prefix_m=2.
        slack=float(remaining_approach_m)-required
        if (slack<0. or float(remaining_approach_m)>=
                compact_approach+maximum_extra_prefix_m):
            return False
        proposal['command_ready_owner_path']=True
        d['command_ready_owner_path']=True
        self.dynamic_debug['command_ready_owner_continuation']=dict(
            remaining_approach_m=float(remaining_approach_m),
            required_approach_m=required,
            acceleration_distance_m=acceleration_distance,
            active_source_travel_reserve_m=current*reserve,
            active_source_reserve_s=reserve,terminal_reserve_m=2.5,
            command_source_lifetime_travel_reserve_m=current*source_lifetime,
            command_source_retry_travel_reserve_m=(current*
                PHASE_F_COMMAND_SOURCE_RETRY_RESERVE_S),
            command_source_retry_reserve_s=
                PHASE_F_COMMAND_SOURCE_RETRY_RESERVE_S,
            compact_command_ready_approach_m=compact_approach,
            maximum_extra_prefix_m=maximum_extra_prefix_m,
            rear_proof_grid_step_m=2.,motion_permission=False,
            entry_permission=False,current_source_revalidation_required=True)
        return True
    def _admit_proposal(self,proposal,reference,groups,pose,lead,value,kwargs):
        if proposal['generation']!=self._proposal_generation:
            self.dynamic_debug['proposal_rejected']='D_PREPARED_GENERATION_CHANGED';return False
        pair=proposal.get('pair');current_link=kwargs.get('current_link_id')
        if proposal['current_link']!=current_link:
            paired_continuation_enabled=getattr(
                self,'mixed_traffic_normal_enabled',False)
            continued=phase_f_prepared_link_continuation(pair,
                proposal['current_link'],current_link,
                paired_continuation_enabled)
            if not continued:
                self.dynamic_debug['proposal_rejected']=\
                    'D_PREPARED_CURRENT_LINK_CHANGED';return False
            self.dynamic_debug['prepared_link_forward_continuation']=dict(
                prepared_link=proposal['current_link'],
                current_link=current_link,
                paired_original_ids=[first for first,_ in pair.ids],
                current_pose_regeneration_required=True,
                worker_path_grants_no_permission=True)
            if proposal.get('owner_regenerated_path') is not True:
                proposal['regenerate_from_current_owner']=True
        if proposal['tracker_session']!=value['tracker_session_id']:
            self.dynamic_debug['proposal_rejected']='D_PREPARED_TRACKER_SESSION_CHANGED';return False
        if proposal['lead_id']!=lead['track']['id']:
            self.dynamic_debug['proposal_rejected']='D_PREPARED_LEAD_ID_CHANGED';return False
        d=proposal['dynamic']
        if not proposal['accepted_geometry'] or d is None:
            self.dynamic_debug['proposal_rejected']='D_PREPARED_GEOMETRY_UNAVAILABLE';return False
        selected=proposal.get('selected')
        # Parallel selection uses only the current track and immutable lane
        # pair.  Prove it before freezing a current-pose executable path;
        # rebuilding while this gate was still pending consumed the approach
        # and placed the 30 m preparation horizon through the lead vehicle.
        if proposal.get('parallel_clearance_deferred_to_owner',False):
            source_stamp=value.get('source_stamp_ns')
            measured_age=((time.time_ns()-source_stamp)/1e9
                if isinstance(source_stamp,int) and
                not isinstance(source_stamp,bool) else .6)
            if not -.05<=measured_age<=.6:
                self.dynamic_debug['proposal_rejected']=\
                    'D_TRAFFIC_SOURCE_STALE'
                return False
            parallel=parallel_clearance(pair,lead['track'],self.body,
                max(0.,measured_age),source_body_priors=
                    _parallel_source_body_priors(value,lead['track']),
                source_stamp_ns=source_stamp)
            self.dynamic_debug['current_parallel_reservation']=parallel
            if not parallel['proven']:
                self.dynamic_debug['proposal_rejected']=\
                    'D_CURRENT_PARALLEL_CLEARANCE_UNPROVEN'
                return False
            if not self._parallel_selection_ready(parallel):
                if proposal.get('regenerate_from_current_owner') is True:
                    future=self._schedule_phase_f_owner_plan(
                        proposal,pose,lead,value,kwargs)
                    if future is not None:
                        self.dynamic_debug[
                            'owner_regeneration_warmed_during_parallel_reserve']=dict(
                                pending=not future.done(),
                                motion_permission=False,
                                entry_permission=False,
                                current_parallel_proof_required_again=True)
                self.dynamic_debug['proposal_rejected']=\
                    'D_CURRENT_PARALLEL_SELECTION_RESERVE_UNPROVEN'
                return False
        # Once rebuilt from the serialized owner's current pose, freeze that
        # trajectory for source-only retries.  Rebuilding it on every rear
        # wakeup consumes the new epoch before the final proof and keeps
        # shifting the finite HOLD/RETURN window.  The marker still forces all
        # owner-only map/body/primitive/controller checks on every retry.
        owner_regenerated=proposal.get('owner_regenerated_path') is True
        if proposal.get('regenerate_from_current_owner') is True:
            current=self._phase_f_owner_plan(
                proposal,pose,lead,value,kwargs)
            if current is None:return False
            d,selected=current
            proposal['dynamic']=d;proposal['selected']=selected
            proposal['regenerate_from_current_owner']=False
            proposal['owner_regenerated_path']=True
            proposal['command_ready_owner_path']=bool(
                d.get('command_ready_owner_path'))
            owner_regenerated=True
        mixed_traffic_owner=getattr(
            self,'mixed_traffic_normal_enabled',False)
        command_speed=(self._proposal_entry_command_speed(proposal)
            if mixed_traffic_owner else None)
        command_ready_speed=(None if command_speed is None else max(
            0.,command_speed-PHASE_F_REAR_PROOF_SPEED_BAND_KMH))
        native_station=pair.original_index.project(pose[:2])
        remaining_approach=d['approach_end_s']-native_station
        if (owner_regenerated and mixed_traffic_owner and
                proposal.get('command_ready_owner_path') is not True):
            self._retain_command_ready_owner_continuation(
                proposal,d,remaining_approach,kwargs['speed_kmh'],
                command_speed)
        if (owner_regenerated and mixed_traffic_owner and
                proposal.get('command_ready_owner_path') is not True and
                command_ready_speed<=kwargs['speed_kmh']<=command_speed+3.):
            # Compact the already-safe native prefix once inside the same
            # measured command band used by the existing rear-proof gate.
            # The process result is non-executable and all
            # exact-current owner proofs still follow before ENTRY.
            proposal['command_ready_compaction']=True
            proposal['regenerate_from_current_owner']=True
            current=self._phase_f_owner_plan(
                proposal,pose,lead,value,kwargs)
            if current is None:return False
            d,selected=current
            proposal['dynamic']=d;proposal['selected']=selected
            proposal['regenerate_from_current_owner']=False
            proposal['owner_regenerated_path']=True
            proposal['command_ready_owner_path']=True
            owner_regenerated=True
        index=PolylineIndex(d['points']);station=index.project(pose[:2]);nearest=sample(d['points'],max(0.,min(index.lengths[-1],station)),index.lengths)
        native_station=pair.original_index.project(pose[:2])
        remaining_approach=d['approach_end_s']-native_station
        if remaining_approach<2.5:
            self.dynamic_debug['proposal_rejected']='D_PREPARED_APPROACH_CONSUMED';return False
        recovery_accel=getattr(self,'speed_recovery_acceleration_mps2',0.)
        command_speed=None;physical_recovery_ready=False
        recovery_context=(getattr(self,'independent_warmup_geometry',False)
            and getattr(self,'mixed_traffic_normal_enabled',False))
        if recovery_context:
            command_speed=self._entry_command_speed()
            physical_recovery_ready=kwargs['speed_kmh']>=command_speed
        if (recovery_context and recovery_accel>0. and
                kwargs['speed_kmh']<self._entry_speed()):
            current=max(0.,kwargs['speed_kmh']/3.6)
            recovery_speed=command_speed
            entry=recovery_speed/3.6
            acceleration_distance=max(0.,
                (entry*entry-current*current)/(2.*recovery_accel))
            # Admission can consume one complete unchanged 0.6 s source
            # lifetime before a newer owner result is usable. Reserve the
            # distance Ego travels during that existing safety window, so a
            # proposal is rebuilt before (not after) its fixed onset expires.
            command_ready_band=(
                proposal.get('command_ready_owner_path') is True and
                kwargs['speed_kmh']>=max(0.,command_speed-
                    PHASE_F_REAR_PROOF_SPEED_BAND_KMH))
            validation_window=(getattr(
                self,'active_source_reserve_s',.4)
                if command_ready_band else .6)
            validation_travel=current*validation_window
            required=acceleration_distance+validation_travel+2.5
            self.dynamic_debug['prepared_approach_recovery_distance']=dict(
                remaining_m=remaining_approach,required_m=required,
                acceleration_distance_m=acceleration_distance,
                validation_travel_reserve_m=validation_travel,
                validation_window_s=validation_window,
                command_ready_active_reserve=command_ready_band,
                terminal_reserve_m=2.5,current_speed_kmh=kwargs['speed_kmh'],
                entry_speed_kmh=self._entry_speed(),
                recovery_command_speed_kmh=recovery_speed,
                speed_recovery_acceleration_mps2=recovery_accel,
                lateral_permission=False,entry_permission=False)
            if remaining_approach<required:
                # Keep native-lane FOLLOW at its conservative preparation
                # speed while a new immutable proposal is built.  Reusing a
                # path which cannot reach its command speed before
                # the fixed onset caused the only viable F window to expire.
                # This grants no lateral permission and changes no rear/map/
                # collision/source threshold.
                retained=getattr(self,'_phase_f_longitudinal_recovery',None)
                same_native_recovery=(isinstance(retained,dict) and
                    retained.get('ready') is True and
                    retained.get('lead_id')==lead['track']['id'] and
                    retained.get('tracker_session')==value['tracker_session_id'] and
                    retained.get('lateral_permission') is False and
                    retained.get('entry_permission') is False)
                if not same_native_recovery:
                    self._phase_f_longitudinal_recovery=None
                else:
                    self.dynamic_debug[
                        'native_recovery_retained_while_geometry_refreshes']=True
                self.dynamic_debug['proposal_rejected']=\
                    'D_PREPARED_APPROACH_RECOVERY_DISTANCE_UNPROVEN'
                return False
            physical_recovery_ready=True
        if getattr(self,'independent_warmup_geometry',False):
            from .completion_space import current_completion_space
            if command_speed is None:
                command_speed=self._entry_command_speed()
            feasibility=current_completion_space(d,pair,pose,lead['track'],self.body,
                kwargs['speed_kmh'],self._dynamic_speed(),command_speed)
            self.dynamic_debug['current_completion_space']=feasibility
            if not feasibility['proven']:
                recovery=None
                if (getattr(self,'mixed_traffic_normal_enabled',False) and
                        feasibility.get('reason')==
                        'D_FRESH_PASSING_SPACE_UNPROVEN' and
                        kwargs['speed_kmh']<command_speed):
                    recovery=current_completion_space(d,pair,pose,
                        lead['track'],self.body,command_speed,
                        self._dynamic_speed(),command_speed)
                    self.dynamic_debug[
                        'command_speed_completion_space']=recovery
                    staging=(self._phase_f_staging_proof(lead,value,
                        kwargs['speed_kmh'],command_speed,
                        remaining_approach) if recovery['proven'] and
                        physical_recovery_ready else None)
                    rear_window=(self._phase_f_recovery_rear_window(
                        pair,pose,value,command_speed,
                        d['entry_end_s']-native_station,staging) if
                        staging is not None and staging['proven'] else None)
                    if (recovery['proven'] and physical_recovery_ready and
                            staging['proven'] and rear_window['proven']):
                        # This is native-lane longitudinal preparation only.
                        # The unchanged NORMAL raw collision/visibility guard
                        # still owns its speed.  The early rear view only
                        # decides whether consuming the reserved lead gap is
                        # useful; ENTRY repeats the fresh physical proof and
                        # remains the sole lateral-permission boundary.
                        self._set_phase_f_longitudinal_recovery(
                            lead,value,command_speed,
                            'PHYSICAL_APPROACH_PLUS_COMMAND_COMPLETION_NATIVE_ONLY',
                            measured_speed_completion_proven=False,
                            command_speed_completion_proven=True,
                            physical_acceleration_distance_proven=True,
                            rear_permission_deferred_to_entry=True)
                    elif (recovery is not None and recovery['proven'] and
                            physical_recovery_ready and staging is not None and
                            not staging['proven']):
                        self.dynamic_debug['proposal_rejected']=\
                            'D_LONGITUDINAL_STAGING_GAP_UNPROVEN'
                        return False
                    elif (recovery is not None and recovery['proven'] and
                            physical_recovery_ready and rear_window is not None
                            and not rear_window['proven']):
                        self.dynamic_debug['proposal_rejected']=\
                            'D_RECOVERY_REAR_WINDOW_UNPROVEN'
                        return False
                    elif recovery is not None and recovery['proven']:
                        self.dynamic_debug[
                            'command_speed_completion_grants_no_recovery']=True
                if 'proposal_kinematic_recovery' not in self.dynamic_debug:
                    self._phase_f_longitudinal_recovery=None
                self.dynamic_debug['proposal_rejected']=feasibility['reason'];return False
            if recovery_context and physical_recovery_ready:
                staging=self._phase_f_staging_proof(lead,value,
                    kwargs['speed_kmh'],command_speed,remaining_approach)
                if not staging['proven']:
                    self.dynamic_debug['proposal_rejected']=\
                        'D_LONGITUDINAL_STAGING_GAP_UNPROVEN'
                    return False
                rear_window=self._phase_f_recovery_rear_window(
                    pair,pose,value,command_speed,
                    d['entry_end_s']-native_station,staging)
                if not rear_window['proven']:
                    self.dynamic_debug['proposal_rejected']=\
                        'D_RECOVERY_REAR_WINDOW_UNPROVEN'
                    return False
                self._set_phase_f_longitudinal_recovery(
                    lead,value,command_speed,
                    'CURRENT_COMPLETION_NATIVE_ONLY',
                    measured_speed_completion_proven=True,
                    command_speed_completion_proven=True,
                    physical_acceleration_distance_proven=True,
                    rear_permission_deferred_to_entry=True)
        if math.dist(pose[:2],nearest[0][:2])>self.config.tracking_limit_m:
            self.dynamic_debug['proposal_rejected']='D_PREPARED_GEOMETRY_TRACKING_UNPROVEN';return False
        mixed_traffic=getattr(self,'mixed_traffic_normal_enabled',False)
        if mixed_traffic and command_speed is None:
            command_speed=self._entry_command_speed()
        nominal_command=bool(mixed_traffic and
            command_speed>=self._entry_speed()-1e-6)
        useful_rear_proof_speed=(None if not mixed_traffic else
            command_speed if not nominal_command else
            max(0.,command_speed-PHASE_F_REAR_PROOF_SPEED_BAND_KMH))
        if (mixed_traffic and kwargs['speed_kmh']<useful_rear_proof_speed):
            # A final rear sweep at crawl speed can require hundreds of metres
            # solely because the certified lane-change exposure becomes very
            # long.  Repeating it while a staging reservation holds that crawl
            # creates a stop/go deadlock.  Before releasing the reservation,
            # prove both the nominal-speed completion space and the complete
            # native-lane acceleration gap.  This token grants longitudinal
            # recovery only; NORMAL raw collision/visibility/lead caps remain
            # authoritative and every lateral/rear/source gate is repeated at
            # the measured recovered speed.
            if nominal_command and recovery_context:
                command_completion=current_completion_space(
                    d,pair,pose,lead['track'],self.body,command_speed,
                    self._dynamic_speed(),command_speed)
                self.dynamic_debug[
                    'nominal_command_completion_space']=command_completion
                if not command_completion['proven']:
                    self._phase_f_longitudinal_recovery=None
                    self.dynamic_debug['proposal_rejected']=\
                        command_completion['reason']
                    return False
                staging=self._phase_f_staging_proof(
                    lead,value,kwargs['speed_kmh'],command_speed,
                    remaining_approach)
                if not staging['proven']:
                    self.dynamic_debug['proposal_rejected']=\
                        'D_LONGITUDINAL_STAGING_GAP_UNPROVEN'
                    return False
                self._set_phase_f_longitudinal_recovery(
                    lead,value,command_speed,
                    'NOMINAL_COMMAND_COMPLETION_NATIVE_ONLY',
                    measured_speed_completion_proven=True,
                    command_speed_completion_proven=True,
                    physical_acceleration_distance_proven=
                        physical_recovery_ready,
                    rear_permission_deferred_to_entry=True)
            self.dynamic_debug['entry_command_speed_pending']=dict(
                current_speed_kmh=kwargs['speed_kmh'],
                required_speed_kmh=useful_rear_proof_speed,
                nominal_command_speed_kmh=command_speed,
                lateral_permission=False,entry_permission=False,
                rear_permission_deferred_to_entry=True,
                normal_guard_unchanged=True)
            self._schedule_phase_f_speed_recovery_validation(
                proposal,d,pair,pose,groups,value,kwargs,
                owner_regenerated)
            self.dynamic_debug['proposal_rejected']=\
                'D_ENTRY_COMMAND_SPEED_PENDING'
            return False
        started=time.perf_counter();timing={}
        entry_end=d.get('entry_end_s')
        # F has an explicit fresh-evidence transaction immediately before
        # ENTRY.  Running the same physical rear sweep here on the older
        # owner snapshot both duplicates the expensive work and can reject a
        # usable freshly decoded rear epoch before the final refresher gets a
        # chance to adopt it.  Mixed-traffic therefore performs exactly one
        # permission-bearing sweep: after every forward/map/body gate and the
        # bounded final refresh below.  No lateral motion is granted before
        # that sweep and the unchanged exact-source commit check.
        final_only_rear=getattr(self,'mixed_traffic_normal_enabled',False)
        rear_started=time.perf_counter()
        if final_only_rear:
            self.dynamic_debug['initial_rear_proof_deferred_to_commit']=dict(
                measured_speed_kmh=kwargs['speed_kmh'],
                entry_speed_kmh=self._entry_speed(),
                lateral_permission=False,entry_permission=False,
                source_freshness_unchanged=True)
            rear=None
        elif (isinstance(entry_end,(int,float,np.integer,np.floating)) and
                not isinstance(entry_end,bool) and math.isfinite(float(entry_end))):
            rear=self._observed_rear_proof(pair,pose,value,kwargs['speed_kmh'],
                float(entry_end)-native_station)
        else:
            rear=self._observed_rear_proof(
                pair,pose,value,kwargs['speed_kmh'])
        if rear is not None:
            self.dynamic_debug['latest_rear']=rear
            timing['rear_ms']=(time.perf_counter()-rear_started)*1000
            self.dynamic_debug['admission_timing_ms']=timing
        if rear is not None and not rear['proven']:
            if 'proposal_kinematic_recovery' not in self.dynamic_debug:
                self._phase_f_longitudinal_recovery=None
            else:
                self.dynamic_debug[
                    'native_recovery_grants_no_rear_or_lateral_permission']=True
            self.dynamic_debug['proposal_rejected']=\
                'D_CURRENT_REAR_COVERAGE_UNPROVEN'
            return False
        if command_speed is None:
            command_speed=self._entry_command_speed()
        if command_speed<self._entry_speed():
            # The fixed geometry and timed traffic remain certified at the
            # nominal entry speed.  A lower command can only be issued after
            # the same fresh raw/map rear proof covers its longer exposure.
            if (isinstance(entry_end,(int,float,np.integer,np.floating)) and
                    not isinstance(entry_end,bool) and
                    math.isfinite(float(entry_end))):
                command_rear=self._observed_rear_proof(
                    pair,pose,value,command_speed,
                    float(entry_end)-native_station)
            else:
                command_rear=self._observed_rear_proof(
                    pair,pose,value,command_speed)
            self.dynamic_debug['entry_command_rear_coverage']=command_rear
            if not command_rear['proven']:
                self.dynamic_debug['proposal_rejected']=\
                    'D_ENTRY_COMMAND_REAR_COVERAGE_UNPROVEN'
                return False
        self._optional_source_budget(value,.16)
        self.selected=selected;self.pair=pair;self._road_area=getattr(self.network,'road_corridor',None);self._boundary_check_mode='avoidance';self._observation_curvature_limit=None;self._min_clearance=math.inf
        if proposal['owner_map_context']!=self._map_identity() or proposal['config']!=self.config or proposal['body']!=self.body:
            self.dynamic_debug['proposal_rejected']=\
                'D_PREPARED_OWNER_MAP_CONTEXT_CHANGED'
            self._clear_proposed_selection();return False
        mark=time.perf_counter()
        context=self._geometry_context()
        if not owner_regenerated:
            self._map_sweep_cache.update(((context,first,second),result) for first,second,result in proposal['map_proofs'])
            self._fixed_sweep_cache.update(proposal['fixed_sweeps'])
        timing['map_proof_adoption_ms']=(time.perf_counter()-mark)*1000
        observed=obstacle_polygons(groups)
        all_raw=tuple(self._inflate(p,self.config.observation_padding_m)
            for p in observed)
        measured_reason=self._body_safety(pose,pose,all_raw)
        if measured_reason:
            self.dynamic_debug['proposal_rejected']='D_MEASURED_'+measured_reason;self._clear_proposed_selection();return False
        raw=tuple(self._inflate(p,self.config.observation_padding_m)
            for p in future_fixed_pieces(observed,value,
                now_ns=time.time_ns()))
        # Snapshot retained static solids before NORMAL updates SceneMemory.
        # Current raw geometry is included independently above, so this is a
        # conservative superset if NORMAL retires history and cannot omit a
        # newly observed body from the current transaction.
        static=tuple(tuple(part.exterior.coords)[:-1] for record in self.normal_guard.occupancy.static.tracks for part in collision_parts(record['shape']) if part.geom_type=='Polygon')
        speed=max(kwargs['speed_kmh'],self._dynamic_speed())
        path_key=tuple(tuple(float(value) for value in point)
            for point in d['points'])
        pending_live=proposal.get('_live_validation_pending')
        if isinstance(pending_live,dict):
            pending_future=pending_live.get('future')
            if (pending_live.get('path_key')!=path_key or
                    pending_future is None):
                if pending_future is not None:pending_future.cancel()
                proposal.pop('_live_validation_pending',None)
            elif not pending_future.done():
                self.dynamic_debug['live_validation_pending']=dict(
                    worker_queue='MANEUVER_ISOLATED_PROCESS',
                    owner_wait_blocked=False,
                    stale_result_grants_no_permission=True)
                self.dynamic_debug['proposal_rejected']=\
                    'D_LIVE_VALIDATION_PENDING'
                self._clear_proposed_selection();return False
            else:
                proposal.pop('_live_validation_pending',None)
                try:warm=pending_future.result()
                except Exception as error:
                    self.dynamic_debug['live_validation_worker_error']=\
                        repr(error)
                    warm=None
                # This completed result belongs to an older raw source and
                # grants no permission.  Only its immutable path corridor and
                # conservative obstacle certificate may accelerate the new
                # source's complete validation below.
                corridor=(warm.get('path_corridor_wkb')
                    if isinstance(warm,dict) and
                    warm.get('path_proven') is True else None)
                certificate=(warm.get('path_obstacle_certificate_wkb')
                    if isinstance(warm,dict) else None)
                if (type(corridor)is bytes and
                        isinstance(certificate,(tuple,list)) and
                        len(certificate)==2 and
                        all(type(item)is bytes for item in certificate)):
                    proposal['owner_path_corridor_wkb']=corridor
                    proposal['owner_path_obstacle_certificate_wkb']=tuple(
                        certificate)
                    proposal['owner_live_path_key']=path_key
                    self.dynamic_debug['live_validation_warm_certificate']=\
                        dict(source_clocks_renewed=False,
                            motion_permission=False,
                            current_source_revalidation_required=True)
        owner_certificate_matches=(proposal.get('owner_live_path_key')==
            path_key)
        prepared_corridor=(
            proposal.get('owner_path_corridor_wkb')
            if owner_regenerated and owner_certificate_matches else
            (proposal.get('path_corridor_wkb')
             if not owner_regenerated else None))
        path_obstacle_certificate=(proposal.get(
            'owner_path_obstacle_certificate_wkb')
            if owner_regenerated and owner_certificate_matches else None)
        handoff=None
        if (owner_regenerated and
                hasattr(pair,'native_handoff_reference')):
            from edgenode_planning.lane_geometry import curvature_at
            point,tangent=sample(pair.original,d['return_end_s'])
            handoff_pose=(*point[:2],math.atan2(tangent[1],tangent[0]))
            handoff=(handoff_pose,
                curvature_at(pair.original,d['return_end_s']))
        live_executor=getattr(self,'_live_validation_executor',None)
        live_future=None
        if live_executor is not None:
            # Path/body/primitive/PP checks use the exact current source and
            # immutable map copy in the proposal process while the owner runs
            # the stateful NORMAL guard.  Neither branch can publish motion;
            # the owner joins both before timed traffic and rear commit.
            live_future=live_executor.submit(validate_live_current,
                d['points'],{name:d[name] for name in
                    ('approach','entry','back')},pose,raw+static,raw,speed,
                kwargs['actual_curvature'],
                control_horizon_m=self._control_horizon_m,
                owner_regenerated=owner_regenerated,handoff=handoff,
                path_corridor_wkb=prepared_corridor,
                path_obstacle_certificate_wkb=
                    path_obstacle_certificate)
        mark=time.perf_counter()
        window=control_local_path(d['points'],pose,
            max(20.,kwargs['speed_kmh']/3.6*3.))
        normal=self.normal_guard.plan(window,
            prepared_obstacle_groups(observed),pose,**kwargs)
        timing['normal_ms']=(time.perf_counter()-mark)*1000
        if normal['blocked']:
            if live_future is not None:live_future.cancel()
            self._clear_proposed_selection();self.stop(
                'D_ADMISSION_'+normal['reason']);return False
        self._optional_source_budget(value,.12)
        if live_future is not None:
            wait_started=time.perf_counter()
            source_age=max(0.,(time.time_ns()-value['source_stamp_ns'])/1e9)
            wait_budget=max(0.,min(.05,.5-source_age-.10))
            timing['live_validation_wait_budget_ms']=wait_budget*1000.
            try:live=live_future.result(timeout=wait_budget)
            except FutureTimeoutError:
                proposal['_live_validation_pending']=dict(
                    future=live_future,path_key=path_key)
                timing['live_validation_wait_ms']=(
                    time.perf_counter()-wait_started)*1000
                self.dynamic_debug['admission_timing_ms']=timing
                self.dynamic_debug['live_validation_pending']=dict(
                    worker_queue='MANEUVER_ISOLATED_PROCESS',
                    owner_wait_budget_ms=wait_budget*1000.,
                    owner_wait_blocked=False,
                    stale_result_grants_no_permission=True)
                self.dynamic_debug['proposal_rejected']=\
                    'D_LIVE_VALIDATION_PENDING'
                self._clear_proposed_selection();return False
            except Exception as error:
                self.dynamic_debug['live_validation_worker_error']=repr(error)
                self.dynamic_debug['proposal_rejected']=\
                    'D_LIVE_VALIDATION_WORKER_FAILED'
                self._clear_proposed_selection();return False
            timing['live_validation_wait_ms']=(
                time.perf_counter()-wait_started)*1000
            live_timing=live.get('timing',{}) if isinstance(live,dict) else {}
            if (not isinstance(live,dict) or
                    live.get('source_clocks_renewed') is not False or
                    live.get('motion_permission') is not False or
                    not isinstance(live_timing,dict)):
                self.dynamic_debug['proposal_rejected']=\
                    'D_LIVE_VALIDATION_WORKER_INVALID'
                self._clear_proposed_selection();return False
            timing['path_ms']=live_timing.get('path_ms')
            timing['rollout_ms']=live_timing.get('rollout_ms')
            timing['live_validation_total_ms']=live_timing.get('total_ms')
            minimum=live.get('minimum_clearance_m')
            if (isinstance(minimum,(int,float)) and
                    not isinstance(minimum,bool) and math.isfinite(minimum)):
                self._min_clearance=min(self._min_clearance,minimum)
            self._boundary_check_mode=live.get(
                'boundary_check_mode',self._boundary_check_mode)
            self._boundary_contact_reason=live.get(
                'boundary_contact_reason',
                getattr(self,'_boundary_contact_reason',''))
            if isinstance(live.get('collision_context'),dict):
                self._collision_context=live['collision_context']
            if isinstance(live.get('dynamic_debug'),dict):
                self.dynamic_debug.update(live['dynamic_debug'])
            reason=live.get('reason')
            corridor_wkb=live.get('path_corridor_wkb')
            obstacle_certificate=live.get(
                'path_obstacle_certificate_wkb')
            if (live.get('path_proven') is True and
                    type(corridor_wkb)is bytes and
                    isinstance(obstacle_certificate,(tuple,list)) and
                    len(obstacle_certificate)==2 and
                    all(type(value)is bytes for value in
                        obstacle_certificate)):
                self._install_path_corridor(d['points'],corridor_wkb)
                if owner_regenerated:
                    proposal['owner_path_corridor_wkb']=corridor_wkb
                    proposal['owner_path_obstacle_certificate_wkb']=tuple(
                        obstacle_certificate)
                    proposal['owner_live_path_key']=path_key
        else:
            # Standalone/test planners retain the original serialized path.
            if prepared_corridor is not None:
                self._install_path_corridor(d['points'],prepared_corridor)
            else:self._d_path_corridor=None
            mark=time.perf_counter()
            reason=self._path_safety(
                d['points'],raw+static,speed,native_reference=True)
            if not reason and owner_regenerated:
                for section in ('approach','entry','back'):
                    reason=self._path_safety(
                        d[section],(),speed,geometry_check=False)
                    if reason:
                        self.dynamic_debug[
                            'owner_regenerated_rejected_primitive']=section
                        break
            timing['path_ms']=(time.perf_counter()-mark)*1000
        self._optional_source_budget(value,.085)
        if live_future is None and not reason:
            # Legacy/test proposals without a worker certificate retain the
            # original owner construction after complete live path safety.
            if self._d_path_corridor is None:
                self._install_path_corridor(d['points'])
            if (owner_regenerated and
                    proposal.get('owner_path_corridor_wkb') is None and
                    self._d_path_corridor is not None and
                    getattr(self._d_path_corridor,'points',None) is d['points']):
                # The immediately preceding exact sweep proved only immutable
                # map/boundary coverage. Preserve that tube for a newer-source
                # retry of this frozen path. CertifiedPathCorridor still falls
                # back per segment if context or coverage differs; current raw
                # obstacles and every controller/source gate run again below.
                proposal['owner_path_corridor_wkb']=bytes(
                    self._d_path_corridor.geometry.wkb)
            mark=time.perf_counter()
            reason=self._dynamic_rollout(d['points'],pose,speed,
                kwargs['actual_curvature'],raw)
            if not reason and handoff is not None:
                reason=self._dynamic_rollout(
                    d['points'],handoff[0],speed,handoff[1],raw)
                self.dynamic_debug[
                    'owner_regenerated_handoff_rollout']=dict(
                        ready=not reason,reason=reason)
            timing['rollout_ms']=(time.perf_counter()-mark)*1000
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
        mark=time.perf_counter()
        prediction_speed=max(kwargs['speed_kmh'],command_speed)
        prediction_options=dict(now_ns=time.time_ns(),source_ns=value['source_stamp_ns'],minimum_speed_kmh=min(kwargs['speed_kmh'],command_speed),horizon_s=2.3,margin_m=self.config.obstacle_margin_m+self.config.tracking_limit_m,maximum_stale_track_speed_kmh=(self.maximum_rear_traffic_speed_kmh if getattr(self,'mixed_traffic_normal_enabled',False) else None),protected_track_ids=(d['lead_id'],))
        risk=assess(d['points'],pose,prediction_speed,
            prediction_tracks,self.body,**prediction_options)
        self.dynamic_debug['latest_admission_prediction']=risk
        timing['timed_ms']=(time.perf_counter()-mark)*1000;timing['total_ms']=(time.perf_counter()-started)*1000
        observer=getattr(self,'admission_prediction_observer',None)
        if observer is not None:observer(d['points'],pose,prediction_speed,prediction_tracks,self.body,prediction_options,risk)
        adaptive_command=(self._phase_f_adaptive_entry_command(
            proposal,d,pose,prediction_tracks,prediction_options,risk,
            command_speed,lead,value) if not risk['ready'] else None)
        if adaptive_command is not None:
            self.dynamic_debug['proposal_rejected']=\
                'D_ADAPTIVE_ENTRY_SPEED_PENDING'
            self._clear_proposed_selection();return False
        if reason or not risk['ready'] or (time.time_ns()-value['source_stamp_ns'])/1e9>.5:
            self.dynamic_debug['proposal_rejected']=reason or (risk['reason'] if not risk['ready'] else 'D_ADMISSION_SOURCE_AGE_MARGIN')
            self._clear_proposed_selection();return False
        commit_admitter=getattr(self,'rear_commit_admitter',None)
        # Reacquire live rear coverage at the commit boundary. The first rear
        # proof precedes normal/path/rollout/timed checks and may expire while
        # they run. The exact-source transaction certificate avoids rebuilding
        # identical targets, but a changed epoch recomputes the complete proof.
        # No preliminary lifetime check can authorize motion; the single exact
        # commit check below still requires the unchanged 0.4 s reserve after
        # this physical proof has completed.
        refresher=getattr(self,'rear_evidence_refresher',None)
        if refresher is not None:
            refresh_started=time.perf_counter()
            refresh=refresher()
            timing['final_rear_refresh_ms']=(
                time.perf_counter()-refresh_started)*1000
            self.dynamic_debug['final_rear_refresh']=refresh
            if (isinstance(refresh,dict) and
                    refresh.get('ready_for_physical_proof') is False):
                self.dynamic_debug['admission_timing_ms']=timing
                # Keep only the source-lifetime scalars in the bounded armed
                # diagnostic.  The full refresh object can be replaced by a
                # following safe-FOLLOW cycle before the observer samples it.
                self.dynamic_debug[
                    'final_rear_available_source_reserve_s']=refresh.get(
                        'available_source_reserve_s')
                self.dynamic_debug[
                    'final_rear_required_source_reserve_s']=refresh.get(
                        'required_source_reserve_s')
                self.dynamic_debug[
                    'final_rear_measured_proof_budget_s']=refresh.get(
                        'measured_proof_budget_s')
                self.dynamic_debug['proposal_rejected']=\
                    'D_FINAL_REAR_REFRESH_BUDGET_UNPROVEN'
                self._clear_proposed_selection();return False
        final_rear_started=time.perf_counter()
        if (isinstance(entry_end,(int,float,np.integer,np.floating)) and
                not isinstance(entry_end,bool) and math.isfinite(float(entry_end))):
            final_rear=self._observed_rear_proof(
                pair,pose,value,kwargs['speed_kmh'],
                float(entry_end)-native_station)
        else:
            final_rear=self._observed_rear_proof(
                pair,pose,value,kwargs['speed_kmh'])
        final_rear_elapsed=time.perf_counter()-final_rear_started
        timing['final_rear_ms']=final_rear_elapsed*1000
        self.dynamic_debug['admission_timing_ms']=timing
        self.dynamic_debug['final_rear']=final_rear
        if not final_rear['proven']:
            self.dynamic_debug['proposal_rejected']=\
                'D_FINAL_REAR_COVERAGE_UNPROVEN'
            self._clear_proposed_selection();return False
        if commit_admitter is not None:
            # The ray sweep above can consume most of the 0.6 s epoch. Bind a
            # second commit check to the exact evidence it just proved; a
            # newly decoded epoch must be proved on the next owner cycle and
            # an old epoch must retain the active-cycle reserve.
            self._rear_commit_proof=final_rear
            try:commit_ready=commit_admitter()
            finally:self._rear_commit_proof=None
            if not commit_ready:
                self.dynamic_debug['proposal_rejected']=\
                    'D_FINAL_REAR_SOURCE_BUDGET_UNPROVEN'
                self._clear_proposed_selection();return False
        # A rear-source retry may have warmed a non-executable latest-pose
        # replacement while this current owner path remained eligible for the
        # fast path. ENTRY makes that backup irrelevant; discard it without
        # ever adopting its path or permission.
        owner_backup=getattr(self,'_owner_regeneration_future',None)
        if owner_backup is not None:owner_backup.cancel()
        self._owner_regeneration_future=None
        self._owner_regeneration_context=None
        proposal.pop('_rear_retry_owner_rebuild_warmed',None)
        self._phase_f_longitudinal_recovery=None
        self._phase_f_staging_gap=None
        self.dynamic=d;self.state='AVOID_ENTRY';self.reason='';self.entry_commits+=1;self.dynamic_pose=pose;self._last_pose=pose
        self._original=self.pair.original;setattr(self,self.pair.side+'_lane',self.pair.adjacent)
        self.dynamic_debug.update(decision='ENTRY',geometry_prepared_off_callback=True,latest_observations_revalidated=True,plan={k:v for k,v in d.items() if k not in ('points','approach','entry','hold','back')},nominal_completion_is_not_live_permission=True)
        return True
    def _map_identity(self):
        return (self.network,getattr(self.network,'boundaries',None),getattr(self.network,'road_corridor',None),self.config,self.body)
    def _retain_phase_f_pair_for_owner_rebuild(self,proposal,debug_key,
            preserve_warmed_owner=False):
        if not getattr(self,'mixed_traffic_normal_enabled',False):
            return False
        # The map-proved lane pair remains valid in D/F when only its
        # pose-relative executable prefix is consumed.  Keep no old motion
        # permission: the serialized owner must rebuild from the next current
        # pose and repeat every live/raw/rear/map/controller gate before
        # ENTRY.  This is limited to the independent geometry path; legacy
        # synchronous D behavior remains unchanged.
        proposal['regenerate_from_current_owner']=True
        proposal['owner_regenerated_path']=False
        proposal['command_ready_owner_path']=False
        proposal['command_ready_compaction']=False
        live=proposal.pop('_live_validation_pending',None)
        live_future=(live.get('future')
            if isinstance(live,dict) else None)
        if live_future is not None:live_future.cancel()
        for key in ('owner_live_path_key','owner_path_corridor_wkb',
                'owner_path_obstacle_certificate_wkb'):
            proposal.pop(key,None)
        owner=getattr(self,'_owner_regeneration_future',None)
        if not preserve_warmed_owner:
            if owner is not None:owner.cancel()
            self._owner_regeneration_future=None
            self._owner_regeneration_context=None
        elif owner is not None:
            self.dynamic_debug[
                'rear_retry_warmed_owner_rebuild_preserved']=True
        self.dynamic_debug[debug_key]=True
        return True
    def _warm_phase_f_rear_retry_owner_rebuild(self,proposal,pose,lead,
            value,kwargs,debug_key):
        """Prepare no permission while the next rear epoch is in flight."""
        if (not getattr(self,'mixed_traffic_normal_enabled',False) or
                proposal.get('owner_regenerated_path') is not True):
            return False
        future=self._schedule_phase_f_owner_plan(
            proposal,pose,lead,value,kwargs)
        if future is None:return False
        proposal['_rear_retry_owner_rebuild_warmed']=True
        self.dynamic_debug[debug_key]=dict(
            pending=not future.done(),motion_permission=False,
            entry_permission=False,current_pose_at_submission=tuple(
                float(item) for item in pose),
            every_live_rear_source_gate_required_again=True)
        return True
    def _try_entry(self,reference,groups,pose,lead,value,kwargs):
        self._promote_refreshed_proposal()
        if getattr(self,'preparation_only',False):
            # Execute only immutable proposal preparation.  A worker result
            # which becomes ready inside this transaction is deliberately not
            # admitted; the next owner cycle must reacquire all live evidence.
            self._refresh_normal_bank(kwargs)
            if getattr(self,'refresh_prepared_geometry_during_follow',False):
                self._prepare_during_warmup(
                    reference,groups,pose,lead,value,kwargs)
            else:
                self._prepare_proposal_if_idle(
                    reference,groups,pose,lead,value,kwargs)
            self.dynamic_debug['preparation_only']=True
            self.dynamic_debug['preparation_grants_no_lateral_permission']=True
            return False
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
            if self.dynamic_debug.get('proposal_rejected')==\
                    'D_OWNER_REGENERATION_PENDING':
                # The independent maneuver process owns only non-executable
                # geometry. Keep publishing a newly validated NORMAL follow
                # while the same proposal awaits collection.
                self._proposal_future=pending
                self.dynamic_debug[
                    'prepared_geometry_retained_for_owner_regeneration']=True
                return False
            if self.dynamic_debug.get('proposal_rejected')==\
                    'D_LIVE_VALIDATION_PENDING':
                # The worker carries no motion permission. Keep native-lane
                # NORMAL live and revisit only after it finishes; its old raw
                # result can contribute an immutable corridor certificate,
                # while the next source still reruns every live safety gate.
                self._proposal_future=pending
                self.dynamic_debug[
                    'prepared_geometry_retained_for_live_validation']=True
                return False
            if self.dynamic_debug.get('proposal_rejected')=='D_CURRENT_PARALLEL_CLEARANCE_UNPROVEN':
                self._proposal_future=pending
                self.dynamic_debug['prepared_geometry_retained_for_current_parallel_proof']=True
                if getattr(self,'mixed_traffic_normal_enabled',False):
                    # Retain the non-executable fallback while the isolated
                    # worker ranks a replacement from the latest covariance
                    # and source pose.  The replacement still grants no
                    # permission and repeats every owner live gate.
                    self._prepare_refresh_proposal_if_idle(
                        reference,groups,pose,lead,value,kwargs)
                    self.dynamic_debug[
                        'prepared_geometry_refresh_for_current_parallel_proof']=True
                return False
            if self.dynamic_debug.get('proposal_rejected')=='D_CURRENT_PARALLEL_SELECTION_RESERVE_UNPROVEN':
                self._proposal_future=pending
                self.dynamic_debug['prepared_geometry_retained_for_current_parallel_selection_reserve']=True
                # The retained path grants no permission, but its lateral
                # offset was ranked against an older partial vehicle view.
                # A later, wider face can still prove the base .7 m gap while
                # failing the unchanged .85 m repeated-view selection reserve.
                # Re-rank immutable alternatives from the latest owner pose in
                # every mode so a larger already-configured offset can be
                # considered.  All current-source parallel, rear, body, map,
                # PP and timed-traffic gates still run before ENTRY.
                current_offset=getattr(proposal.get('pair'),
                    'clearance_offset_m',0.)
                self._prepare_refresh_proposal_if_idle(
                    reference,groups,pose,lead,value,kwargs,
                    clearance_offset_exclusive_floor_m=current_offset)
                self.dynamic_debug[
                    'prepared_geometry_refresh_for_current_parallel_selection_reserve']=True
                return False
            if self.dynamic_debug.get('proposal_rejected')=='D_FRESH_PASSING_SPACE_UNPROVEN':
                recovery=getattr(self,'_phase_f_longitudinal_recovery',None) or {}
                refresh=(getattr(self,'mixed_traffic_normal_enabled',False)
                    and recovery.get('ready') is True
                    and recovery.get('lateral_permission') is False
                    and recovery.get('entry_permission') is False)
                if not refresh:
                    self._proposal_future=pending
                    self.dynamic_debug['prepared_geometry_retained_for_current_kinematic_proof']=True
                    return False
                # Phase F may prove only native-lane longitudinal recovery
                # while lateral admission remains closed.  Do not pin that
                # recovery to geometry prepared at the old low-speed pose:
                # queue a latest-pose immutable replacement while the normal
                # collision/stopping guard continues to own longitudinal
                # motion.  The replacement still repeats every owner safety
                # gate and grants no ENTRY by being prepared.
                self.dynamic_debug[
                    'prepared_geometry_refresh_for_longitudinal_recovery']=True
                self._proposal_future=pending
                self._prepare_refresh_proposal_if_idle(
                    reference,groups,pose,lead,value,kwargs)
                return False
            if self.dynamic_debug.get('proposal_rejected')=='D_CURRENT_REAR_COVERAGE_UNPROVEN':
                recovery=getattr(self,'_phase_f_longitudinal_recovery',None) or {}
                refresh=(getattr(self,'mixed_traffic_normal_enabled',False)
                    and recovery.get('ready') is True
                    and recovery.get('lateral_permission') is False
                    and recovery.get('entry_permission') is False)
                if not refresh:
                    if (getattr(self,'independent_warmup_geometry',False)
                            and not getattr(
                                self,'mixed_traffic_normal_enabled',False)):
                        # D must keep retrying the unchanged current rear
                        # proof, but a usable rear epoch can arrive only after
                        # the fixed approach has advanced.  Keep the current
                        # owner path as the fast retry and prepare exactly one
                        # no-permission latest-pose replacement in parallel.
                        # If this is still the map-only worker path, force its
                        # first owner rebuild on the next cycle.  Once an owner
                        # path exists, the consumed-path branch adopts only
                        # the warmed replacement and repeats every live/raw/
                        # rear/map/controller gate before ENTRY.
                        if proposal.get('owner_regenerated_path') is True:
                            owner_dynamic=proposal.get('dynamic',{})
                            approach_end=owner_dynamic.get('approach_end_s')
                            pair=proposal.get('pair')
                            remaining=(float(approach_end)-
                                pair.original_index.project(pose[:2])
                                if pair is not None and isinstance(
                                    approach_end,(int,float,
                                        np.integer,np.floating)) and
                                    not isinstance(approach_end,bool) and
                                    math.isfinite(float(approach_end))
                                else -math.inf)
                            travel_speed=max(float(kwargs['speed_kmh']),
                                self._entry_speed())/3.6
                            warm_at=2.5+travel_speed*(.6+getattr(
                                self,'active_source_reserve_s',.4))
                            if remaining<=warm_at:
                                self._warm_phase_f_rear_retry_owner_rebuild(
                                    proposal,pose,lead,value,kwargs,
                                    'current_rear_coverage_owner_rebuild_warmed')
                            else:
                                self.dynamic_debug[
                                    'current_rear_owner_rebuild_deferred']=dict(
                                        remaining_approach_m=remaining,
                                        warm_at_remaining_m=warm_at,
                                        motion_permission=False,
                                        entry_permission=False)
                        else:
                            proposal['regenerate_from_current_owner']=True
                            self.dynamic_debug[
                                'current_rear_coverage_owner_rebuild_required']=dict(
                                    motion_permission=False,
                                    entry_permission=False,
                                    every_live_rear_source_gate_required_again=True)
                    self._proposal_future=pending
                    self.dynamic_debug[
                        'prepared_geometry_retained_for_current_rear_proof']=True
                    return False
                # Native-lane acceleration remains under the unchanged NORMAL
                # raw collision/visibility guard. Rebuild immutable geometry
                # from the latest pose while ENTRY stays closed; actual rear
                # coverage and every live/map/controller gate remain required
                # again before any lateral motion.
                self.dynamic_debug[
                    'prepared_geometry_refresh_for_longitudinal_recovery']=True
                self._proposal_future=pending
                self._prepare_refresh_proposal_if_idle(
                    reference,groups,pose,lead,value,kwargs)
                return False
            if self.dynamic_debug.get('proposal_rejected') in (\
                    'D_ENTRY_COMMAND_SPEED_PENDING',
                    'D_ADAPTIVE_ENTRY_SPEED_PENDING'):
                self._proposal_future=pending
                self.dynamic_debug[
                    'prepared_geometry_retained_until_entry_speed']=True
                # Keep the proved fixed onset while Ego reaches the command.
                # The isolated live validation was already scheduled above;
                # its immutable certificate grants no permission, but avoids
                # starting that expensive work only after this approach has
                # nearly expired.  Never refresh every owner cycle because
                # that moves the onset indefinitely and consumes the lead gap.
                return False
            if self.dynamic_debug.get('proposal_rejected') in (\
                    'D_PREPARED_APPROACH_CONSUMED',
                    'D_PREPARED_APPROACH_RECOVERY_DISTANCE_UNPROVEN') and \
                    self._retain_phase_f_pair_for_owner_rebuild(proposal,
                        'prepared_pair_retained_for_consumed_owner_rebuild',
                        preserve_warmed_owner=bool(proposal.pop(
                            '_rear_retry_owner_rebuild_warmed',False))):
                # Reusing the immutable pair avoids a whole geometry search
                # and preserves its safe lateral offset.  The consumed path
                # itself is never reused and grants no motion permission.
                self._proposal_future=pending
                return False
            if self.dynamic_debug.get('proposal_rejected')=='D_FINAL_REAR_COVERAGE_UNPROVEN':
                # Keep a still-live current-owner path for the immediate
                # source retry, while warming a no-permission replacement in
                # parallel. If its onset is consumed, the common consumed
                # branch collects that already-running replacement.
                if proposal.get('owner_regenerated_path') is not True:
                    proposal['regenerate_from_current_owner']=True
                else:self._warm_phase_f_rear_retry_owner_rebuild(
                    proposal,pose,lead,value,kwargs,
                    'final_rear_coverage_owner_rebuild_warmed')
                self._proposal_future=pending
                self.dynamic_debug[
                    'prepared_geometry_retained_for_final_rear_proof']=True
                self.dynamic_debug[
                    'prepared_geometry_owner_regeneration_after_rear_wait']=True
                return False
            if self.dynamic_debug.get('proposal_rejected')==\
                    'D_FINAL_REAR_REFRESH_BUDGET_UNPROVEN':
                # The refresher has already scheduled a strictly newer rear
                # epoch. Keep an already current-owner path in admission so
                # source wakeup can immediately repeat every live proof. A
                # map-only proposal still needs owner regeneration, while a
                # later coverage/source-budget/consumed rejection discards a
                # pose-relative path whose physical proof actually expired.
                if proposal.get('owner_regenerated_path') is not True:
                    proposal['regenerate_from_current_owner']=True
                else:self._warm_phase_f_rear_retry_owner_rebuild(
                    proposal,pose,lead,value,kwargs,
                    'final_rear_refresh_owner_rebuild_warmed')
                self._proposal_future=pending
                self.dynamic_debug[
                    'prepared_geometry_retained_for_final_rear_refresh']=True
                self.dynamic_debug[
                    'prepared_geometry_owner_regeneration_after_rear_wait']=True
                return False
            if self.dynamic_debug.get('proposal_rejected')=='D_FINAL_REAR_SOURCE_BUDGET_UNPROVEN':
                # The exact proof succeeded but its epoch lacked the active
                # reserve. Keep the eligible owner path for a fast newer-
                # source retry and warm a no-permission current-pose backup.
                # A consumed onset switches to that backup through the common
                # rebuild branch; every safety gate still repeats.
                if proposal.get('owner_regenerated_path') is not True:
                    proposal['regenerate_from_current_owner']=True
                else:self._warm_phase_f_rear_retry_owner_rebuild(
                    proposal,pose,lead,value,kwargs,
                    'final_rear_source_budget_owner_rebuild_warmed')
                self._proposal_future=pending
                self.dynamic_debug[
                    'prepared_geometry_retained_for_final_rear_source_budget']=True
                self.dynamic_debug[
                    'prepared_geometry_owner_regeneration_after_rear_wait']=True
                return False
            if self.dynamic_debug.get('proposal_rejected') in (
                    'BODY_COLLISION','REFERENCE_CLEARANCE',
                    'D_PREDICTED_TRAFFIC_CONFLICT'):
                # These reasons come from the owner-only live obstacle sweep,
                # not from immutable map/controller preparation.  Reject the
                # current source exactly as before, but retain only the
                # non-executable geometry so the next original sensor frame
                # can repeat every live/raw/rear/timed gate immediately.
                # Rebuilding the identical map geometry here consumed the
                # short passing window after a transient split vehicle view.
                self._proposal_future=pending
                self.dynamic_debug[
                    'prepared_geometry_retained_for_live_obstacle_revalidation']=True
                return False
            if self.dynamic_debug.get('proposal_rejected')=='D_ADMISSION_SOURCE_AGE_MARGIN' or (value is not None and (time.time_ns()-value['source_stamp_ns'])/1e9>.5):
                self._proposal_future=pending
                self.dynamic_debug['prepared_geometry_retained_for_fresh_revalidation']=True
                raise PlanningTransactionDeferred('D_ADMISSION_SOURCE_AGE_MARGIN_NO_SECOND_FOLLOW_COMPUTATION')
        self._prepare_proposal_if_idle(reference,groups,pose,lead,value,kwargs)
        return False
    def _proposal_task(self,reference,pose,lead,value,kwargs):
        # Node-bound asynchronous search helpers are not geometry inputs.
        arguments={k:v for k,v in kwargs.items()
            if k not in ('entry_search','return_search')}
        # Geometry-only preparation defers all transient/raw occupancy to the
        # owner. Avoid copying those large objects to the worker only to
        # discard them there; retain the exact lead and identity fields used
        # by immutable map/controller preparation.
        worker_lead=dict(track=dict(lead['track']))
        worker_value={key:value[key] for key in
            ('tracker_session_id','source_stamp_ns')}
        executor=(getattr(self,'_geometry_executor',None) or
            self._proposal_executor)
        return executor.submit(
            prepare_current,self._lane_snapshot,self.config,(),reference,
            (),pose,worker_lead,worker_value,arguments,
            self._proposal_generation)
    def _promote_refreshed_proposal(self):
        refresh=getattr(self,'_proposal_refresh_future',None)
        if refresh is None or not refresh.done():return False
        self._proposal_future=refresh
        self._proposal_map_context=self._proposal_refresh_map_context
        self._proposal_refresh_future=None
        self._proposal_refresh_map_context=None
        self.dynamic_debug['refreshed_geometry_promoted']=True
        return True
    def _prepare_refresh_proposal_if_idle(self,reference,groups,pose,lead,value,
            kwargs,clearance_offset_exclusive_floor_m=None):
        if (getattr(self,'_proposal_refresh_future',None) is None and
                self._lane_snapshot is not None):
            self._proposal_refresh_map_context=self._map_identity()
            task_kwargs=kwargs
            if clearance_offset_exclusive_floor_m is not None:
                # A current owner rejection proves only that this candidate
                # lacks the unchanged repeated-view reserve.  Keep all lower
                # offsets out of this one immutable refresh so the worker can
                # test the next configured map-safe alternative.  The result
                # still grants no permission and every live gate reruns.
                task_kwargs=dict(kwargs,
                    proposal_clearance_offset_exclusive_floor_m=float(
                        clearance_offset_exclusive_floor_m))
            self._proposal_refresh_future=self._proposal_task(
                reference,pose,lead,value,task_kwargs)
        self.dynamic_debug['geometry_refresh_pending']=\
            self._proposal_refresh_future is not None
    def _prepare_proposal_if_idle(self,reference,groups,pose,lead,value,kwargs):
        # Preparation owns process-local geometry and grants no permission.
        # Safe following must not prevent future geometry from being ready.
        if (self._proposal_future is None and
                getattr(self,'_proposal_refresh_future',None) is None and
                self._lane_snapshot is not None):
            self._proposal_map_context=self._map_identity()
            self._proposal_future=self._proposal_task(
                reference,pose,lead,value,kwargs)
        self.dynamic_debug['geometry_preparation_pending']=bool(
            self._proposal_future is not None or
            getattr(self,'_proposal_refresh_future',None) is not None)
    def _prepare_during_warmup(self,reference,groups,pose,lead,value,kwargs):
        self._promote_refreshed_proposal()
        self._refresh_normal_bank(kwargs)
        pending=self._proposal_future
        if pending is not None and pending.done():
            proposal=pending.result();plan=proposal.get('dynamic');pair=proposal.get('pair')
            identity_keep=(proposal.get('accepted_geometry') and
                plan is not None and pair is not None
                and proposal.get('generation')==self._proposal_generation
                and proposal.get('tracker_session')==value['tracker_session_id']
                and proposal.get('lead_id')==lead['track']['id'])
            approach_keep=(identity_keep and
                plan['approach_end_s']-
                    pair.original_index.project(pose[:2])>=2.5)
            if (identity_keep and not approach_keep and
                    getattr(self,'mixed_traffic_normal_enabled',False)):
                # Tracking/time warmup may outlive the pose-relative path,
                # but it does not invalidate the already map-proved lane pair.
                # Keep only that non-executable geometry and rebuild the path
                # from the next current owner pose. D/E retain their existing
                # replacement behavior. Every live/raw/rear gate reruns.
                self._retain_phase_f_pair_for_owner_rebuild(proposal,
                    'warmup_immutable_pair_retained_for_owner_rebuild')
            elif not approach_keep:
                self._proposal_future=None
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
        self._planning_transaction_value=None;self._rear_proof_cache={}
        try:return self._plan(reference,groups,pose,route_waypoints=route_waypoints,**kwargs)
        except Exception:
            import traceback
            traceback.print_exc()
            raise
        finally:
            self._planning_transaction_value=None
            self._rear_proof_cache=None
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
            if (self.dynamic is None and self.state in
                    ('AVOID_ENTRY','AVOID_HOLD','RETURN')):
                if (getattr(self,'_fixed_scenario_active',None) is not None
                        and kwargs.get('observation_valid',False)):
                    # The recorded static maneuver consumes fresh raw LiDAR
                    # directly. A gap in the dynamic traffic tracker must not
                    # replace that already committed B path with a 0 km/h D
                    # hold; stale raw perception still follows the unchanged
                    # safety-stop branch below.
                    static_kwargs=dict(kwargs)
                    static_kwargs.pop('tracker_session_id',None)
                    return self._run_static_plan(reference,groups,pose,value,
                        route_waypoints,static_kwargs)
                return self._hold_committed_static_tracking_gap(
                    reference,groups,pose,value,route_waypoints,kwargs,age)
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
        # A configured fixed-demo static maneuver owns its recorded approach,
        # path and return.  Do this before UNKNOWN/MOVING classification can
        # route the same parked actor into dynamic FOLLOW warmup.  B still
        # receives every live raw group and reruns its unchanged body, map,
        # boundary and Phase-A normal-safety checks on every cycle.
        fixed_status=(self.fixed_scenario_status(
            static_kwargs.get('global_reference'),pose,
            static_kwargs.get('speed_kmh',0.))
            if self.dynamic is None else None)
        if (fixed_status is not None and not fixed_status['active'] and
                not fixed_status['ready']):
            result=self._follow(reference,groups,pose,kwargs,
                reason='D_FIXED_STATIC_APPROACH',normal_clear=True)
            if result.get('blocked'):return result
            cap=result.get('speed_cap_kmh')
            result.update(active=True,
                speed_cap_kmh=(fixed_status['target_speed_kmh']
                    if cap is None else min(cap,
                        fixed_status['target_speed_kmh'])),
                fixed_static_scenario=dict(name=fixed_status['name'],
                    phase='APPROACH',path_error_m=fixed_status['path_error_m'],
                    approach_distance_m=fixed_status['approach_distance_m'],
                    target_speed_kmh=fixed_status['target_speed_kmh']))
            self.dynamic_debug=dict(result.get('dynamic_debug',{}))
            self.dynamic_debug['fixed_static_scenario_owner']='APPROACH_A'
            result['dynamic_debug']=self.dynamic_debug
            return result
        if fixed_status is not None:
            result=self._run_static_plan(reference,groups,pose,value,
                route_waypoints,static_kwargs)
            self.dynamic_debug=dict(result.get('dynamic_debug',{}))
            self.dynamic_debug['fixed_static_scenario_owner']='MANEUVER_B'
            self.dynamic_debug['normal_scene_memory_timing_ms']=dict(
                getattr(self.normal_guard.occupancy,'timing_ms',{}))
            self.dynamic_debug['normal_safety_timing_ms']=dict(
                getattr(self.normal_guard,'timing_ms',{}))
            self.dynamic_debug['mapped_filter_timing_ms']=dict(
                getattr(self,'_last_mapped_filter_timing_ms',{}))
            result['dynamic_debug']=self.dynamic_debug
            return result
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
        kinematic_time_reacquisition=False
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
            kinematic_time_reacquisition=bool(isinstance(
                value.get('kinematic_time'),dict) and isinstance(
                value['kinematic_time'].get('low_speed_continuation'),dict))
            if self.dynamic is not None and kinematic_time_reacquisition:
                self.begin_low_speed_time_reacquisition(
                    value.get('source_stamp_ns'),value.get('tracker_session_id'))
            value=select_basis(converted,getattr(self,'prediction_time_basis',SOURCE_CLOCK))
            if (self.dynamic is not None and self._time_uncertainty_hold_active
                    and not kinematic_time_reacquisition):
                return self._time_uncertainty_hold_result(
                    'D_KINEMATIC_TIME_RECOVERY_VALIDATION')
        lead=self._lead(value,reference,pose)
        if self.dynamic is None and not kwargs.get('motion_authorized',False):
            self._refresh_normal_bank(kwargs)
            return self._follow(reference,groups,pose,kwargs,lead,'D_DISARMED_NO_LATERAL_PREPARATION')
        if self.dynamic is None:
            if kinematic_time_reacquisition:
                # A continuation retains the last native rate at the
                # unchanged 0.15 precision limit; it is not a new time
                # measurement.  Keep lateral authority closed and remain
                # below the existing reacquisition cap until the fixed 2.4 s
                # native window is measurable again.  Accelerating above the
                # continuation bound here used to create an endless
                # accelerate/discard/brake cycle.
                self.dynamic_debug['kinematic_time_reacquisition']=dict(
                    basis='BOUNDED_LOW_SPEED_NATIVE_WINDOW_REACQUISITION_V1',
                    lateral_permission=False,entry_permission=False,
                    speed_cap_kmh=TIME_HOLD_REACQUISITION_SPEED_KMH,
                    precision_limit_unchanged=.15,
                    native_fixed_window_required=True)
                return self._follow(reference,groups,pose,kwargs,lead,
                    'D_KINEMATIC_TIME_REACQUISITION')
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
                if self._fixed_scenarios:
                    # Fixed-demo mode has no generic B search between the
                    # recorded static windows. Keep the verified A path and
                    # let D resume only when a real traffic target appears.
                    return self._follow(reference,groups,pose,kwargs,
                        reason='D_FIXED_DEMO_NORMAL_A',normal_clear=True)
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
                # ``reason`` is a control input in ``_follow``: it decides
                # whether an exact, same-lead longitudinal recovery proof may
                # persist while the lateral admission gates are retried.
                # Keep the detailed lateral rejection in its own field.  A
                # diagnostic suffix here used to turn harmless rear/parallel
                # retries into a 30 -> 5 km/h command drop, consume the fixed
                # approach, and make otherwise valid geometry unavailable.
                return self._follow(reference,groups,pose,kwargs,lead,
                    'D_PASSING_UNPROVEN')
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
        prediction_command=self._active_prediction_command_speed()
        prediction_speed=max(kwargs['speed_kmh'],prediction_command)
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
        prediction_options=dict(now_ns=now,source_ns=value['source_stamp_ns'],minimum_speed_kmh=min(kwargs['speed_kmh'],prediction_command),margin_m=self.config.obstacle_margin_m+self.config.tracking_limit_m,maximum_stale_track_speed_kmh=(self.maximum_rear_traffic_speed_kmh if getattr(self,'mixed_traffic_normal_enabled',False) else None),protected_track_ids=(d['lead_id'],))
        risk=assess(path,pose,prediction_speed,prediction_tracks,self.body,**prediction_options);self.dynamic_debug['live_prediction']=risk
        timing['timed_traffic_ms']=(time.perf_counter()-mark)*1000
        if not risk['ready']:
            observer=getattr(self,'live_prediction_failure_observer',None)
            if observer is not None:observer(path,pose,prediction_speed,prediction_tracks,self.body,prediction_options,risk)
        risk,live_prediction_cap,conflict_hold=\
            self._phase_f_adaptive_live_prediction(path,pose,
                prediction_speed,prediction_tracks,prediction_options,risk,
                kwargs['speed_kmh'])
        if reason:return self.stop('D_LIVE_'+reason)
        if not risk['ready']:
            if self._time_uncertainty_reacquisition_active:
                return self._live_traffic_reacquisition_hold_result(path,risk)
            if risk.get('reason')=='D_TRAFFIC_TRACK_STALE':
                return self._live_traffic_stale_hold_result(path,risk)
            if conflict_hold:
                return self._live_traffic_conflict_hold_result(path,risk)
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
        if live_prediction_cap is not None:
            cap=min(cap,live_prediction_cap)
            self.dynamic_debug['decision']='D_LIVE_LEAD_SPEED_ADAPTATION'
            self.dynamic_debug['phase_f_live_lead_speed_adaptation'][
                'commanded_speed_cap_kmh']=cap
        return self._result(path,speed_cap=cap)
