"""Native-lane entry/hold/return geometry with finite mission return space."""
import math
from edgenode_planning.lane_geometry import PolylineIndex,sample,arc,curvature_at
from edgenode_planning.lattice_path import transition,center_suffix
from edgenode_static20_experiment.entry_search import matched_approach_prefix
from .return_safety import nominal_return_reserve

APPROACH_M=8.0
PREPARED_APPROACH_M=12.0
MAXIMUM_PREPARED_APPROACH_M=45.0

class ManeuverInfeasible(ValueError):
    def __init__(self,reason,**context):
        super().__init__(reason);self.context=context

def transition_length(pair,pose,speed_kmh):
    origin=pair.original_index.project(pose[:2]);point=sample(pair.original,origin)[0]
    native=getattr(pair,'native_adjacent',pair.adjacent);index=PolylineIndex(native)
    original=sample(native,max(0.,min(index.lengths[-1],index.project(point))))[0]
    shifted=sample(pair.adjacent,max(0.,min(pair.adjacent_index.lengths[-1],pair.adjacent_index.project(point))))[0]
    width=math.dist(point[:2],original[:2]);distance=math.dist(point[:2],shifted[:2])
    # Reserve controller response margin below the unchanged 1.5 m/s² gate.
    # A 22 m reference admitted near that limit failed the next measured-state
    # PP rollout in the fixed-sensor D31 trial. Longer geometry also reserves
    # its extra road length and rear exposure; no safety limit is increased.
    # Lateral offset also rotates the long vehicle body during a transition.
    # Scale by the full centreline-distance ratio so larger clearance
    # candidates retain the unchanged body + tracking margin at the adjacent
    # lane's outer boundary.  The former square-root scale left a safe HOLD
    # candidate with its corners outside that margin during ENTRY.
    return max(26.,4.7*speed_kmh/3.6)*max(1.,distance/max(.1,width))

def maneuver(pair,pose,curvature,speed_kmh,lead,body,*,return_gap_m=8.,minimum_handoff_tail_m=0.,initial_speed_kmh=None,additional_hold_distance_m=None,entry_speed_kmh=None,approach_m=APPROACH_M,geometry_only=False,maximum_prepared_approach_m=PREPARED_APPROACH_M,transition_reduction_m=0.,owner_current_pose_rebuild=False):
    if type(geometry_only)is not bool:raise ValueError('D geometry preparation mode must be boolean')
    if type(owner_current_pose_rebuild)is not bool:
        raise ValueError('D owner current-pose rebuild mode must be boolean')
    if (isinstance(maximum_prepared_approach_m,bool) or
            not isinstance(maximum_prepared_approach_m,(int,float)) or
            not math.isfinite(maximum_prepared_approach_m) or
            not PREPARED_APPROACH_M<=maximum_prepared_approach_m<=
                MAXIMUM_PREPARED_APPROACH_M):
        raise ValueError('D_INVALID_PREPARED_APPROACH_BOUND')
    if (isinstance(transition_reduction_m,bool) or
            not isinstance(transition_reduction_m,(int,float)) or
            not math.isfinite(transition_reduction_m) or
            not 0.<=transition_reduction_m<=3.):
        raise ValueError('D_INVALID_TRANSITION_REDUCTION')
    maximum_approach=(maximum_prepared_approach_m
        if geometry_only or owner_current_pose_rebuild else APPROACH_M)
    if not math.isfinite(approach_m) or not 4.<=approach_m<=maximum_approach:
        raise ValueError('D_INVALID_APPROACH_GEOMETRY')
    v=speed_kmh/3.6;origin=pair.original_index.project(pose[:2]);lead_station=pair.original_index.project(lead['center_xy'])
    row=sample(pair.original,origin)
    if row is None:
        # During a native-link handoff the asynchronously prepared lane bank
        # can still refer to the section just left.  That map snapshot grants
        # no permission: reject it as ordinary infeasible geometry so the
        # owner can refresh the current-link bank on the next source frame.
        raise ManeuverInfeasible('D_CURRENT_NATIVE_SECTION_UNPROVEN',
            origin_s=origin,available_finish_s=pair.length)
    lead_speed=sum(a*b for a,b in zip(lead['velocity_xy_mps'],row[1]))+min(.3,lead.get('motion_sigma_mps') or 0.)
    if lead_speed<.3 or v-lead_speed<1.:raise ValueError('D_NO_POSITIVE_PASSING_SPEED')
    length=transition_length(pair,pose,speed_kmh)-transition_reduction_m
    if length<20.:raise ValueError('D_INVALID_TRANSITION_REDUCTION')
    entry_station=origin+approach_m+length
    if entry_station>=pair.length:
        raise ManeuverInfeasible('D_ENTRY_SPACE_UNPROVEN',origin_s=origin,required_entry_s=entry_station,available_finish_s=pair.length)
    adjacent=pair.adjacent_index.project(sample(pair.original,entry_station)[0])
    # An estimated completion time reserves map space; the actual front gap
    # is re-proved from fresh observations before the fixed return begins.
    return_reserve=nominal_return_reserve(lead,row[1],lead_speed)
    separation=return_gap_m+body.rear_overhang_m+lead['vehicle_length_model_m']/2+1.+return_reserve
    initial=v if initial_speed_kmh is None else max(0.,min(v,initial_speed_kmh/3.6))
    # Space reservation includes acceleration from the measured approach
    # speed. Constant requested speed from the first point starts RETURN too
    # early after a slow tracking warmup. This nominal .8 m/s² model grants no
    # motion permission; actual timed sweeps and the fresh >=8m gap still gate.
    acceleration_time_penalty_s=(v-initial)**2/(2*.8*v)
    entry_v=v if entry_speed_kmh is None else entry_speed_kmh/3.6
    if not math.isfinite(entry_v) or not 0.<entry_v<=v:raise ValueError('D_INVALID_ENTRY_SPEED_RESERVATION')
    entry_time_penalty_s=(approach_m+length)*(1/entry_v-1/v)
    duration=(lead_station-origin+separation+lead_speed*(acceleration_time_penalty_s+entry_time_penalty_s))/(v-lead_speed)
    return_station=max(origin+v*duration,entry_station+v*2.)
    end=return_station+length
    # Native tail covers the unchanged live timed/stopping horizon until the
    # measured return handoff. Normal driving then supplies its own speed plan.
    horizon=max(2.,.3+v/(2*4.)+.6)
    tail_m=max(body.wheelbase_m+body.front_overhang_m+3.,v*horizon+3.,minimum_handoff_tail_m)
    handoff_reference=getattr(pair,'native_handoff_reference',pair.original)
    handoff_limit=arc(handoff_reference)[-1]
    return_limit=pair.length
    if hasattr(pair,'native_handoff_reference'):
        return_limit-=body.wheelbase_m+body.front_overhang_m+.5
    required=end+tail_m
    if (required>handoff_limit or end>return_limit) and not geometry_only:
        raise ManeuverInfeasible('D_RETURN_SPACE_UNPROVEN',origin_s=origin,lead_s=lead_station,
            lead_upper_speed_mps=lead_speed,ego_speed_mps=v,required_finish_s=required,
            available_finish_s=handoff_limit,available_return_finish_s=return_limit,transition_m=length,return_start_s=return_station)
    # A velocity forecast is not proof that the observed return gap will be
    # ready at its nominal crossing. Reserve additional *mapped* HOLD travel
    # before fixing the C2 return. The full native tail remains intact and the
    # live current covariance-enclosed >=8m gate still grants permission.
    if additional_hold_distance_m is not None and (not math.isfinite(additional_hold_distance_m) or additional_hold_distance_m<0.):
        raise ValueError('D_INVALID_ADDITIONAL_HOLD_RESERVATION')
    nominal_return_station=return_station
    spare=max(0.,min(return_limit-end,handoff_limit-required)-.5)
    extra_hold=spare if additional_hold_distance_m is None else min(additional_hold_distance_m,spare)
    return_station+=extra_hold;end=return_station+length
    if geometry_only:
        # Prepare immutable map geometry even while the measured warmup speed
        # cannot yet complete it. This NEVER grants kinematic permission.
        # A fresh owner proof must fit the SAME fixed latest return station.
        return_station=min(return_limit-length-.5,handoff_limit-length-tail_m-.5)
        if return_station<entry_station+v*2.:
            raise ManeuverInfeasible('D_GEOMETRY_HOLD_SPACE_UNPROVEN',entry_end_s=entry_station,
                latest_return_start_s=return_station,minimum_hold_m=v*2.)
        end=return_station+length;extra_hold=max(0.,return_station-nominal_return_station)
    approach=matched_approach_prefix(pair.original,pose,curvature,origin,approach_m)
    future,tangent=sample(pair.original,origin+approach_m)
    entry=transition(future[:2],math.atan2(tangent[1],tangent[0]),curvature_at(pair.original,origin+approach_m),pair.adjacent,adjacent,length)
    adjacent_return=pair.adjacent_index.project(sample(pair.original,return_station)[0]);hold=center_suffix(pair.adjacent,adjacent,adjacent_return)
    p,t=sample(pair.adjacent,adjacent_return);back=transition(p[:2],math.atan2(t[1],t[0]),curvature_at(pair.adjacent,adjacent_return),pair.original,end,length)
    tail=center_suffix(handoff_reference,end,end+tail_m)
    fixed=approach+entry[1:]+hold[1:]+back[1:]+tail[1:]
    result=dict(points=fixed,approach=approach,approach_m=approach_m,native_handoff_tail_m=tail_m,approach_end_s=origin+approach_m,entry=entry,hold=hold,back=back,entry_end_s=entry_station,return_start_s=return_station,return_end_s=end,transition_m=length,transition_reduction_m=transition_reduction_m,expected_passing_time_s=duration+acceleration_time_penalty_s+entry_time_penalty_s+extra_hold/v,entry_time_penalty_s=entry_time_penalty_s,nominal_entry_speed_kmh=entry_v*3.6,nominal_return_start_s=nominal_return_station,additional_mapped_hold_m=extra_hold,hold_reservation_policy='ALL_CERTIFIED_NATIVE_SPARE' if additional_hold_distance_m is None else 'EXPLICIT_CAPPED_NATIVE_SPARE',acceleration_time_penalty_s=acceleration_time_penalty_s,reserved_initial_speed_kmh=initial*3.6,lead_forward_mps=lead_speed,required_return_gap_m=return_gap_m,return_time_uncertainty_reserve_m=return_reserve)
    if geometry_only:result.update(preparation_kinematic_permission=False,snapshot_kinematic_feasible=required<=handoff_limit and nominal_return_station+length<=return_limit,snapshot_required_finish_s=required)
    if hasattr(pair,'native_handoff_reference'):
        result.update(native_handoff_support_end_s=handoff_limit,native_paired_return_limit_s=return_limit,native_handoff_reference_evidence=pair.native_handoff_evidence)
    return result
