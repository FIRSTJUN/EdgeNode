"""Fresh nominal feasibility against prepared fixed geometry, never gap permission.

Uses the original .8m/s² acceleration reservation, .6s source uncertainty,
motion-sigma reserve, 2s HOLD, and >=8m current return proof. All subsequent
measured body/map/PP/rear/timed checks remain mandatory.
"""
import math
from edgenode_planning.lane_geometry import sample
from .return_safety import nominal_return_reserve


def current_completion_space(plan,pair,pose,lead,body,current_speed_kmh,cruise_kmh,entry_kmh):
    v=cruise_kmh/3.6;initial=max(0.,min(v,current_speed_kmh/3.6));entry=entry_kmh/3.6
    station=pair.original_index.project(pose[:2]);lead_station=pair.original_index.project(lead['center_xy'])
    _,forward=sample(pair.original,station)
    speed=sum(a*b for a,b in zip(lead['velocity_xy_mps'],forward))+min(.3,lead.get('motion_sigma_mps') or 0.)
    if not all(math.isfinite(x)for x in (v,initial,entry,station,lead_station,speed)) or not 0.<entry<=v or speed<.3 or v-speed<1.:
        return dict(proven=False,reason='D_NO_POSITIVE_PASSING_SPEED')
    reserve=nominal_return_reserve(lead,forward,speed)
    separation=plan['required_return_gap_m']+body.rear_overhang_m+lead['vehicle_length_model_m']/2+1.+reserve
    acceleration_penalty=(v-initial)**2/(2*.8*v)
    remaining_entry=max(0.,plan['entry_end_s']-station)
    entry_penalty=remaining_entry*(1/entry-1/v)
    duration=(lead_station-station+separation+speed*(acceleration_penalty+entry_penalty))/(v-speed)
    required=max(station+v*duration,plan['entry_end_s']+v*2.)
    finish=plan['return_end_s']+plan['native_handoff_tail_m']
    support_limit=plan.get('native_handoff_support_end_s',pair.length)
    return_limit=min(pair.length,plan.get('native_paired_return_limit_s',pair.length))
    proven=required<=plan['return_start_s'] and finish<=support_limit and plan['return_end_s']<=return_limit and plan['required_return_gap_m']>=8.
    return dict(proven=proven,reason='D_CURRENT_COMPLETION_SPACE_PROVEN'if proven else'D_FRESH_PASSING_SPACE_UNPROVEN',
                required_return_start_s=required,fixed_return_start_s=plan['return_start_s'],
                fixed_finish_s=finish,available_finish_s=support_limit,paired_return_limit_s=pair.length,remaining_entry_m=remaining_entry,
                acceleration_time_penalty_s=acceleration_penalty,entry_time_penalty_s=entry_penalty,
                current_speed_kmh=current_speed_kmh,lead_upper_speed_mps=speed,
                required_return_gap_m=plan['required_return_gap_m'],return_time_uncertainty_reserve_m=reserve,
                no_live_motion_or_return_permission=True)
