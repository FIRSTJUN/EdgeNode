"""Offline SHADOW quintic Frenet generator. No ROS/control or policy reset API."""
import math
import numpy as np
from . import apf_shadow as apf
from .apf_path_diagnostics import ContinuousReference, stable_repulsive_field, quintic_return_minimum
from .apf_bounded_search import circle_curvature

AMPLITUDES=(2.8,3.2,3.6,4.)
LENGTH_FACTORS=(1.001,1.1,1.3)
STEP=.025
HARD_LIMIT=min(apf.LIMIT,.1604669)


def _rotate(x):return np.c_[-x[:,1],x[:,0]]


def trajectory(curve,s,amplitude,out_length,return_start,return_length):
    """Exact reference and Frenet derivatives, including reference speed terms."""
    v=curve.evaluate(s,1);a=curve.evaluate(s,2);j=curve.evaluate(s,3)
    w=np.linalg.norm(v,axis=1);h=np.sum(v*a,axis=1)
    n=_rotate(v/w[:,None])
    dn=_rotate(a/w[:,None]-v*(h/w**3)[:,None])
    ddn=_rotate(j/w[:,None]-2*a*(h/w**3)[:,None]-v*((np.sum(a*a+v*j,axis=1))/w**3)[:,None]+3*v*(h*h/w**5)[:,None])
    d=np.full(len(s),amplitude);dd=np.zeros(len(s));ddd=np.zeros(len(s))
    for mask,u,length,sign in [(s<=out_length,s/out_length,out_length,1),(s>=return_start,(s-return_start)/return_length,return_length,-1)]:
        u=np.clip(u[mask],0,1);f=10*u**3-15*u**4+6*u**5
        d[mask]=amplitude*(f if sign==1 else 1-f)
        dd[mask]=sign*amplitude*30*u*u*(1-u)**2/length
        ddd[mask]=sign*amplitude*60*u*(1-u)*(1-2*u)/length**2
    points=curve.evaluate(s)+n*d[:,None]
    first=v+dn*d[:,None]+n*dd[:,None]
    second=a+ddn*d[:,None]+2*dn*dd[:,None]+n*ddd[:,None]
    k=(first[:,0]*second[:,1]-first[:,1]*second[:,0])/np.linalg.norm(first,axis=1)**3
    return points,k,first,d


def _generate_curvature_constrained(path,tracks,ego,reference=None):
    curve=reference or ContinuousReference(path);obs=apf.objects(tracks)
    result=dict(mode='SHADOW_ONLY',actuation_enabled=False,approved=False,road_approval='UNKNOWN',input_status='UNKNOWN',policy_action='STOP',selection_status='STOP_HOLD',selected_side=None,selected_points=[],candidates={},original_path_modified=False,curvature_limit_1pm=HARD_LIMIT)
    if not tracks:return dict(result,reason='NO_OBSERVED_BLOCKER_NOT_FREE_SPACE_PROOF')
    if any(apf.motion(t) not in ('STATIONARY','STATIONARY_CANDIDATE') for t in tracks):return dict(result,reason='MOVING_OR_UNCERTAIN_BLOCKER')
    pose=np.asarray(ego,float)
    if pose.shape!=(3,) or not np.isfinite(pose).all():raise ValueError('INVALID_EGO')
    initial=np.array([pose[:2],pose[:2]+.001*np.array([math.cos(pose[2]),math.sin(pose[2])])])
    if apf.footprint_clearances(initial,obs)[0]<=0:return dict(result,reason='INITIAL_FOOTPRINT_COLLISION')
    s=np.linspace(0,curve.length,math.ceil(curve.length/STEP)+1);q=curve.evaluate(s)
    # Conservative full plateau while any known obstacle could overlap the body.
    stations=[float(s[np.argmin(np.linalg.norm(q-xy,axis=1))]) for xy,r in obs]
    extents=[apf.HALF_LENGTH_M+r+.2 for xy,r in obs]
    hold_begin=min(t-e for t,e in zip(stations,extents));hold_end=max(t+e for t,e in zip(stations,extents))
    base_peak=float(np.max(abs(curve.analytic_curvature(s))))
    for side,sign in [('left',1),('right',-1)]:
        attempts=[]
        for amplitude in AMPLITUDES:
            # Lower bound within the straight quintic family, not global optimum.
            minimum=quintic_return_minimum(amplitude,HARD_LIMIT)
            for factor in LENGTH_FACTORS:
                length=minimum*factor;required=2*length+max(0,hold_end-hold_begin)
                reasons=[]
                c=dict(amplitude_m=sign*amplitude,transition_length_m=length,minimum_quintic_transition_m=minimum,required_length_m=required,available_length_m=curve.length,out_available_m=hold_begin,return_available_m=curve.length-hold_end,hold_begin_m=hold_begin,hold_end_m=hold_end,points=[],maximum_curvature_1pm=None,minimum_clearance_m=None,geometry_feasible=False,rejection_reasons=reasons,approved=False,actuation_enabled=False,base_maximum_curvature_1pm=base_peak)
                if length>hold_begin or hold_end+length>curve.length:
                    reasons.append('INSUFFICIENT_OBSERVED_TRANSITION_DISTANCE');attempts.append(c);continue
                start=curve.length-length
                points,k,first,d=trajectory(curve,s,sign*amplitude,length,start,length)
                clear=apf.footprint_clearances(points,obs)
                peak=max(float(np.max(abs(k))),float(np.max(abs(circle_curvature(points)))))
                energy,force=stable_repulsive_field(points,obs,apf.HALF_WIDTH_M)
                # Identical APF energy and lateral regularization as bounded search;
                # peak term is retained as cost, with a separate hard constraint.
                cost=.12*amplitude**2+float(np.mean(energy))+1000*peak
                if peak>HARD_LIMIT:reasons.append('GENERATION_CURVATURE_CONSTRAINT')
                if np.min(clear)<=0:reasons.append('KNOWN_OBSTACLE_COLLISION')
                if np.max(abs(np.diff(k)))>.04:reasons.append('CURVATURE_DISCONTINUITY')
                if np.max(abs(np.diff(k)/np.diff(s)))>.4:reasons.append('DENSE_CURVATURE_RATE_LIMIT')
                if np.any(np.sum(first*curve.evaluate(s,1),axis=1)<=0):reasons.append('NO_FORWARD_PROGRESS')
                if np.linalg.norm(points[0]-pose[:2])>.35:reasons.append('PATH_START_NOT_AT_EGO')
                initial_heading=math.atan2(first[0,1],first[0,0]);heading_error=abs(math.atan2(math.sin(initial_heading-pose[2]),math.cos(initial_heading-pose[2])))
                if heading_error>.05:reasons.append('PATH_START_HEADING_MISMATCH')
                peak_index=int(np.argmax(abs(k)));station=float(s[peak_index]);phase='OUT' if station<length else 'RETURN' if station>start else 'HOLD'
                c.update(points=points.tolist(),maximum_curvature_1pm=peak,minimum_clearance_m=float(np.min(clear)),objective=cost,peak_station_m=station,peak_phase=phase,phase_peak_curvature={name:float(np.max(abs(k[mask]))) if np.any(mask) else None for name,mask in [('OUT',s<=length),('HOLD',(s>length)&(s<start)),('RETURN',s>=start)]},returned_to_reference=bool(np.linalg.norm(points[-1]-path[-1])<1e-7),return_start_m=start,curvature_jump_1pm=float(np.max(abs(np.diff(k)))),maximum_steering_rad=math.atan(2.84*peak),geometry_feasible=not reasons)
                attempts.append(c)
        feasible=[c for c in attempts if c['geometry_feasible']]
        populated=[c for c in attempts if c['points']]
        chosen=min(feasible or populated or attempts,key=lambda c:c.get('objective',c['required_length_m']))
        result['candidates'][side]=dict(chosen,attempts=attempts)
    feasible=[(side,c) for side,c in result['candidates'].items() if c['geometry_feasible']]
    if feasible:
        side,c=min(feasible,key=lambda item:item[1]['objective']);result.update(selected_side=side,selected_points=c['points'],selection_status='GEOMETRY_ONLY_UNVERIFIED_SHADOW',reason='ROAD_SENSOR_MAP_APPROVAL_STILL_UNKNOWN')
    else:result['reason']='NO_FEASIBLE_TRAJECTORY_WITHIN_RECORDED_PATH'
    return result


def generate_curvature_constrained(path,tracks,ego,reference=None):
    """Geometry diagnostics only. Invalid or uncertain data never authorizes motion."""
    try:return _generate_curvature_constrained(path,tracks,ego,reference)
    except (ValueError,TypeError,KeyError,IndexError,AttributeError,OverflowError) as exc:
        return dict(mode='SHADOW_ONLY',actuation_enabled=False,approved=False,road_approval='UNKNOWN',input_status='UNKNOWN',policy_action='STOP',selection_status='STOP_HOLD',selected_side=None,selected_points=[],candidates={},original_path_modified=False,curvature_limit_1pm=HARD_LIMIT,reason='INVALID_OR_INSUFFICIENT_INPUT:'+str(exc))
