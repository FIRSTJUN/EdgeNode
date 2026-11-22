"""Independent APF geometry audit. No ROS/control or lane-approval dependency."""
import math
import numpy as np
from . import apf_shadow as apf
from .pedestrian_logic import projection


def field_sample(point,tracks,ego=(0.,0.,0.),padding=0.):
    obs=apf.objects(tracks);point=np.asarray(point,float)
    energy,force=apf.repulsive_field(point[None,:],obs,padding)
    c,s=math.cos(ego[2]),math.sin(ego[2]);vector=force[0]
    details=[]
    for t,(xy,radius) in zip(tracks,obs):
        distance=float(np.linalg.norm(point-xy));effective=radius+padding
        details.append(dict(id=t.get('id'),obstacle_map_xy_m=xy.tolist(),distance_m=distance,
            obstacle_inflated_radius_m=radius,potential_radius_m=effective,
            force_active_center_distance_m=[effective+apf.DISTANCE_FLOOR_M,effective+apf.REPULSION_REACH_M],
            floor_plateau=distance-effective<=apf.DISTANCE_FLOOR_M))
    return dict(point_map_xy_m=point.tolist(),energy=float(energy[0]),Fx=float(vector[0]),Fy=float(vector[1]),
        force_base_xy=[float(c*vector[0]+s*vector[1]),float(-s*vector[0]+c*vector[1])],
        magnitude=float(np.linalg.norm(vector)),units='POTENTIAL_GRADIENT_UNITS_NOT_NEWTONS',obstacles=details,
        lateral_direction='AMBIGUOUS' if abs(-s*vector[0]+c*vector[1])<1e-10 and np.linalg.norm(vector)>0 else 'LEFT' if -s*vector[0]+c*vector[1]>1e-10 else 'RIGHT' if -s*vector[0]+c*vector[1]<-1e-10 else 'NONE',
        field_status='FLOOR_PLATEAU_OR_OVERLAP' if any(x['floor_plateau'] for x in details) else 'VALID_GRADIENT')


def audit_candidate(candidate,path,tracks):
    q=np.asarray(candidate['points'],float);reference,s,normal=apf.reference(path)
    obs=apf.objects(tracks);clear=apf.footprint_clearances(q,obs)
    first=np.gradient(q,s,axis=0);second=np.gradient(first,s,axis=0)
    k=(first[:,0]*second[:,1]-first[:,1]*second[:,0])/np.maximum(np.linalg.norm(first,axis=1),1e-6)**3
    rf=np.gradient(reference,s,axis=0);rs=np.gradient(rf,s,axis=0)
    rk=(rf[:,0]*rs[:,1]-rf[:,1]*rs[:,0])/np.maximum(np.linalg.norm(rf,axis=1),1e-6)**3
    lateral=np.sum((q-reference)*normal,axis=1)
    active=np.flatnonzero(abs(lateral)>.01)
    stations=[projection(t['observed_map_xy_m'],path)[1] for t in tracks]
    rear_clear=max((station+apf.HALF_LENGTH_M+radius for station,(_,radius) in zip(stations,obs)),default=s[-1])
    post=s>rear_clear;return_segment=s>max(stations,default=s[-1]);physical=[(xy,max(.35,t.get('radius_m',.35))) for t,(xy,_) in zip(tracks,obs)]
    def angle(v,w):return float(math.atan2(v[0]*w[1]-v[1]*w[0],v@w))
    return dict(max_lateral_offset_m=float(np.max(abs(lateral))),signed_lateral_extreme_m=float(lateral[int(np.argmax(abs(lateral)))]),
        clearance_min_m=None if not obs else float(np.min(clear)),
        conservative_body_to_pedestrian_m=apf.footprint_clearance(q,physical),
        maximum_curvature_1pm=float(np.max(abs(k))),steering_limit_1pm=apf.LIMIT,
        maximum_steering_rad=float(np.max(abs(np.arctan(2.84*k)))),curvature_jump_1pm=float(np.max(abs(np.diff(k)))),
        start_position_error_m=float(np.linalg.norm(q[0]-reference[0])),end_position_error_m=float(np.linalg.norm(q[-1]-reference[-1])),
        start_heading_error_rad=angle(rf[0],first[0]),end_heading_error_rad=angle(rf[-1],first[-1]),
        start_curvature_error_1pm=float(k[0]-rk[0]),end_curvature_error_1pm=float(k[-1]-rk[-1]),
        deviation_start_station_m=float(s[active[0]]) if len(active) else None,
        deviation_end_station_m=float(s[active[-1]]) if len(active) else None,
        start_to_first_obstacle_m=min(stations)-float(s[active[0]]) if stations and len(active) else None,
        return_clearance_min_m=float(np.min(clear[return_segment])) if obs and np.any(return_segment) else None,
        post_rear_clear_reapproach=bool(np.any(np.diff(clear[post])<-.01)) if obs and np.count_nonzero(post)>1 else None,
        returned_to_reference=bool(np.linalg.norm(q[-1]-reference[-1])<1e-8 and abs(angle(rf[-1],first[-1]))<.01),
        return_collision=bool(np.any(clear[return_segment]<=0)) if obs and np.any(return_segment) else False,
        sample_interval_m=float(np.max(np.diff(s))),continuous_collision_proof=False)


def evaluate(path,tracks,ego=(0.,0.,0.),provenance='UNKNOWN',verified_input=False,previous=None):
    # Independent geometry is allowed even for explicitly unverified observations;
    # no metadata, track, timestamp or approval is promoted for that experiment.
    previous=previous or {}
    result=dict(mode='SHADOW_ONLY',actuation_enabled=False,approved=False,road_approval='UNKNOWN',
        provenance=provenance,input_status='SYNTHETIC' if provenance=='SYNTHETIC' else 'VERIFIED_CARTESIAN_INPUT' if verified_input else 'UNKNOWN',
        force_at_ego=field_sample(ego[:2],tracks,ego),profiles={})
    reference,_,_=apf.reference(path)
    obs=apf.objects(tracks)
    result['initial_segment_safety_clearance_m']=apf.footprint_clearance(reference[:2],obs)
    result['force_at_ego_footprint_objective']=field_sample(ego[:2],tracks,ego,padding=apf.HALF_WIDTH_M)
    for name,fn in [('baseline',apf.generate),('footprint_search',apf.generate_diagnostic)]:
        r=fn(path,tracks,previous_side=previous.get(name),ego=ego[:2])
        for side,c in r['candidates'].items():c['audit']=audit_candidate(c,path,tracks)
        result['profiles'][name]=r
    return result
