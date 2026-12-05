"""Source-time track adaptation and covariance-aware timed collision checks."""
from functools import lru_cache
import math
import numpy as np
from shapely.geometry import Point,Polygon
from edgenode_planning.avoidance_geometry import swept_body as original_swept_body,convex_hull as original_convex_hull
from edgenode_planning.native_obstacle_geometry import distance
from edgenode_planning.lane_geometry import PolylineIndex,sample
from .fixed_path_work import polyline_index

def convex_hull(points):return original_convex_hull(points,native=True)
@lru_cache(maxsize=8192)
def _cached_swept_body(body,first,second):
    """Reuse only an exact immutable path/body sweep.

    D's committed maneuver is immutable, so most whole path segments recur in
    every 0.1 s timed-traffic assessment.  The two moving interval endpoints
    remain distinct cache keys; no pose quantization or cross-input geometry
    substitution is allowed.
    """
    return original_swept_body(body,first,second,native=True)
def swept_body(body,first,second):
    return _cached_swept_body(body,tuple(first),tuple(second))
def polygon_distance(first,second):return max(0.,distance(first,second)-1e-9)

def rectangle(center,yaw,length,width):
    f=np.array((math.cos(yaw),math.sin(yaw)));l=np.array((-f[1],f[0]));c=np.asarray(center)
    return tuple(tuple(c+a*f+b*l) for a,b in ((-length/2,-width/2),(length/2,-width/2),(length/2,width/2),(-length/2,width/2)))

def projected_piece(track,seconds,source_age,acceleration_std,lateral_std=.15):
    from .physical_state_forecast import PHYSICAL_BASES,SOURCE_CLOCK,TRACK_KEY,projected_piece as physical_piece
    basis=track.get(TRACK_KEY,SOURCE_CLOCK)
    if basis in PHYSICAL_BASES:
        return physical_piece(track,seconds,source_age,acceleration_std,lateral_std)
    if basis!=SOURCE_CLOCK:raise ValueError('Unsupported D prediction time basis')
    return _source_clock_projected_piece(track,seconds,source_age,acceleration_std,lateral_std)

def _source_clock_projected_piece(track,seconds,source_age,acceleration_std,lateral_std=.15):
    yaw=track['heading_rad'];forward=np.array((math.cos(yaw),math.sin(yaw)));left=np.array((-forward[1],forward[0]))
    if 'd_source_motion' in track:
        from .reported_time import projected_moments
        center,covariance=projected_moments(track,seconds,source_age,acceleration_std,lateral_std)
    else:
        t=seconds+source_age;v=np.asarray(track['velocity_xy_mps']);center=np.asarray(track['center_xy'])+t*v
        H=np.array(((1.,0.,t,0.),(0.,1.,0.,t)));G=np.eye(2)*t*t/2
        lateral_std=lateral_std if track.get('road_motion_conditioned',False) else acceleration_std
        process=acceleration_std**2*np.outer(forward,forward)+lateral_std**2*np.outer(left,left)
        covariance=H@np.asarray(track['covariance'])@H.T+G@process@G.T
    along=2*math.sqrt(max(0.,float(forward@covariance@forward)))+.1
    across=2*math.sqrt(max(0.,float(left@covariance@left)))+.1
    padding=[a*forward+b*left for a,b in ((-along,-across),(along,-across),(along,across),(-along,across))]
    shape=rectangle(center,yaw,track['vehicle_length_model_m'],track['vehicle_width_model_m'])
    return convex_hull([tuple(np.asarray(p)+offset) for p in shape for offset in padding])

def _stale_track_outside_reachable_sweep(track,ego_envelope,*,now_ns,
        source_ns,horizon_s,margin_m,maximum_speed_kmh):
    """Prove that one retained stale track cannot reach this timed sweep.

    No stale prediction is treated as current free-space evidence.  Starting
    from the filter centre at ``source_ns``, the bound pays for its exact
    constant-velocity translation since the last observation, then separately
    pays the configured physical speed bound from that observation through now
    and the complete maneuver horizon.  Direction is unrestricted.  Missing
    provenance, covariance or a measured speed above the configured physical
    bound therefore remains fail-closed.
    """
    if (isinstance(maximum_speed_kmh,bool) or
            not isinstance(maximum_speed_kmh,(int,float)) or
            not math.isfinite(maximum_speed_kmh) or maximum_speed_kmh<=0.):
        return dict(proven=False,reason='D_STALE_TRACK_SPEED_BOUND_INVALID')
    observed=track.get('observed_ns')
    if (type(observed)is not int or track.get('state_source_ns')!=source_ns or
            track.get('missed') is not True or track.get('motion')!='MOVING' or
            track.get('road_motion_conditioned') is not True or
            track.get('velocity_valid') is not True):
        return dict(proven=False,reason='D_STALE_TRACK_PROVENANCE_UNAVAILABLE')
    track_age=(now_ns-observed)/1e9
    source_prediction_age=(source_ns-observed)/1e9
    if (not math.isfinite(track_age) or not math.isfinite(source_prediction_age)
            or track_age<=.6 or not 0.<=source_prediction_age<=track_age+.05):
        return dict(proven=False,reason='D_STALE_TRACK_TIME_BOUNDS_INVALID')
    try:
        center=np.asarray(track['center_xy'],dtype=float)
        velocity=np.asarray(track['velocity_xy_mps'],dtype=float)
        covariance=np.asarray(track['covariance'],dtype=float)
        yaw=float(track['heading_rad'])
        length=float(track['vehicle_length_model_m'])
        width=float(track['vehicle_width_model_m'])
    except (KeyError,TypeError,ValueError):
        return dict(proven=False,reason='D_STALE_TRACK_GEOMETRY_UNAVAILABLE')
    if (center.shape!=(2,) or velocity.shape!=(2,) or
            covariance.shape!=(4,4) or not np.isfinite(center).all() or
            not np.isfinite(velocity).all() or not np.isfinite(covariance).all()
            or not all(math.isfinite(v) for v in (yaw,length,width)) or
            length<=0. or width<=0.):
        return dict(proven=False,reason='D_STALE_TRACK_GEOMETRY_INVALID')
    speed_bound=maximum_speed_kmh/3.6
    measured_speed=float(np.linalg.norm(velocity))
    if measured_speed>speed_bound+1e-6:
        return dict(proven=False,reason='D_STALE_TRACK_SPEED_BOUND_EXCEEDED',
            measured_speed_mps=measured_speed,speed_bound_mps=speed_bound)
    position_covariance=(covariance[:2,:2]+covariance[:2,:2].T)/2.
    eigenvalues=np.linalg.eigvalsh(position_covariance)
    if not np.isfinite(eigenvalues).all() or eigenvalues[0]<-1e-9:
        return dict(proven=False,reason='D_STALE_TRACK_COVARIANCE_INVALID')
    position_uncertainty=2.*math.sqrt(max(0.,float(eigenvalues[-1])))
    centre_clearance=Polygon(ego_envelope).distance(Point(center))
    body_radius=math.hypot(length/2.,width/2.)
    # A missed Track state is propagated to ``state_source_ns`` with its
    # unchanged filter velocity.  Its centre translation is therefore the
    # measured speed times ``source_prediction_age``; charging the physical
    # maximum for this bookkeeping translation a second time would duplicate
    # the already unrestricted physical reach from ``observed_ns``.  The
    # latter remains the hard speed bound for the entire age plus horizon.
    filter_translation=measured_speed*source_prediction_age
    physical_reach=speed_bound*(track_age+horizon_s)
    reachable_radius=(filter_translation+physical_reach+body_radius+
        position_uncertainty+margin_m)
    return dict(proven=centre_clearance>reachable_radius,
        reason=('D_STALE_TRACK_OUTSIDE_PHYSICAL_REACH' if
            centre_clearance>reachable_radius else
            'D_STALE_TRACK_CAN_REACH_TIMED_SWEEP'),track=track.get('id'),
        observed_age_s=track_age,source_prediction_age_s=source_prediction_age,
        horizon_s=horizon_s,maximum_speed_kmh=maximum_speed_kmh,
        measured_speed_mps=measured_speed,
        filter_translation_m=filter_translation,
        unrestricted_physical_reach_m=physical_reach,
        centre_clearance_m=float(centre_clearance),
        body_radius_m=body_radius,position_uncertainty_m=position_uncertainty,
        required_clearance_m=reachable_radius,
        stale_prediction_used_as_free_space=False,
        source_freshness_limit_unchanged_s=.6)


def assess(points,pose,speed_kmh,tracks,body,*,now_ns,source_ns,acceleration_std=1.5,horizon_s=2.,margin_m=.25,minimum_speed_kmh=None,maximum_stale_track_speed_kmh=None,protected_track_ids=()):
    from .physical_state_forecast import PHYSICAL_BASES,TRACK_KEY,PreparedProjection
    age=(now_ns-source_ns)/1e9
    if not -.05<=age<=.6:return dict(ready=False,reason='D_TRAFFIC_SOURCE_STALE')
    index=polyline_index(points);station=max(0.,index.project(pose[:2]));speed=speed_kmh/3.6
    lower=speed if minimum_speed_kmh is None else minimum_speed_kmh/3.6
    if not 0<=lower<=speed:return dict(ready=False,reason='D_INVALID_EGO_SPEED_ENVELOPE')
    horizon_s=max(horizon_s,.3+speed/(2*4.)+.6)
    if index.lengths[-1]-station<speed*horizon_s+1:return dict(ready=False,reason='D_SHORT_TIMED_PATH')
    ego_slices=[];last_t=0.
    for t in np.arange(0.,horizon_s+.05,.1):
        # Include all intermediate progress values, not just the two speed
        # endpoints. The same hull encloses the preceding temporal interval.
        lo=station+lower*last_t;hi=station+speed*t;stations=[lo]
        stations.extend(s for s in index.lengths if lo<s<hi);stations.append(hi)
        first,tangent=sample(points,lo,index.lengths)
        prior=pose if last_t==0. else (*first[:2],math.atan2(tangent[1],tangent[0]));pieces=[]
        for s in stations:
            point,tangent=sample(points,s,index.lengths);current=(*point[:2],math.atan2(tangent[1],tangent[0]))
            pieces.extend(swept_body(body,prior,current));prior=current
        ego_slices.append((float(t),convex_hull(pieces)))
        last_t=float(t)
    ego_envelope=convex_hull([point for _,ego in ego_slices for point in ego])
    fresh_tracks=[];stale_proofs=[]
    for track in tracks:
        track_age=(now_ns-track['observed_ns'])/1e9
        if track_age<=.6:
            fresh_tracks.append(track);continue
        if track.get('id') in protected_track_ids:
            proof=dict(proven=False,reason='D_STALE_TRACK_PROTECTED',
                track=track.get('id'))
        else:
            proof=_stale_track_outside_reachable_sweep(track,ego_envelope,
                now_ns=now_ns,source_ns=source_ns,horizon_s=horizon_s,
                margin_m=margin_m,
                maximum_speed_kmh=maximum_stale_track_speed_kmh)
        if not proof['proven']:
            return dict(ready=False,reason='D_TRAFFIC_TRACK_STALE',
                track=track.get('id'),stale_track_reachability=proof)
        stale_proofs.append(proof)
    previous={};minimum=math.inf;projections={}
    for t,ego in ego_slices:
        for track in fresh_tracks:
            if track.get(TRACK_KEY) in PHYSICAL_BASES:
                key=id(track)
                if key not in projections:projections[key]=PreparedProjection(track,max(0.,age),acceleration_std)
                shape=projections[key].at(float(t))
            else:shape=projected_piece(track,float(t),max(0.,age),acceleration_std)
            before=previous.get(track['id'],shape);gap=polygon_distance(ego,convex_hull(list(before)+list(shape)));minimum=min(minimum,gap)
            if gap<=margin_m:return dict(ready=False,reason='D_PREDICTED_TRAFFIC_CONFLICT',track=track['id'],time_s=float(t),gap_m=gap,horizon_s=horizon_s)
            previous[track['id']]=shape
    result=dict(ready=True,reason='D_TIMED_WINDOW_CLEAR',minimum_gap_m=None if not math.isfinite(minimum) else minimum,horizon_s=horizon_s,source_age_s=age,ego_speed_envelope_kmh=[lower*3.6,speed*3.6])
    if stale_proofs:result['stale_track_reachability_proofs']=stale_proofs
    return result
