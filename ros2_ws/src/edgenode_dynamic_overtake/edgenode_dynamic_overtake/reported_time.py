"""Experimental D view: source-time tracks in reported Ego velocity units.

Original C/source fields are retained in the input. This is a derived view,
never a timestamp update. Forecasts preserve the original current/source-age
uncertainty and add measured conversion uncertainty. Acceleration margins keep
their configured values; no Gaussian clipping or obstacle removal is used.
"""
import math
import numpy as np
from .kinematic_time import BASIS


def reported_time_view(value):
    evidence=value.get('kinematic_time')
    if (not value.get('ready') or not isinstance(evidence,dict) or
            evidence.get('basis')!=BASIS or
            evidence.get('last_source_ns')!=value.get('source_stamp_ns')):
        return None
    rate=evidence.get('rate');std=evidence.get('rate_std')
    if (not isinstance(rate,(float,int))or not isinstance(std,(float,int))or
            not math.isfinite(rate)or not math.isfinite(std)or
            not .2<=rate<=2. or not 0.<=std<=.15):
        return None
    tracks=[]
    for raw in value.get('tracks',[]):
        velocity=np.asarray(raw['velocity_xy_mps'],dtype=float)
        covariance=np.asarray(raw['covariance'],dtype=float)
        if (velocity.shape!=(2,)or covariance.shape!=(4,4)or
                not np.isfinite(velocity).all()or not np.isfinite(covariance).all()):
            return None
        transform=np.diag([1.,1.,1./rate,1./rate])
        converted=transform@covariance@transform.T
        sensitivity=np.array([0.,0.,-velocity[0]/rate**2,-velocity[1]/rate**2])
        converted+=std**2*np.outer(sensitivity,sensitivity)
        track=dict(raw,velocity_xy_mps=(velocity/rate).tolist(),covariance=converted.tolist(),
                   d_source_motion=dict(velocity_xy_mps=raw['velocity_xy_mps'],
                                        covariance=raw['covariance'],rate=rate,
                                        rate_std=std,basis=BASIS),
                   d_velocity_basis='EGO_REPORTED_SPEED_TIME_UNITS')
        sigma=raw.get('motion_sigma_mps')
        if isinstance(sigma,(float,int))and math.isfinite(sigma):
            track['motion_sigma_mps']=math.hypot(sigma/rate,float(np.linalg.norm(velocity))*std/rate**2)
        track['speed_mps']=float(np.linalg.norm(velocity)/rate)
        ego=value.get('ego_source_pose');ego_speed=evidence.get('reported_ego_speed_mps_at_source')
        if ego is not None and isinstance(ego_speed,(float,int))and math.isfinite(ego_speed):
            pose,_source_speed=ego
            forward=np.array((math.cos(pose[2]),math.sin(pose[2])))
            left=np.array((-forward[1],forward[0]));relative=velocity/rate-ego_speed*forward
            track.update(relative_velocity_xy_mps=relative.tolist(),
                         relative_forward_mps=float(relative@forward),
                         relative_left_mps=float(relative@left))
        tracks.append(track)
    return dict(value,tracks=tracks,d_motion_time_basis=BASIS,
                original_source_stamps_unchanged=True)


def projected_moments(track,seconds,source_age,acceleration_std,lateral_std):
    """Reported-time future, original source-time past; fully correlated Q.

    At seconds=0, mean/uncertainty exactly match the existing source-age
    projection. At rate=1,std=0 all times match the original model. Rate
    uncertainty inflates velocity and future displacement; the past motion
    v_source*source_age is independent of the unit conversion.
    """
    original=track['d_source_motion'];rate=original['rate'];std=original['rate_std']
    velocity=np.asarray(original['velocity_xy_mps']);t=seconds;age=source_age
    center=np.asarray(track['center_xy'])+velocity*(age+t/rate)
    H=np.array(((1.,0.,age+t/rate,0.),(0.,1.,0.,age+t/rate)))
    yaw=track['heading_rad'];forward=np.array((math.cos(yaw),math.sin(yaw)))
    left=np.array((-forward[1],forward[0]))
    lateral=lateral_std if track.get('road_motion_conditioned',False)else acceleration_std
    process=acceleration_std**2*np.outer(forward,forward)+lateral**2*np.outer(left,left)
    lower_rate=max(.2,rate-2*std)
    coefficient=age**2/2+age*t/lower_rate+t**2/2
    covariance=H@np.asarray(original['covariance'])@H.T+coefficient**2*process
    covariance+=std**2*t**2/rate**4*np.outer(velocity,velocity)
    # Retain at least the old POSITION uncertainty in every direction. The
    # original covariance remains in source units in the raw snapshot; this
    # geometric floor prevents time conversion from narrowing its old ellipse.
    elapsed=age+t
    legacy_H=np.array(((1.,0.,elapsed,0.),(0.,1.,0.,elapsed)))
    legacy=legacy_H@np.asarray(original['covariance'])@legacy_H.T+(elapsed**2/2)**2*process
    deficit=float(np.linalg.eigvalsh(legacy-covariance).max())
    if deficit>0:covariance+=np.eye(2)*deficit
    return center,covariance
