"""Observed global-route windows for offline SHADOW geometry, never extrapolation."""
import hashlib,json,math
import numpy as np


def _path(message):
    if not isinstance(message,dict) or message.get('frame_id')!='map':raise ValueError('PATH_FRAME_NOT_MAP')
    p=np.asarray(message.get('points'),float)
    if p.ndim!=2 or p.shape[1]!=2 or len(p)<2 or not np.isfinite(p).all():raise ValueError('INVALID_OBSERVED_PATH')
    lengths=np.linalg.norm(np.diff(p,axis=0),axis=1)
    if np.any(lengths<=1e-6):raise ValueError('DUPLICATE_PATH_POINTS')
    return p,np.r_[0.,np.cumsum(lengths)]


def observed_route_window(local_message,global_message,ego,length):
    """Interpolate inside a received route only; retain original path separately."""
    if length not in (30,40,50):raise ValueError('UNSUPPORTED_EXPERIMENT_LENGTH')
    local,local_s=_path(local_message);p,s=_path(global_message);e=np.asarray(ego,float)
    if e.shape!=(3,) or not np.isfinite(e).all():raise ValueError('INVALID_EGO')
    v=np.diff(p,axis=0);seg=np.diff(s);u=np.clip(np.sum((e[:2]-p[:-1])*v,axis=1)/seg**2,0,1);proj=p[:-1]+v*u[:,None];d=np.linalg.norm(proj-e[:2],axis=1)
    yaw=np.arctan2(v[:,1],v[:,0]);angle=np.abs(np.arctan2(np.sin(yaw-e[2]),np.cos(yaw-e[2])));good=np.where((d<=.35)&(angle<=math.radians(10)))[0]
    if not len(good):raise ValueError('EGO_ROUTE_POSITION_OR_HEADING_MISMATCH')
    index=int(good[np.argmin(d[good])]);start=float(s[index]+u[index]*seg[index]);near=good[d[good]<=d[index]+.05];stations=s[near]+u[near]*seg[near]
    if np.ptp(stations)>5:raise ValueError('AMBIGUOUS_ROUTE_BRANCH')
    # Compare each observed local sample to forward global route at local station.
    if np.linalg.norm(local[0]-proj[index])>.35:raise ValueError('LOCAL_GLOBAL_START_MISMATCH')
    probe=np.linspace(0,min(local_s[-1],s[-1]-start),math.ceil(min(local_s[-1],s[-1]-start)/.25)+1)
    if probe[-1]<min(10.,local_s[-1]):raise ValueError('INSUFFICIENT_ROUTE_OVERLAP')
    lp=np.c_[np.interp(probe,local_s,local[:,0]),np.interp(probe,local_s,local[:,1])]
    gp=np.c_[np.interp(start+probe,s,p[:,0]),np.interp(start+probe,s,p[:,1])]
    error=float(np.max(np.linalg.norm(lp-gp,axis=1)))
    if error>.3:raise ValueError('LOCAL_GLOBAL_ROUTE_MISMATCH')
    remaining=float(s[-1]-start)
    if remaining+1e-8<length:raise ValueError('INSUFFICIENT_OBSERVED_GLOBAL_ROUTE_LENGTH')
    target=np.linspace(start,start+length,math.ceil(length/.25)+1)
    points=np.c_[np.interp(target,s,p[:,0]),np.interp(target,s,p[:,1])]
    return dict(points=points.tolist(),frame_id='map',requested_length_m=length,available_global_length_m=remaining,global_start_station_m=start,local_length_m=float(local_s[-1]),alignment_max_error_m=error,source='RECEIVED_GLOBAL_PATH',route_hash=hashlib.sha256(json.dumps(global_message['points']).encode()).hexdigest(),original_local_path_modified=False,extrapolated=False,road_approval='UNKNOWN',return_target='OBSERVED_SAME_ROUTE_CONTINUATION')
