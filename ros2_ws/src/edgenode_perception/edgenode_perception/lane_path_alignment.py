"""Read-only, evidence-gated road geometry and nearest path segment diagnostics."""
import numpy as np


def unknown(reason):
    return dict(status='UNKNOWN', reason=reason, actuation_enabled=False,
                transform_valid=False,measurement_stamp_ns=None,measurement_stamp_s=None,
                lane_center_base_m=[],lane_center_ground_plane_m=[],
                lane_center_map_m=[], nearest_path_map_m=[], lateral_offset_m=[],
                heading_difference_rad=[], error_estimate_m=None,
                confidence_is_probability=False, semantic_verified=False)


def metric_center(report, projector):
    """Recompute from pixels with the loaded verified artifact, never raw center x."""
    ref=report.get('lane_reference', {})
    if (report.get('bev_status')!='VALID' or not report.get('calibration_verified') or
            projector.calibration is None or
            report.get('bev', {}).get('calibration_sha256')!=projector.fingerprint):
        raise ValueError('NO_MATCHING_VERIFIED_CALIBRATION')
    size=report['image_size']; frame=report['image_frame_id']
    roi=report['roi_diagnostics']['polygon_px']
    if ref.get('state')=='INFERRED_PAIR':
        points, valid=projector.image_to_ground(ref['inferred_centerline_px'],size,frame,roi)
        if not np.all(valid):raise ValueError('INVALID_CENTER_SUPPORT')
        return points
    if ref.get('state')!='OBSERVED_PAIR':raise ValueError('NO_SUPPORTED_CENTER')
    if not all(any(c['side']==s and c['status']=='ELIGIBLE' for c in ref.get('reference_candidates',[])) for s in ('left','right')):
        raise ValueError('INSUFFICIENT_MULTICUE_PAIR')
    curves=[]
    for side in ('left','right'):
        b=report[side]
        if not b.get('observed') or b.get('observation_age_frames',0)!=0:
            raise ValueError('NOT_CURRENT_OBSERVATION')
        xyz, valid=projector.image_to_ground(b['points_px'],size,frame,roi)
        if not np.all(valid) or len(xyz)<6:raise ValueError('INVALID_BOUNDARY_SUPPORT')
        p=(xyz-projector.origin)@np.column_stack((projector.forward,projector.left))
        delta=np.diff(p[:,0])
        if not (np.all(delta>0) or np.all(delta<0)):raise ValueError('NONMONOTONIC_SUPPORT')
        curves.append(p[np.argsort(p[:,0])])
    left,right=curves; lo=max(left[0,0],right[0,0]); hi=min(left[-1,0],right[-1,0])
    if hi-lo<.3:raise ValueError('SHORT_COMMON_SUPPORT')
    s=np.linspace(lo,hi,25)
    yl=np.interp(s,left[:,0],left[:,1]); yr=np.interp(s,right[:,0],right[:,1])
    if np.any(yl<=yr):raise ValueError('CROSSED_BOUNDARIES')
    return projector.origin+s[:,None]*projector.forward+((yl+yr)/2)[:,None]*projector.left


def align(center_base, path_map, transform):
    """Positive offset is left of directed path; yaw difference wraps to [-pi,pi]."""
    p=np.asarray(center_base,float); path=np.asarray(path_map,float); t=np.asarray(transform,float)
    if p.ndim!=2 or p.shape[1]!=3 or len(p)<3 or path.ndim!=2 or path.shape[1]!=3 or len(path)<2:
        raise ValueError('INSUFFICIENT_GEOMETRY')
    if t.shape!=(4,4) or not all(np.all(np.isfinite(x)) for x in (p,path,t)):
        raise ValueError('NONFINITE_GEOMETRY')
    if not (np.allclose(t[3],[0,0,0,1]) and np.allclose(t[:3,:3].T@t[:3,:3],np.eye(3),atol=1e-6) and np.isclose(np.linalg.det(t[:3,:3]),1)):
        raise ValueError('INVALID_RIGID_TRANSFORM')
    base=p.copy();p=p@t[:3,:3].T+t[:3,3]
    a=path[:-1]; d=np.diff(path,axis=0); lengths=np.sum(d[:,:2]**2,axis=1)
    keep=lengths>1e-10
    if not np.any(keep):raise ValueError('DEGENERATE_PATH')
    indices=np.flatnonzero(keep); a=a[keep]; d=d[keep]; lengths=lengths[keep]
    u=np.clip(np.sum((p[:,None,:2]-a[None,:,:2])*d[None,:,:2],axis=2)/lengths,0,1)
    q=a[None,:,:]+u[:,:,None]*d[None,:,:]
    idx=np.argmin(np.sum((p[:,None,:2]-q[:,:,:2])**2,axis=2),axis=1)
    nearest=q[np.arange(len(p)),idx]; tangent=d[idx,:2]/np.sqrt(lengths[idx,None])
    delta=p[:,:2]-nearest[:,:2]
    offset=tangent[:,0]*delta[:,1]-tangent[:,1]*delta[:,0]
    lane=np.gradient(p[:,:2],axis=0)
    if np.any(np.linalg.norm(lane,axis=1)<1e-6):raise ValueError('DEGENERATE_CENTER')
    angle=np.arctan2(lane[:,1],lane[:,0])-np.arctan2(tangent[:,1],tangent[:,0])
    result=unknown('GEOMETRIC_DIAGNOSTIC_ONLY')
    result.update(status='VALID',transform_valid=True,lane_center_base_m=base.tolist(),
                  lane_center_map_m=p.tolist(),nearest_path_map_m=nearest.tolist(),
                  path_segment_index=indices[idx].tolist(),path_segment_fraction=u[np.arange(len(p)),idx].tolist(),
                  lateral_offset_m=offset.tolist(),heading_difference_rad=np.arctan2(np.sin(angle),np.cos(angle)).tolist(),
                  nearest_distance_xy_m=np.linalg.norm(delta,axis=1).tolist(),
                  error_estimate_reason='NO_VALIDATED_CALIBRATION_TF_PATH_ERROR_BUDGET',
                  assumptions=['LOCAL_PLANAR_ROAD','DIRECTED_MAP_PATH','NEAREST_XY_SEGMENT'],
                  association_verified=False)
    return result
