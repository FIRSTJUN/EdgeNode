"""Read-only raw-return/frame/ray diagnostics. No occupancy filter integration."""
import math
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial import ConvexHull, QhullError

RISK_CELLS=((8,0,1),(8,-1,1),(8,-2,1),(8,1,1))


def saved_collider_membership(points, vertices, offsets, parts, offset=(0.,0.,0.)):
    """Conditional saved convex parts, not runtime PhysX collider identity.

    Never equate a global mesh AABB or convex hull of the *whole vehicle* with
    the union of enabled non-trigger part colliders. Nonconvex parts are not
    silently filled in. This diagnostic cannot authorize a self-filter.
    """
    p=np.asarray(points,float);v=np.asarray(vertices,float);o=np.asarray(offsets)
    shift=np.asarray(offset,float)
    if (p.ndim!=2 or p.shape[1]!=3 or v.ndim!=2 or v.shape[1]!=3
            or o.ndim!=1 or o.dtype.kind not in 'iu' or len(o)!=len(parts)+1
            or o[0]!=0 or o[-1]!=len(v) or np.any(np.diff(o)<=0)
            or shift.shape!=(3,) or not all(np.isfinite(a).all() for a in (p,v,shift))):
        raise ValueError('INVALID_SAVED_COLLIDER_INPUT')
    inside=np.zeros(len(p),bool);memberships=[];unprocessed=[]
    for i,part in enumerate(parts):
        if part.get('saved_enabled') is not True or part.get('trigger') is not False:
            continue
        if part.get('saved_convex') is not True:
            unprocessed.append(part['name']);continue
        try:hull=ConvexHull(v[o[i]:o[i+1]]+shift)
        except QhullError:
            unprocessed.append(part['name']);continue
        mask=np.all(p@hull.equations[:,:3].T+hull.equations[:,3]<=1e-9,axis=1)
        inside|=mask
        if mask.any():memberships.append(dict(part=part['name'],point_indices=np.flatnonzero(mask).tolist()))
    return dict(scope='CONDITIONAL_SAVED_PART_COLLIDERS_NOT_RUNTIME',
        points=len(p),inside_saved_convex_union=int(inside.sum()),
        outside_saved_convex_union=int((~inside).sum()),memberships=memberships,
        unprocessed_parts=unprocessed,runtime_verified=False,
        self_reflection_confirmed=False,filter_change_allowed=False)


def transform_points(points,matrix):
    p=np.asarray(points,float).reshape(-1,3);m=np.asarray(matrix,float)
    if m.shape!=(4,4) or not np.isfinite(m).all() or not np.allclose(m[3],[0,0,0,1]) or not np.isfinite(p).all():
        raise ValueError('INVALID_POINTS_OR_TRANSFORM')
    return p@m[:3,:3].T+m[:3,3]


def voxel_corners(cell,size=.35):
    if not np.isfinite(size) or size<=0:raise ValueError('INVALID_VOXEL_SIZE')
    c=np.asarray(cell)
    if c.shape!=(3,) or c.dtype.kind not in 'iu':raise ValueError('INTEGER_CELL_REQUIRED')
    return (c+np.array([[i,j,k] for i in (0,1) for j in (0,1) for k in (0,1)]))*size


def rays(points,origin):
    p=np.asarray(points,float).reshape(-1,3);o=np.asarray(origin,float)
    if o.shape!=(3,) or not np.isfinite(o).all() or not np.isfinite(p).all():raise ValueError('INVALID_RAY_INPUT')
    delta=p-o;distance=np.linalg.norm(delta,axis=1)
    if np.any(distance<=1e-9):raise ValueError('ZERO_RANGE_RETURN')
    return dict(direction=delta/distance[:,None],range_m=distance,
        azimuth_rad=np.arctan2(delta[:,1],delta[:,0]),
        elevation_rad=np.arctan2(delta[:,2],np.linalg.norm(delta[:,:2],axis=1)))


def first_mesh_hit(origin,directions,triangles,*,target_ranges=None):
    """Double-sided Moller-Trumbore first positive hit, not runtime ray-hit ID."""
    o=np.asarray(origin,float);d=np.asarray(directions,float).reshape(-1,3)
    tri=np.asarray(triangles,float).reshape(-1,3,3)
    if not np.isfinite(tri).all() or not np.isfinite(d).all() or not np.isfinite(o).all():raise ValueError('INVALID_MESH_RAYS')
    if o.shape!=(3,) or np.any(abs(np.linalg.norm(d,axis=1)-1)>1e-6):raise ValueError('UNIT_RAYS_REQUIRED')
    a=tri[:,0];e1=tri[:,1]-a;e2=tri[:,2]-a;offset=o-a
    hit=np.full(len(d),np.nan);indices=np.full(len(d),-1,dtype=int)
    near=np.full(len(d),np.nan);near_indices=np.full(len(d),-1,dtype=int)
    if target_ranges is not None:
        target_ranges=np.asarray(target_ranges,float)
        if target_ranges.shape!=(len(d),) or not np.isfinite(target_ranges).all() or np.any(target_ranges<=0):
            raise ValueError('INVALID_TARGET_RANGES')
    for k,direction in enumerate(d):
        h=np.cross(direction,e2);det=np.einsum('ij,ij->i',e1,h)
        valid=np.abs(det)>1e-10
        inv=np.zeros(len(tri));inv[valid]=1/det[valid]
        u=np.einsum('ij,ij->i',offset,h)*inv
        q=np.cross(offset,e1);v=(q@direction)*inv;t=np.einsum('ij,ij->i',e2,q)*inv
        valid &= (u>=-1e-9)&(v>=-1e-9)&(u+v<=1+1e-9)&(t>1e-7)
        if valid.any():
            candidates=np.flatnonzero(valid);index=candidates[np.argmin(t[candidates])]
            hit[k]=t[index];indices[k]=index
            if target_ranges is not None:
                other=candidates[np.argmin(abs(t[candidates]-target_ranges[k]))]
                near[k]=t[other];near_indices[k]=other
    return (hit,indices,near,near_indices) if target_ranges is not None else (hit,indices)


def hypothesis_regions(after_base,map_from_before,map_from_after,padding_m=.08,size=.35):
    """Union of body-fixed and map-fixed predictions; never lose moved cell IDs."""
    p=np.asarray(after_base,float).reshape(-1,3)
    if not np.isfinite(padding_m) or padding_m<0:raise ValueError('INVALID_ROI_PADDING')
    lower=np.min([np.asarray(c)*size for c in RISK_CELLS],axis=0)-padding_m
    upper=np.max([(np.asarray(c)+1)*size for c in RISK_CELLS],axis=0)+padding_m
    body=np.all((p>=lower)&(p<=upper),axis=1)
    before_coordinates=transform_points(transform_points(p,map_from_after),np.linalg.inv(map_from_before))
    fixed=np.all((before_coordinates>=lower)&(before_coordinates<=upper),axis=1)
    return body|fixed,body,fixed


def symmetric_residual(a,b):
    a=np.asarray(a,float).reshape(-1,3);b=np.asarray(b,float).reshape(-1,3)
    if not len(a) or not len(b) or not np.isfinite(a).all() or not np.isfinite(b).all():return None
    distance=np.r_[cKDTree(b).query(a)[0],cKDTree(a).query(b)[0]]
    return dict(median_m=float(np.median(distance)),p90_m=float(np.percentile(distance,90)),
                maximum_m=float(distance.max()),association='SYMMETRIC_NEAREST_NEIGHBOR_NOT_OBJECT_IDENTITY')


def compare_hypotheses(before,after,map_from_before,map_from_after,*,minimum_excitation_m=.20,
                       residual_trial_m=.08,minimum_points=10,full_payload_unchanged=False):
    """Describe pattern consistency only, even after sufficient measured Ego motion."""
    if not all(np.isfinite(v) and v>0 for v in (minimum_excitation_m,residual_trial_m)):
        raise ValueError('EXPLICIT_POSITIVE_TRIAL_THRESHOLDS_REQUIRED')
    if type(minimum_points) is not int or minimum_points<1:raise ValueError('INVALID_POINT_SUPPORT_TRIAL')
    a=np.asarray(before,float).reshape(-1,3);b=np.asarray(after,float).reshape(-1,3)
    ma=transform_points(a,map_from_before);mb=transform_points(b,map_from_after)
    prediction=transform_points(a,map_from_after)
    excitation=float(np.median(np.linalg.norm(prediction-ma,axis=1))) if len(a) else 0.
    result=dict(status='UNKNOWN',pattern_support='UNKNOWN',ego_patch_excitation_m=excitation,
        ego_translation_m=float(np.linalg.norm(np.asarray(map_from_after)[:3,3]-np.asarray(map_from_before)[:3,3])),
        before_points=len(a),after_points=len(b),whole_scan_payload_unchanged=bool(full_payload_unchanged),base_residual=symmetric_residual(a,b),map_residual=symmetric_residual(ma,mb),
        minimum_excitation_trial_m=minimum_excitation_m,residual_trial_m=residual_trial_m,
        object_identity='UNKNOWN',self_reflection_confirmed=False,filter_change_allowed=False,
        stop_required=True,execution_status='EXECUTION_NOT_AUTHORIZED')
    if len(a)<minimum_points or len(b)<minimum_points:result['reason']='INSUFFICIENT_RETURN_SUPPORT';return result
    if excitation<minimum_excitation_m:result['reason']='INSUFFICIENT_ACTUAL_EGO_MOTION';return result
    if full_payload_unchanged:
        result['reason']='WHOLE_SCAN_UNCHANGED_AFTER_MOTION_SENSOR_REFRESH_UNVERIFIED';return result
    body=result['base_residual']['p90_m'];fixed=result['map_residual']['p90_m']
    if body<=residual_trial_m and fixed>2*residual_trial_m:result['pattern_support']='BODY_FIXED_PATTERN_CANDIDATE'
    elif fixed<=residual_trial_m and body>2*residual_trial_m:result['pattern_support']='MAP_FIXED_PATTERN_CANDIDATE'
    else:result['pattern_support']='AMBIGUOUS_SAMPLING_OCCLUSION_OR_MIXED_RETURNS'
    result['reason']='PATTERN_ONLY_UNQUALIFIED_NOISE_POSE_AND_IDENTITY'
    return result
