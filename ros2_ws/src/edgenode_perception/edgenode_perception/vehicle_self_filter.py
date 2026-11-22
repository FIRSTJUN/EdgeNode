"""Unqualified body-box comparison only; no operational point removal.

Geometry membership does not identify the ray-hit object. The four unresolved
near cells are retained even in the diagnostic output. Original arrays are
never edited and this module is not connected to lane_occupancy_node.
"""
import numpy as np

PROTECTED = np.array([[8,-2,1],[8,-1,1],[8,0,1],[8,1,1]], dtype=np.int64)


def compare_body_filter(points_lidar, base_from_lidar, config, *, source_stamp_s,
                        transform_stamp_s, tf_status):
    if config.get('operational_enabled') is not False:
        raise ValueError('OPERATIONAL_SELF_FILTER_NOT_QUALIFIED')
    if config.get('preserve_unidentified_near_voxels') is not True:
        raise ValueError('UNIDENTIFIED_NEAR_RETURNS_MUST_BE_PRESERVED')
    if (tf_status != 'EXACT_STAMP' or not np.isfinite(source_stamp_s)
            or source_stamp_s <= 0 or source_stamp_s != transform_stamp_s):
        raise ValueError('EXACT_SOURCE_TIME_TRANSFORM_REQUIRED')
    p = np.asarray(points_lidar, dtype=float)
    tf = np.asarray(base_from_lidar, dtype=float)
    if (p.ndim != 2 or p.shape[1] != 3 or len(p)>1000000
            or tf.shape != (4,4) or not np.isfinite(tf).all()
            or not np.allclose(tf[3], [0,0,0,1], atol=1e-9, rtol=0)
            or not np.allclose(tf[:3,:3].T@tf[:3,:3], np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(tf[:3,:3]),1.)):
        raise ValueError('INVALID_POINTS_OR_RIGID_TRANSFORM')
    width = config['width_m']; center = config['lateral_center_m']
    x = np.asarray(config['longitudinal_bounds_m'], float)
    z = np.asarray(config['vertical_bounds_m'], float)
    if (type(width) not in (int,float) or type(center) not in (int,float)
            or not np.isfinite([width,center]).all() or width<=0
            or x.shape != (2,) or z.shape != (2,)
            or not np.isfinite(np.r_[x,z]).all() or x[0]>=x[1] or z[0]>=z[1]):
        raise ValueError('INVALID_3D_BODY_BOX')
    lower = np.array([x[0], center-width/2, z[0]])
    upper = np.array([x[1], center+width/2, z[1]])
    base = p@tf[:3,:3].T+tf[:3,3]
    # Invalid/no-range returns are retained, never labelled body reflections.
    valid = np.isfinite(p).all(axis=1) & np.isfinite(base).all(axis=1)
    valid &= np.linalg.norm(p,axis=1)>1e-6
    candidate = valid & np.all(base>=lower,axis=1) & np.all(base<=upper,axis=1)
    protected = np.zeros(len(p), dtype=bool)
    # Compare coordinates rather than casting arbitrary far/NaN points to int.
    for cell in PROTECTED:
        protected |= valid & np.all(base>=cell*.35,axis=1) & np.all(base<(cell+1)*.35,axis=1)
    removed = candidate & ~protected
    return dict(points_base=base, candidate_mask=candidate, removed_mask=removed,
        retained_mask=~removed, protected_mask=protected,
        box_lower_base_m=lower.tolist(), box_upper_base_m=upper.tolist(),
        input_count=len(p), candidate_count=int(candidate.sum()),
        diagnostic_removed_count=int(removed.sum()), retained_count=int((~removed).sum()),
        protected_return_count=int(protected.sum()), operational_removed_count=0,
        classification='BODY_REGION_CANDIDATE_NOT_CONFIRMED_SELF_REFLECTION',
        execution_status='EXECUTION_NOT_AUTHORIZED', safety_producer=False)
