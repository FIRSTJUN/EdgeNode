"""Synthetic frame/ray/motion evidence only; no actual Ego movement tests."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from edgenode_perception.near_return_diagnostics import (
    transform_points,voxel_corners,rays,first_mesh_hit,hypothesis_regions,compare_hypotheses)


def patch():
    return np.random.default_rng(7).normal([3.,0.,.65],[.02,.02,.005],size=(40,3))


def test_full_3d_transform_cube_center_and_inverse():
    m=np.eye(4);m[:3,:3]=Rotation.from_euler('xyz',[2,5,60],degrees=True).as_matrix();m[:3,3]=[100,1256,-.3]
    corners=voxel_corners([8,-1,1]);p=transform_points(corners,m)
    assert np.allclose(p.mean(0),transform_points([[2.975,-.175,.525]],m)[0])
    assert np.allclose(transform_points(p,np.linalg.inv(m)),corners)
    with pytest.raises(ValueError):voxel_corners([8.,0.,1.])


def test_ray_uses_sensor_origin_and_reconstructs_every_return():
    p=patch();o=np.array([1.19,0,1.11]);r=rays(p,o)
    assert np.allclose(o+r['direction']*r['range_m'][:,None],p)
    assert np.all(r['elevation_rad']<0)
    assert np.allclose(np.linalg.norm(r['direction'],axis=1),1)
    with pytest.raises(ValueError):rays([o],o)


def test_first_mesh_hit_does_not_skip_a_surface_to_fit_target_echo():
    tri=np.array([[[1,-1,-1],[1,1,-1],[1,0,1]],[[2,-1,-1],[2,1,-1],[2,0,1]]],float)
    hit,index,near,near_index=first_mesh_hit([0,0,0],[[1,0,0]],tri,target_ranges=[2.])
    assert hit[0]==pytest.approx(1.) and index[0]==0
    assert near[0]==pytest.approx(2.) and near_index[0]==1
    reverse,_=first_mesh_hit([0,0,0],[[1,0,0]],tri[:,::-1])
    assert reverse[0]==pytest.approx(1.)
    missing,_=first_mesh_hit([0,0,0],[[0,1,0]],tri)
    assert np.isnan(missing[0])
    with pytest.raises(ValueError):first_mesh_hit([0,0,0],[[2,0,0]],tri)


def test_identical_stationary_scans_cannot_confirm_self_or_fixed_object():
    p=patch();r=compare_hypotheses(p,p,np.eye(4),np.eye(4))
    assert r['status']=='UNKNOWN' and r['reason']=='INSUFFICIENT_ACTUAL_EGO_MOTION'
    assert r['pattern_support']=='UNKNOWN' and not r['self_reflection_confirmed']
    assert r['stop_required'] and not r['filter_change_allowed']


@pytest.mark.parametrize('fixed,expected',[(False,'BODY_FIXED_PATTERN_CANDIDATE'),(True,'MAP_FIXED_PATTERN_CANDIDATE')])
def test_synthetic_translation_distinguishes_patterns_but_never_qualifies_filter(fixed,expected):
    p=patch();m=np.eye(4);m[0,3]=-.3
    after=p+[.3,0,0] if fixed else p
    result=compare_hypotheses(p,after,np.eye(4),m)
    assert result['ego_patch_excitation_m']==pytest.approx(.3)
    assert result['pattern_support']==expected and result['status']=='UNKNOWN'
    assert not result['self_reflection_confirmed'] and not result['filter_change_allowed']
    assert result['execution_status']=='EXECUTION_NOT_AUTHORIZED'


def test_union_prediction_keeps_fixed_object_that_leaves_original_voxels():
    m=np.eye(4);m[0,3]=-.3
    # x=3.3 is no longer in cell x=8, but maps to original base x=3.0.
    union,body,fixed=hypothesis_regions([[3.3,0,.65]],np.eye(4),m,padding_m=0.)
    assert union[0] and fixed[0] and not body[0]


def test_mixed_returns_and_insufficient_support_stay_unknown():
    p=patch();m=np.eye(4);m[0,3]=-.3
    result=compare_hypotheses(p,np.r_[p,p+[.3,0,0]],np.eye(4),m)
    assert result['pattern_support']=='AMBIGUOUS_SAMPLING_OCCLUSION_OR_MIXED_RETURNS'
    assert compare_hypotheses(p[:2],p[:2],np.eye(4),m)['reason']=='INSUFFICIENT_RETURN_SUPPORT'
    with pytest.raises(ValueError):compare_hypotheses(p,p,np.eye(4),m,minimum_excitation_m=0.)


def test_unchanged_whole_scan_after_pose_change_is_not_self_reflection_proof():
    p=patch();m=np.eye(4);m[0,3]=-.25
    result=compare_hypotheses(p,p,np.eye(4),m,full_payload_unchanged=True)
    assert result['pattern_support']=='UNKNOWN'
    assert result['reason']=='WHOLE_SCAN_UNCHANGED_AFTER_MOTION_SENSOR_REFRESH_UNVERIFIED'
    assert not result['filter_change_allowed']
