"""Station-correct normals, observed intersections and perspective fail-closed."""
import numpy as np
from edgenode_perception.lane_reference import (
    reference_normal_profile,normal_offset,_normal_profile,_opposite_distance)


def test_wedge_center_width_is_not_reference_width():
    s=np.linspace(0,100,1001)
    left=np.column_stack((s,2+.8*s)); right=np.column_stack((s,-2-.8*s))
    values,at,reason=_normal_profile(left,right)
    assert not reason
    old,_=normal_offset(left,np.column_stack((at,values)),-1)
    before=np.median(_opposite_distance(old['virtual'],right)/old['width'])
    profile,evidence=reference_normal_profile(left,right,-1)
    assert evidence['status']=='VALID' and evidence['extrapolation_used'] is False
    new,reason=normal_offset(left,profile,-1)
    assert not reason
    after=np.median(_opposite_distance(new['virtual'],right)/new['width'])
    assert before>.15 and after<1e-12
    assert np.all(new['virtual'][:,0]<=right[-1,0]+1e-9)
    # This is a relative-plane analytic fixture, never real MORAI truth.


def test_perspective_no_normal_intersections_does_not_invent_width():
    s=np.linspace(-280,-210,32)
    left=np.column_stack((s,-1.4*(s+210)-280))
    right=np.column_stack((s,1.55*(s+210)-360))
    profile,evidence=reference_normal_profile(left,right,-1)
    assert profile is None and evidence['intersection_count']==0
    assert evidence['status']=='NO_OBSERVED_NORMAL_INTERSECTION_SUPPORT'


def test_curve_offset_profile_has_reference_station_and_orthogonal_normal():
    s=np.linspace(0,100,1001); left=np.column_stack((s,.001*(s-50)**2+10))
    slope=.002*(s-50); normals=np.column_stack((-slope,np.ones(len(s))))/np.sqrt(1+slope*slope)[:,None]
    right=left-5*normals
    profile,evidence=reference_normal_profile(left,right,-1)
    offset,reason=normal_offset(left,profile,-1)
    assert not reason and evidence['status']=='VALID'
    assert np.max(np.abs(offset['width']-5))<1e-4
    assert np.max(_opposite_distance(offset['virtual'],right))<1e-8
    tangent=np.column_stack((np.ones(len(offset['reference'])),.002*(offset['reference'][:,0]-50)))
    assert np.max(np.abs(np.sum(tangent*(offset['virtual']-offset['reference']),axis=1)))<1e-8


def test_reference_profile_invariant_to_units_and_translation():
    s=np.linspace(0,10,100)
    left=np.column_stack((s,s*.1+2)); right=np.column_stack((s,s*.1-2))
    profile,_=reference_normal_profile(left,right,-1)
    moved,_=reference_normal_profile(left*100+[700,-900],right*100+[700,-900],-1)
    assert np.allclose(moved[:,0],profile[:,0]*100+700)
    assert np.allclose(moved[:,1],profile[:,1]*100)


def test_pipeline_preserves_the_actual_fit_samples_as_diagnostic_evidence():
    from test_lane_reference_stage4 import enabled_pipeline,painted_scene
    r,_=enabled_pipeline().process(painted_scene())
    for side in ('left','right'):
        b=r[side]; samples=np.asarray(b['observed_samples_px'])
        assert len(samples)>=6
        assert samples[:,1].min()>=b['support_y_px'][0]
        assert samples[:,1].max()<=b['support_y_px'][1]
        residual=samples[:,0]-np.polyval(b['raw_polynomial_x_of_y_px'],samples[:,1])
        assert np.isclose(np.sqrt(np.mean(residual**2)),b['fit_residual_rms_px'])
