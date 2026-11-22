import numpy as np
from review_lane_intersections import ray_audit


def test_finite_observed_segments_accept_intersections():
    s=np.linspace(0,10,32)
    r=ray_audit(np.column_stack((s,s*0+3)),np.column_stack((s,s*0-2)),-1)
    assert r['forward_ray_hit_samples']==32
    assert np.allclose(np.array(r['normal_median_image_dxdy']),[1,0])


def test_line_extension_is_not_an_observed_intersection():
    s=np.linspace(0,10,32)
    r=ray_audit(np.column_stack((s,s*0+3)),np.column_stack((s+20,s*0-2)),-1)
    assert r['forward_ray_hit_samples']==0
    assert r['positive_line_extension_only_samples']==32
    assert not r['extrapolation_accepted'] and r['observed_contacts_px']==[]


def test_do_not_bridge_missing_ridge_rows():
    s=np.linspace(4,6,32); q=np.array([[0,-2],[1,-2],[9,-2],[10,-2]])
    r=ray_audit(np.column_stack((s,s*0+3)),q,-1,segment_keep=[True,False,True])
    assert r['forward_ray_hit_samples']==0
