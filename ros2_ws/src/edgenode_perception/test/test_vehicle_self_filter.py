import copy
import numpy as np
import pytest
from edgenode_perception.vehicle_self_filter import compare_body_filter

CONFIG=dict(operational_enabled=False,preserve_unidentified_near_voxels=True,
    width_m=2.103,lateral_center_m=0.,longitudinal_bounds_m=[-1.116209,3.798295],
    vertical_bounds_m=[-.334,1.110967])


def run(points,config=None,**kw):
    return compare_body_filter(points,np.eye(4),config or CONFIG,
        source_stamp_s=100.,transform_stamp_s=kw.get('tf_stamp',100.),
        tf_status=kw.get('tf_status','EXACT_STAMP'))


def test_width_does_not_remove_forward_side_or_high_obstacles():
    points=np.array([[5.,0.,.7],[1.,2.,.7],[1.,0.,2.],[1.,0.,.7]])
    before=points.copy();c=copy.deepcopy(CONFIG)
    r=run(points)
    assert r['removed_mask'].tolist()==[False,False,False,True]
    assert r['operational_removed_count']==0
    np.testing.assert_array_equal(points,before)
    assert CONFIG==c


def test_all_unidentified_cells_and_new_returns_in_them_are_retained():
    points=np.array([[3.,y,.65] for y in [-.6,-.2,.1,.5]]+[[3.1,.15,.6]])
    r=run(points)
    assert r['candidate_mask'].all()
    assert r['protected_mask'].all()
    assert not r['removed_mask'].any()


def test_sensor_mount_is_applied_before_box_membership():
    tf=np.eye(4);tf[:3,3]=[1.19,0.,1.11]
    r=compare_body_filter([[0.,0.,-.5],[4.,0.,-.5]],tf,CONFIG,
        source_stamp_s=100.,transform_stamp_s=100.,tf_status='EXACT_STAMP')
    np.testing.assert_allclose(r['points_base'],[[1.19,0.,.61],[5.19,0.,.61]])
    assert r['removed_mask'].tolist()==[True,False]


@pytest.mark.parametrize('change',['operation','protected','width','bounds','tf_stamp','tf_status'])
def test_unqualified_or_invalid_configuration_fails_closed(change):
    c=copy.deepcopy(CONFIG);kw={}
    if change=='operation':c['operational_enabled']=True
    if change=='protected':c['preserve_unidentified_near_voxels']=False
    if change=='width':c['width_m']=-1.
    if change=='bounds':c['longitudinal_bounds_m']=[4.,-1.]
    if change=='tf_stamp':kw['tf_stamp']=99.
    if change=='tf_status':kw['tf_status']='LATEST'
    with pytest.raises(ValueError):run([[1.,0.,.5]],c,**kw)


def test_invalid_and_zero_returns_are_not_classified_as_self():
    r=run([[0.,0.,0.],[float('nan'),0.,0.]])
    assert r['retained_mask'].all()
    assert not r['candidate_mask'].any()
