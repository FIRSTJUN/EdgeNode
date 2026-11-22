import numpy as np
import pytest
from edgenode_perception.lane_bev import GroundBEV
from edgenode_perception.lane_path_alignment import align, metric_center


def test_segment_projection_sign_heading_and_translation():
    p=np.array([[1,2,0],[2,2,0],[3,2,0]])
    t=np.eye(4); t[:3,3]=[10,20,0]
    r=align(p,[[10,20,0],[20,20,0]],t)
    assert np.allclose(r['lateral_offset_m'],2)
    assert np.allclose(r['nearest_path_map_m'],[[11,20,0],[12,20,0],[13,20,0]])
    assert np.allclose(r['heading_difference_rad'],0)
    assert r['error_estimate_m'] is None and not r['actuation_enabled']


def test_directed_path_reversal():
    r=align([[1,2,0],[2,2,0],[3,2,0]],[[10,0,0],[0,0,0]],np.eye(4))
    assert np.allclose(r['lateral_offset_m'],-2)
    assert np.allclose(np.abs(r['heading_difference_rad']),np.pi)


def test_curved_path_and_duplicate_vertex():
    r=align([[1,-1,0],[2,-1,0],[3,-1,0]],[[0,0,0],[0,0,0],[5,0,0],[5,5,0]],np.eye(4))
    assert r['path_segment_index']==[1,1,1]
    assert np.allclose(r['lateral_offset_m'],-1)


@pytest.mark.parametrize('path',[[[0,0,0]],[[0,0,0],[0,0,0]],[[0,0,0],[float('nan'),0,0]]])
def test_invalid_path(path):
    with pytest.raises(ValueError):align([[1,1,0],[2,1,0],[3,1,0]],path,np.eye(4))


def test_uncalibrated_never_outputs_metric_center():
    with pytest.raises(ValueError,match='CALIBRATION'):
        metric_center({'bev_status':'UNCALIBRATED'},GroundBEV())


def test_reject_nonrigid_transform():
    with pytest.raises(ValueError,match='RIGID'):
        align([[1,1,0],[2,1,0],[3,1,0]],[[0,0,0],[5,0,0]],np.zeros((4,4)))


def test_pixel_ground_base_map_chain_uses_ground_midpoint():
    from test_lane_bev import bev
    b=bev(); s=np.linspace(3,10,12)
    report=dict(bev_status='VALID',calibration_verified=True,
        bev={'calibration_sha256':b.fingerprint},image_size=[640,480],image_frame_id='test_camera',
        roi_diagnostics={'polygon_px':[[0,0],[639,0],[639,479],[0,479]]},
        lane_reference=dict(state='OBSERVED_PAIR',reference_candidates=[dict(side=x,status='ELIGIBLE') for x in ('left','right')]))
    for side,y in [('left',2.),('right',-1.)]:
        uv,good=b.ground_to_image(np.column_stack((s,np.full(len(s),y),np.zeros(len(s)))),(640,480),'test_camera')
        assert good.all()
        report[side]=dict(observed=True,points_px=uv.tolist())
    center=metric_center(report,b)
    assert np.allclose(center[:,1],.5)
    t=np.eye(4); t[:3,:3]=[[0,-1,0],[1,0,0],[0,0,1]]; t[:3,3]=[10,20,0]
    result=align(center,[[10,20,0],[10,35,0]],t)
    assert np.allclose(result['lateral_offset_m'],.5)
    assert np.allclose(result['heading_difference_rad'],0,atol=1e-12)
    report['bev']['calibration_sha256']='wrong'
    with pytest.raises(ValueError,match='CALIBRATION'):metric_center(report,b)
