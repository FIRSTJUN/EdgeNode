"""Analytic ground geometry, distortion and fail-closed metric authorization."""
import cv2
import numpy as np
import pytest
from edgenode_perception.lane_bev import GroundBEV
from edgenode_perception.lane_pipeline import LanePipeline,KCITY


def calibration(distortion=None):
    # Synthetic camera 1.5m above a known flat plane, looking forward.
    # These are fixture values, never the MORAI camera's approved calibration.
    K=np.array([[320.,0,320],[0,320,240],[0,0,1]])
    R=np.array([[0,0,1],[-1,0,0],[0,-1,0.]])
    T=np.eye(4);T[:3,:3]=R;T[:3,3]=[0,0,1.5]
    D=np.array(distortion if distortion is not None else [0.,0,0,0,0])
    xyz=np.array([[x,y,0.] for x in (3.,6.,10.) for y in (-1.,1.)])
    camera=(xyz-T[:3,3])@R
    uv=cv2.projectPoints(camera,np.zeros(3),np.zeros(3),K,D)[0].reshape(-1,2)
    return dict(schema_version=1,verified=True,scope='SYNTHETIC_TEST',image_size=[640,480],image_frame='test_camera',
                optical_frame='test_optical',base_frame='base_link',optical_convention='X_RIGHT_Y_DOWN_Z_FORWARD',
                K=K.tolist(),D=D.tolist(),distortion_model='plumb_bob',T_base_optical=T.tolist(),
                static_extrinsics=True,allow_uniform_resize=True,plane_origin_base_m=[0,0,0],
                plane_forward_base=[1,0,0],plane_left_base=[0,1,0],
                validation=dict(kind='INDEPENDENT_GROUND_CONTROL',evidence_id='synthetic-analytic-ground',
                                intrinsics_verified=True,extrinsics_verified=True,plane_verified=True,
                                ground_control_base_m=xyz.tolist(),image_control_px=uv.tolist()))


def bev(c=None,**kwargs):return GroundBEV(calibration() if c is None else c,allow_synthetic=True,**kwargs)


def test_analytic_ground_and_both_coordinate_directions():
    b=bev();xyz,valid=b.image_to_ground([[320,400],[320,320],[320,240],[320,200]],(640,480),'test_camera')
    assert valid.tolist()==[True,True,False,False]
    assert np.allclose(xyz[:2],[[3,0,0],[6,0,0]],atol=1e-8)
    uv,valid=b.ground_to_image([[3,0,0],[6,0,0]],(640,480),'test_camera')
    assert valid.all() and np.allclose(uv,[[320,400],[320,320]])
    grid,valid=b.image_to_bev(uv,(640,480),'test_camera')
    restored,good=b.bev_to_image(grid,(640,480),'test_camera')
    assert valid.all() and good.all() and np.allclose(restored,uv)
    H=b.rectified_to_bev_homography((640,480),'test_camera')
    transformed=cv2.perspectiveTransform(uv.reshape(-1,1,2),H).reshape(-1,2)
    assert np.allclose(transformed,grid)


def test_independent_control_inverse_error_and_distance_groups():
    c=calibration();c['validation']['image_control_px'][0][0]+=.75
    b=bev(c);metrics=b.status((640,480),'test_camera')['validation_ground_controls']
    assert np.isclose(metrics['max_ground_error_m'],.75*3/320)
    assert np.isclose(b.validation_error_px,.75)
    assert metrics['count']==6
    assert metrics['coverage_forward_m']==[3,10]
    assert metrics['by_distance'][0]['max_error_m']>0
    assert metrics['by_distance'][1]['max_error_m']<1e-10
    # These are synthetic control residuals, not a measured MORAI accuracy claim.


def test_bev_grid_controls_are_bound_to_the_identified_reference_image():
    from edgenode_perception.lane_visualization import bev_panel
    c=calibration();c['validation']['reference_image_sha256']='identified-fixture'
    b=bev(c);image=np.full((480,640,3),65,np.uint8)
    warped,mask,state=b.warp(image,'test_camera')
    r=dict(left=None,right=None,lane_width_m=None,source_image_sha256='other')
    absent=bev_panel(image,warped,mask,state,r,b,'test_camera',None)
    r['source_image_sha256']='identified-fixture'
    present=bev_panel(image,warped,mask,state,r,b,'test_camera',None)
    assert not np.array_equal(absent,present)
    assert np.count_nonzero((present[:,:,0]>100)&(present[:,:,2]>100)&(present[:,:,1]<80))>0


def test_nonzero_distortion_and_uniform_resize():
    b=bev(calibration([.1,-.03,.001,-.002,0.]))
    xyz=np.array([[3.,1.,0],[8.,-1.,0]])
    uv,valid=b.ground_to_image(xyz,(640,480),'test_camera')
    restored,good=b.image_to_ground(uv,(640,480),'test_camera')
    assert valid.all() and good.all() and np.allclose(restored,xyz,atol=1e-5)
    enlarged,valid=b.ground_to_image(xyz,(1280,960),'test_camera')
    assert valid.all() and np.allclose(enlarged,uv*2)
    assert b.status((800,480),'test_camera')['status']=='UNCALIBRATED'
    assert b.status((640,480),'Camera-1')['status']=='UNCALIBRATED'


def test_warp_valid_area_respects_current_roi_and_resize():
    b=bev();image=np.full((480,640,3),150,np.uint8)
    roi=np.array([[[100,300],[540,300],[540,450],[100,450]]],np.int32)
    view,mask,state=b.warp(image,'test_camera',roi)
    assert state['status']=='VALID' and np.any(mask) and np.any(mask==0)
    assert np.all(view[mask==0]==0) and np.all(view[mask>0]==150)
    _,valid=b.image_to_ground([[320,290],[320,400]],(640,480),'test_camera',roi)
    assert valid.tolist()==[False,True]
    _,mask2,_=b.warp(image,'test_camera',np.array([[[0,0],[10,0],[10,10],[0,10]]]))
    assert not np.any(mask2)
    assert b.undistort_image(image,'test_camera').shape==image.shape


@pytest.mark.parametrize('change',[
    lambda c:c.update(verified=False),
    lambda c:c['K'][0].__setitem__(0,0),
    lambda c:c['T_base_optical'][0].__setitem__(0,2),
    lambda c:c.update(distortion_model='fisheye'),
    lambda c:c.update(D=[0,0,0]),
    lambda c:c['validation'].update(plane_verified=False),
    lambda c:c['validation']['image_control_px'][0].__setitem__(0,1),
    lambda c:c.update(plane_left_base=[1,0,0]),
])
def test_invalid_or_unverified_artifacts_never_authorize_metrics(change):
    c=calibration();change(c);b=bev(c)
    assert b.status((640,480),'test_camera')['status']=='UNCALIBRATED'
    with pytest.raises(ValueError,match='UNCALIBRATED'):b.image_to_ground([[320,400]],(640,480),'test_camera')


def test_synthetic_artifact_is_rejected_by_production_constructor():
    assert GroundBEV(calibration()).calibration is None
    assert GroundBEV().warp(np.zeros((480,640,3),np.uint8),'Camera-1')[2]['status']=='UNCALIBRATED'


def test_pipeline_without_calibration_keeps_metrics_empty_and_shows_mosaic():
    p=LanePipeline(dict(KCITY,bev_enabled=True,bev_debug_mosaic=True))
    r,picture=p.process(np.zeros((480,640,3),np.uint8),True,frame_id='Camera-1')
    assert r['bev_status']=='UNCALIBRATED' and r['center_error_m'] is None and r['lane_width_m'] is None
    assert r['ground_boundaries_base_m']=={} and not r['calibration_verified']
    assert picture.shape==(960,1280,3) and p.last_bev_debug.shape==(480,640,3)


def test_pipeline_approved_synthetic_fixture_only_injected_for_geometry_test():
    p=LanePipeline(dict(KCITY,bev_enabled=True));p.bev=bev()
    image=np.full((480,640,3),45,np.uint8)
    cv2.line(image,(230,215),(140,340),(20,220,240),7)
    cv2.line(image,(410,215),(500,340),(230,230,230),7)
    r,_=p.process(image,frame_id='test_camera')
    assert r['bev_status']=='VALID' and r['calibration_verified']
    assert r['center_error_m'] is None and not r['bev']['path_alignment_verified']
    assert all(np.isfinite(v).all() for v in map(np.asarray,r['ground_boundaries_base_m'].values()))


def test_known_three_meter_synthetic_lanes_retain_metric_scale_in_pipeline():
    p=LanePipeline(dict(KCITY,illumination_enabled=True,dynamic_roi_enabled=True,stabilization_enabled=True,bev_enabled=True))
    p.bev=bev()
    image=np.full((480,640,3),55,np.uint8)
    # Analytic projection for synthetic height=1.5 and lateral lanes=+/-1.5m.
    cv2.line(image,(300,260),(234,326),(20,220,240),7)
    cv2.line(image,(340,260),(406,326),(230,230,230),7)
    r,_=p.process(image,frame_id='test_camera')
    assert r['detection_mode']=='PAIR' and r['bev_status']=='VALID'
    assert r['lane_width_m']==pytest.approx(3.,abs=.15)  # Paint rasterization/fit included.
    assert not r['lane_width_validated'] and 'NOT_NORMAL_WIDTH' in r['lane_width_definition']['meters']
    assert r['center_error_m'] is None and r['bev']['calibration_scope']=='SYNTHETIC_TEST'
