"""Reference evidence, normal offsets, explicit inference, width holds and expiry."""
import copy,json
import cv2
import numpy as np
import pytest
from edgenode_perception.lane_reference import LaneReferenceBuilder,normal_offset
from edgenode_perception.lane_pipeline import KCITY,LanePipeline
from edgenode_perception.lane_bev import GroundBEV
from test_lane_bev import calibration


def report(width=120.,curve=False,metric=False):
    y=np.linspace(210,325,48);x=240+(.001*(y-265)**2 if curve else np.zeros(len(y)))
    slope=.002*(y-265) if curve else np.zeros(len(y));den=np.sqrt(1+slope*slope)
    left=np.column_stack((x,y));right=np.column_stack((x+width/den,y-width*slope/den))
    r=dict(image_size=[640,480],left=None,right=None,detection_mode='PAIR',confidence=.8,lane_status='CONFIRMED_PIXEL_PAIR',
           center_x_px=300.,centerline_px=[],roi_diagnostics=dict(polygon_px=[[0,206],[640,206],[640,326],[0,326]]),
           bev_status='UNCALIBRATED',calibration_verified=False,bev={},ground_boundaries_base_m={},
           edlines_evidence=dict(status='OK',marking_regions=[]),edlines_comparison=dict(side_comparison={},nonroad_edge_suspicions=[]),
           lane_width_validation=dict(status='RELATIVE_PIXEL_CONSISTENT'))
    for side,points in (('left',left),('right',right)):
        fit=np.polyfit(points[:,1],points[:,0],2)
        r[side]=dict(observed=True,observation_age_frames=0,points_px=points.tolist(),polynomial_x_of_y_px=fit.tolist(),
                     support_y_px=[float(points[:,1].min()),float(points[:,1].max())],boundary_evidence_score=.85,confidence=.8)
        r['edlines_comparison']['side_comparison'][side]=dict(status='AGREES',chain_score=.85,common_support_fraction=.9)
    r['centerline_px']=((left+right)/2).tolist()
    return r


def only(r,side):
    r=copy.deepcopy(r);other='right' if side=='left' else 'left';r[other]=None;r['detection_mode']='SINGLE_INFERRED_CENTER';r['centerline_px']=[]
    return r


def update(builder,r,frame,params=None,stamp=None,bev=None):
    return builder.update(r,GroundBEV() if bev is None else bev,dict(KCITY,**(params or {})),frame,timestamp_s=frame*.03 if stamp is None else stamp,frame_id='test_camera')


@pytest.mark.parametrize('side',['left','right'])
def test_single_reference_generates_separate_inferred_pair_after_observed_width(side):
    b=LaneReferenceBuilder();r=report();first=update(b,r,1);warm=update(b,r,2)
    assert first['state']=='OBSERVED_PAIR' and first['width']['status']!='VALID'
    assert warm['state']=='OBSERVED_PAIR' and warm['width']['status']=='VALID'
    source=copy.deepcopy(only(r,side));before=copy.deepcopy(source);inferred=update(b,source,3)
    assert source==before  # Existing observed API never receives virtual geometry.
    assert inferred['state']=='INFERRED_PAIR' and inferred['reference']['side']==side
    virtual=inferred['virtual_boundary'];assert virtual['status']=='INFERRED' and not virtual['observed']
    assert virtual['units']=='PIXELS_RELATIVE' and 'points_base_m' not in virtual
    assert inferred['observed_centerline_px']==[] and inferred['inferred_centerline_px']
    assert inferred['width']['source_frame_index']==2 and not inferred['width']['default_width_used']
    json.dumps(inferred,allow_nan=False)


def test_single_without_measured_width_remains_reference_not_default_width_inference():
    b=LaneReferenceBuilder();r=only(report(),'left');update(b,r,1);a=update(b,r,2)
    assert a['state']=='SINGLE_REFERENCE' and a['virtual_boundary'] is None
    assert a['width']['status']=='NO_VALID_OBSERVED_WIDTH' and not a['width']['default_width_used']


def test_curve_offset_is_normal_not_x_translation_and_stays_in_support():
    y=np.linspace(210,325,48);x=240+.001*(y-265)**2;p=-np.column_stack((x,y))[:,::-1]
    profile=np.column_stack((np.linspace(-320,-215,25),np.full(25,80.)))
    offset,reason=normal_offset(p,profile,-1)
    assert not reason
    delta=offset['virtual']-offset['reference']
    assert np.allclose(np.linalg.norm(delta,axis=1),80,atol=1e-6)
    assert np.max(np.abs(delta[:,0]))>1  # image Y changes on a curve.
    slope=np.gradient(p[np.argsort(p[:,0]),1],np.sort(p[:,0]),edge_order=2)
    tangent=np.column_stack((np.ones(len(p)),slope));inside=(np.sort(p[:,0])>=-320)&(np.sort(p[:,0])<=-215)
    assert np.max(np.abs(np.sum(delta*tangent[inside],axis=1)))<1e-7
    assert np.all(offset['reference'][:,0]>=-320) and np.all(offset['reference'][:,0]<=-215)


def test_observed_curved_pair_supports_bounded_virtual_boundary():
    b=LaneReferenceBuilder();r=report(width=80,curve=True);update(b,r,1);warm=update(b,r,2)
    assert warm['width']['status']=='VALID'
    inferred=update(b,only(r,'left'),3)
    assert inferred['state']=='INFERRED_PAIR'
    assert inferred['virtual_boundary']['limited_to_current_reference_support']
    for x,y in inferred['virtual_boundary']['points_px']:assert 0<=x<640 and 206<=y<=326


def test_highest_confidence_curb_is_not_automatically_the_reference():
    b=LaneReferenceBuilder();r=report();r['right']['confidence']=.99;r['right']['boundary_evidence_score']=.99
    r['edlines_comparison']['side_comparison']['right']['status']='DISAGREES'
    r['edlines_comparison']['nonroad_edge_suspicions']=[dict(side='right')]
    update(b,r,1);selected=update(b,r,2)
    assert selected['reference']['side']=='left'
    rejected=next(c for c in selected['reference_candidates'] if c['side']=='right')
    assert rejected['status']=='UNKNOWN' and 'NONROAD_EDGE_WITH_EDLINES_DISAGREEMENT' in rejected['reasons']
    assert selected['width']['status']!='VALID'


def test_weak_mark_suspicion_does_not_remove_every_candidate():
    b=LaneReferenceBuilder();r=report()
    r['edlines_evidence']['marking_regions']=[dict(kind='TEXT_OR_COMPLEX_MARK_SUSPECT',box_px=[200,210,430,325],edlines_support=2)]
    update(b,r,1);out=update(b,r,2)
    assert out['reference'] is not None and all(c['marking_overlap']>0 for c in out['reference_candidates'])
    r['edlines_evidence']['status']='UNSTABLE'
    assert update(b,only(r,'left'),3)['state']=='UNKNOWN'


def test_sudden_width_change_is_held_and_no_stale_width_is_used_for_inference():
    b=LaneReferenceBuilder();r=report();update(b,r,1);update(b,r,2)
    wide=report(width=180);held=update(b,wide,3)
    assert held['width']['status']=='HELD_CHANGE' and held['width']['source_frame_index']==2
    assert update(b,only(wide,'left'),4)['state']=='SINGLE_REFERENCE'
    assert update(b,wide,5)['width']['status']=='HELD_CHANGE'
    assert update(b,wide,6)['width']['status']=='HELD_CHANGE'
    accepted=update(b,wide,7)
    assert accepted['width']['status']=='VALID' and accepted['width']['source_frame_index']==7
    assert accepted['width']['update_status']=='CONFIRMED_NEW_WIDTH_AFTER_HOLD'


def test_geometry_unconfirmed_width_change_blocks_inference_even_if_old_width_exists():
    b=LaneReferenceBuilder();r=report();update(b,r,1);update(b,r,2)
    bad=report(width=180);bad['lane_width_validation']['status']='RELATIVE_PIXEL_TEMPORALLY_UNCONFIRMED'
    assert update(b,bad,3)['width']['status']=='HELD_CHANGE'
    out=update(b,only(r,'left'),4)
    assert out['virtual_boundary'] is None and out['reason']=='WIDTH_CHANGE_UNCONFIRMED'


@pytest.mark.parametrize('seconds',[False,True])
def test_width_expiry_blocks_continued_single_boundary_inference(seconds):
    b=LaneReferenceBuilder();r=report();params=dict(reference_width_max_age_frames=3)
    update(b,r,1,params);update(b,r,2,params)
    out=update(b,only(r,'left'),3,params)
    assert out['state']=='INFERRED_PAIR'
    expired=update(b,only(r,'left'),6,params,stamp=1. if seconds else .18)
    assert expired['width']['status']=='EXPIRED' and expired['virtual_boundary'] is None
    assert expired['state']=='SINGLE_REFERENCE'


def test_no_current_observation_or_clock_rollback_never_replays_old_lane():
    b=LaneReferenceBuilder();r=report();update(b,r,1);update(b,r,2)
    blank=copy.deepcopy(r);blank['left']=blank['right']=None;blank['centerline_px']=[]
    out=update(b,blank,3)
    assert out['state']=='UNKNOWN' and out['reference'] is None and out['virtual_boundary'] is None
    assert out['inferred_centerline_px']==[]
    rolled=update(b,only(r,'left'),4,stamp=.01)
    assert rolled['reference'] is None and rolled['width']['status']!='VALID'


def test_partial_support_is_not_extended_or_filled_outside_current_roi():
    b=LaneReferenceBuilder();r=report();update(b,r,1);update(b,r,2)
    narrow=only(r,'left');boundary=narrow['left'];points=np.asarray(boundary['points_px'])[12:35]
    boundary['points_px']=points.tolist();boundary['support_y_px']=[float(points[:,1].min()),float(points[:,1].max())]
    out=update(b,narrow,3)
    assert out['state']=='INFERRED_PAIR'
    for _,y in out['virtual_boundary']['reference_points_px']:assert points[:,1].min()<=y<=points[:,1].max()
    narrow['roi_diagnostics']['polygon_px']=[[0,206],[280,206],[280,326],[0,326]]
    out=update(b,narrow,4)
    assert out['virtual_boundary'] is None and out['reason']=='OFFSET_OUTSIDE_CURRENT_VALID_ROI'


def test_excessive_offset_curvature_is_blocked():
    s=np.linspace(0,10,32);p=np.column_stack((s,.2*(s-5)**2));profile=np.column_stack((s,np.full(32,10.)))
    out,reason=normal_offset(p,profile,-1)
    assert out is None and reason in ('OFFSET_CURVATURE_UNSAFE','FOLDED_OFFSET')


def test_validated_metric_fixture_uses_meter_normal_offsets_and_frame_gate():
    b=LaneReferenceBuilder();projector=GroundBEV(calibration(),allow_synthetic=True);r=report()
    r.update(bev_status='VALID',calibration_verified=True,bev=projector.status((640,480),'test_camera'),ground_boundaries_base_m={})
    r['lane_width_validation']['status']='METRIC_GEOMETRY_CONSISTENT'
    for side,t in (('left',1.5),('right',-1.5)):
        xyz=np.column_stack((np.linspace(6,15,48),np.full(48,t),np.zeros(48)))
        uv,valid=projector.ground_to_image(xyz,(640,480),'test_camera')
        assert valid.all();r['ground_boundaries_base_m'][side]=xyz.tolist()
        r[side].update(points_px=uv.tolist(),support_y_px=[float(uv[:,1].min()),float(uv[:,1].max())],polynomial_x_of_y_px=np.polyfit(uv[:,1],uv[:,0],2).tolist())
    update(b,r,1,bev=projector);update(b,r,2,bev=projector)
    out=update(b,only(r,'left'),3,bev=projector)
    assert out['state']=='INFERRED_PAIR' and out['width']['units']=='METERS'
    assert out['width']['median']==pytest.approx(3.)
    xyz=np.asarray(out['virtual_boundary']['points_base_m'])
    assert np.allclose(xyz[:,1],-1.5) and not out['virtual_boundary']['observed']
    json.dumps(out,allow_nan=False)
    uncalibrated=only(r,'left');uncalibrated.update(bev_status='UNCALIBRATED',calibration_verified=False)
    blocked=update(b,uncalibrated,4,bev=projector)
    assert blocked['width']['units'] is None and blocked['virtual_boundary'] is None and b.model is None


@pytest.mark.parametrize('params',[{'reference_width_max_age_s':0},{'reference_confirmation_frames':0},{'reference_width_max_change_ratio':1}])
def test_invalid_reference_configuration(params):
    with pytest.raises(ValueError):LanePipeline(dict(KCITY,**params))


def painted_scene(side='both'):
    im=np.full((480,640,3),65,np.uint8)
    if side in ('both','left'):cv2.line(im,(240,210),(240,325),(20,200,230),9)
    if side in ('both','right'):cv2.line(im,(360,210),(360,325),(240,240,240),9)
    return im


def enabled_pipeline():
    return LanePipeline(dict(KCITY,illumination_enabled=True,dynamic_roi_enabled=True,stabilization_enabled=True,
        bev_enabled=True,bev_debug_mosaic=True,lane_edlines_enabled=True,lane_geometry_validation_enabled=True,
        edlines_roi_only=True,lane_reference_enabled=True))


@pytest.mark.parametrize('side',['left','right'])
def test_native_edlines_pipeline_keeps_observed_api_separate_from_inferred_pair(side):
    p=enabled_pipeline()
    for _ in range(3):p.process(painted_scene())
    r,picture=p.process(painted_scene(side),True)
    assert r['detection_mode']=='SINGLE_INFERRED_CENTER'
    assert r['left' if side=='right' else 'right'] is None
    assert r['centerline_px']==[] and r['observed_center_x_px'] is None
    inferred=r['lane_reference'];assert inferred['state']=='INFERRED_PAIR'
    assert not inferred['virtual_boundary']['observed'] and inferred['reference']['side']==side
    assert picture.shape==(960,1280,3)
    assert r['lane_width_m'] is None and 'points_base_m' not in inferred['virtual_boundary']
    json.dumps(r,allow_nan=False)


def test_roi_crop_uses_less_pixels_without_changing_edlines_validation_contract():
    p=enabled_pipeline();r,_=p.process(cv2.resize(painted_scene(),(1280,960)))
    e=r['edlines_evidence'];assert e['backend']=='OPENCV_EDLINES' and e['status']=='OK'
    assert e['roi_cropped'] and e['processed_pixel_fraction']<.5
    x0,y0,x1,y1=e['processing_region_px'];assert 0<=x0<x1<=1280 and 0<y0<y1<960
    assert e['detection_image_size'][0]<=640
    assert r['edlines_comparison']['action']=='AGREEMENT_ADDS_GEOMETRIC_EVIDENCE'
    for s in e['segments']:
        for x,y in s['points_px']:assert 0<=x<1280 and 0<=y<960


def test_changed_reference_cannot_reuse_an_old_width_at_an_unrelated_position():
    b=LaneReferenceBuilder();r=report();update(b,r,1);update(b,r,2)
    moved=only(r,'left');points=np.asarray(moved['left']['points_px']);points[:,0]+=35
    moved['left'].update(points_px=points.tolist(),polynomial_x_of_y_px=np.polyfit(points[:,1],points[:,0],2).tolist())
    assert update(b,moved,3)['state']=='UNKNOWN'
    out=update(b,moved,4)
    assert out['state']=='SINGLE_REFERENCE' and out['virtual_boundary'] is None
    assert out['reason']=='WIDTH_REFERENCE_GEOMETRY_CHANGED'


@pytest.mark.parametrize('slope,curve',[(0.,0.),(.25,0.),(-.4,0.),(.1,.002)])
def test_batched_normal_profile_preserves_stage3_intersection_checks(slope,curve):
    from edgenode_perception.lane_reference import _normal_profile
    from edgenode_perception.lane_geometry_validation import normal_widths
    s=np.linspace(2,20,48);center=slope*s+curve*s*s
    left=np.column_stack((s,center+1.5));right=np.column_stack((s,center-1.5))
    widths,at,reason=_normal_profile(left,right);old,old_at,old_reason=normal_widths(left,right)
    assert reason==old_reason and np.allclose(widths,old,atol=1e-10) and np.allclose(at,old_at)
