"""Actual EDLines, multi-cue evidence, geometric width and fail-open fusion."""
import copy,json,math
import cv2
import numpy as np
import pytest
from edgenode_perception.lane_pipeline import LanePipeline,KCITY
from edgenode_perception.lane_edlines import EDLinesEvidence
from edgenode_perception.lane_geometry_validation import LaneGeometryValidator,normal_widths,combine_evidence
from edgenode_perception.lane_bev import GroundBEV
from test_lane_bev import calibration


def image(kind='straight'):
    im=np.full((480,640,3),65,np.uint8)
    if kind in ('straight','curve'):
        yy=np.arange(210,325);bend=0 if kind=='straight' else .004*(yy-260)**2
        for xx,color in ((220-.7*(yy-210)+bend,(20,200,230)),(420+.7*(yy-210)+bend,(240,240,240))):
            cv2.polylines(im,[np.column_stack((xx,yy)).astype(np.int32)],False,color,8)
    elif kind=='diamond':cv2.polylines(im,[np.array([[320,215],[375,265],[320,315],[265,265]])],True,(240,240,240),7)
    elif kind=='stopline':cv2.line(im,(50,270),(590,270),(240,240,240),10)
    else:cv2.putText(im,'STOP 50',(120,275),cv2.FONT_HERSHEY_SIMPLEX,1.3,(240,240,240),4)
    return im


def pipeline():return LanePipeline(dict(KCITY,illumination_enabled=True,dynamic_roi_enabled=True,stabilization_enabled=True,bev_enabled=True,lane_edlines_enabled=True,lane_geometry_validation_enabled=True))


@pytest.mark.parametrize('kind',['straight','curve'])
def test_real_edlines_independently_matches_supported_paint_chains(kind):
    p=pipeline();r,_=p.process(image(kind));e=r['edlines_evidence']
    assert e['backend']=='OPENCV_EDLINES' and e['status']=='OK'
    assert len(e['segments'])>=4 and len(e['chains'])>=2
    assert r['edlines_comparison']['action']=='AGREEMENT_ADDS_GEOMETRIC_EVIDENCE'
    assert r['edlines_comparison']['edlines_pair'] is not None
    assert r['lane_width_validation']['status']=='RELATIVE_PIXEL_CONSISTENT'
    assert r['lane_width_m'] is None and not r['lane_width_validated']
    assert all(s['length_px']>=12 for s in e['segments'])
    assert all('connected_segment_ids' in s for s in e['segments'])
    json.dumps(r,allow_nan=False)


def test_missing_backend_retains_existing_observed_pair_and_confidence():
    p=pipeline();p.process(image());p.edlines.detector=None
    current,_=p.process(image())
    baseline=LanePipeline(dict(KCITY,illumination_enabled=True,dynamic_roi_enabled=True,stabilization_enabled=True,bev_enabled=True))
    baseline.process(image());before,_=baseline.process(image())
    assert current['edlines_evidence']['status']=='UNAVAILABLE'
    assert current['detection_mode']==before['detection_mode']=='PAIR'
    assert current['confidence']==before['confidence']
    assert current['edlines_comparison']['action']=='RETAIN_LEGACY'


@pytest.mark.parametrize('kind,pattern',[('diamond','DIAMOND_LIKE_SUSPECT'),('stopline','TRANSVERSE_MARK_SUSPECT'),('text','TEXT_OR_COMPLEX_MARK_SUSPECT')])
def test_shape_evidence_is_explicit_and_not_semantic_truth(kind,pattern):
    r,_=pipeline().process(image(kind));regions=r['edlines_evidence']['marking_regions']
    assert any(x['kind']==pattern for x in regions)
    assert all(not x['semantic_verified'] for x in regions)
    assert r['lane_status']=='UNKNOWN'


def test_positive_closed_shape_veto_requires_edlines_support_and_stable_backend():
    p=pipeline();r,_=p.process(image('diamond'));e=r['edlines_evidence']
    yy=np.linspace(220,260,32);xx=320+(yy-215)*1.1;fit=np.polyfit(yy,xx,2)
    r.update(detection_mode='SINGLE_INFERRED_CENTER',confidence=.3,center_x_px=320.,left=None,
        right=dict(polynomial_x_of_y_px=fit.tolist(),support_y_px=[220,260],points_px=np.column_stack((xx,yy)).tolist()))
    assert combine_evidence(r,e,p.params)['action']=='REJECT_CLOSED_MARK'
    e=copy.deepcopy(e);e['status']='UNSTABLE'
    assert combine_evidence(r,e,p.params)['action']=='RETAIN_LEGACY'
    e['status']='OK'
    for region in e['marking_regions']:region['edlines_support']=0
    assert combine_evidence(r,e,p.params)['action']!='REJECT_CLOSED_MARK'


def test_edlines_temporal_evidence_expires_on_missing_image_content():
    p=pipeline();p.process(image());r,_=p.process(image())
    assert any(c['temporal_status']=='CONSISTENT' for c in r['edlines_evidence']['chains'])
    empty,_=p.process(np.zeros_like(image()))
    assert not empty['edlines_evidence']['chains'] and not p.edlines.previous
    returned,_=p.process(image())
    assert all(c['temporal_status']=='NEW_OBSERVATION' for c in returned['edlines_evidence']['chains'])


def test_normal_distance_corrects_oblique_parallel_lane_width():
    s=np.linspace(2,20,100);left=np.column_stack((s,.25*s+1.5));right=np.column_stack((s,.25*s-1.5))
    values,positions,reason=normal_widths(left,right)
    assert not reason and len(values)>=6
    assert np.allclose(values,3/math.sqrt(1+.25**2),atol=1e-8)
    assert np.all(np.array(positions)>=2) and np.all(np.array(positions)<=20)


def test_curved_concentric_boundaries_have_consistent_normal_width():
    theta=np.linspace(-.2,.2,200);radius=20.;half=1.5
    left=np.column_stack((8+(radius-half)*np.sin(theta),radius-(radius-half)*np.cos(theta)))
    right=np.column_stack((8+(radius+half)*np.sin(theta),radius-(radius+half)*np.cos(theta)))
    widths,_,reason=normal_widths(left,right)
    assert not reason and np.allclose(widths,3,atol=.025)


def test_nonoverlapping_or_folded_boundaries_never_extrapolate_width():
    widths,_,reason=normal_widths([[1,1],[2,1],[3,1]],[[5,-1],[6,-1],[7,-1]])
    assert not widths and reason=='SHORT_COMMON_GROUND_SUPPORT'
    widths,_,reason=normal_widths([[1,1],[3,1],[2,1]],[[1,-1],[2,-1],[3,-1]])
    assert not widths and reason=='NONMONOTONIC_GROUND_BOUNDARY'


def test_uncalibrated_and_single_inferred_widths_are_never_metric_measurements():
    p=pipeline();r,_=p.process(image());validator=LaneGeometryValidator()
    r['ground_boundaries_base_m']={'left':[[2,1.5,0],[5,1.5,0],[10,1.5,0]],'right':[[2,-1.5,0],[5,-1.5,0],[10,-1.5,0]]}
    result=validator.validate(r,p.bev,p.params)
    assert result['metric_width_m'] is None and result['metric_profile_m']==[]
    r['right']=None;result=validator.validate(r,p.bev,p.params)
    assert result['status']=='INSUFFICIENT_OBSERVED_PAIR' and not result['default_width_used']


def test_verified_synthetic_fixture_allows_only_geometric_normal_width():
    p=pipeline();r,_=p.process(image());p.bev=GroundBEV(calibration(),allow_synthetic=True)
    r.update(bev_status='VALID',calibration_verified=True,ground_boundaries_base_m={
        'left':[[2,1.5,0],[5,1.5,0],[10,1.5,0]],'right':[[2,-1.5,0],[5,-1.5,0],[10,-1.5,0]]})
    result=LaneGeometryValidator().validate(r,p.bev,p.params)
    assert result['status']=='METRIC_GEOMETRY_CONSISTENT' and result['metric_authorized']
    assert result['metric_width_m']==pytest.approx(3)
    assert result['scope']=='GEOMETRY_ONLY_NOT_LANE_IDENTITY'
    r['ground_boundaries_base_m']['right']=[[2,4,0],[5,4,0],[10,4,0]]
    rejected=LaneGeometryValidator().validate(r,p.bev,p.params)
    assert not rejected['metric_authorized'] and rejected['metric_width_m'] is None


def test_crossing_boundaries_fail_relative_geometry_without_default_width():
    p=pipeline();r,_=p.process(image());r['right']['polynomial_x_of_y_px']=r['left']['polynomial_x_of_y_px']
    result=LaneGeometryValidator().validate(r,p.bev,p.params)
    assert result['status']=='RELATIVE_PIXEL_INCONSISTENT' and 'CROSSING_BOUNDARIES' in result['reasons']


@pytest.mark.parametrize('params',[{'edlines_max_segments':500},{'edlines_min_length_px_640':0},{'lane_geometry_min_width_m':9,'lane_geometry_max_width_m':8}])
def test_invalid_edlines_and_width_budgets(params):
    with pytest.raises(ValueError):LanePipeline(dict(KCITY,**params))


def test_fused_closed_mark_rejection_clears_main_geometry_and_temporal_priors():
    p=pipeline();p.process(np.zeros((480,640,3),np.uint8))
    yy=np.linspace(220,260,32);xx=320+(yy-215)*1.1;fit=np.polyfit(yy,xx,2)
    def weak_legacy_observation(*args):
        p.tracker.debug=dict(reason='weak single mark',left=None,right=fit,right_support=(220.,260.),
            left_support=None,low=220.,high=260.,effective_y=240.,width=280.,components={},candidates=[],
            stage_counts={},requested_y=259.,rejected=[],selected_bases=[])
        return 0.,.3,320.,240.
    p.tracker.detect=weak_legacy_observation
    r,_=p.process(image('diamond'))
    assert r['edlines_comparison']['action']=='REJECT_CLOSED_MARK'
    assert r['edlines_comparison']['legacy_result']['right'] is not None
    assert r['left'] is None and r['right'] is None and r['center_x_px'] is None
    assert r['raw_center_x_px'] is None and r['confidence']==0
    assert not r['ground_boundaries_base_m'] and r['lane_width_m'] is None
    assert not p.stabilizer.previous and p.tracker.previous is None


def test_pipeline_metric_width_uses_normal_validation_only_with_valid_fixture():
    p=pipeline();p.bev=GroundBEV(calibration(),allow_synthetic=True)
    im=np.full((480,640,3),55,np.uint8)
    cv2.line(im,(300,260),(234,326),(20,220,240),7)
    cv2.line(im,(340,260),(406,326),(230,230,230),7)
    r,_=p.process(im,frame_id='test_camera')
    assert r['lane_width_validation']['status']=='METRIC_GEOMETRY_CONSISTENT'
    assert r['lane_width_m']==pytest.approx(3.,abs=.15) and r['lane_width_validated']
    assert 'NORMAL_INTERSECTIONS' in r['lane_width_definition']['meters']
    assert 'lane_width_at_forward_m' not in r and r['lane_width_measurement_support_forward_m'] is not None
    assert not r['road_boundary_verified'] and r['center_error_m'] is None


def test_edlines_coordinates_scale_to_original_resolution_and_current_roi():
    p=pipeline();im=cv2.resize(image(),(1280,960));r,_=p.process(im)
    assert r['detection_mode']=='PAIR' and r['edlines_evidence']['status']=='OK'
    polygon=np.asarray(r['roi_diagnostics']['polygon_px'],np.float32)
    for segment in r['edlines_evidence']['segments']:
        for x,y in segment['points_px']:
            assert 0<=x<1280 and 0<=y<960
            assert cv2.pointPolygonTest(polygon,(x,y),False)>=0
    assert r['edlines_comparison']['side_comparison']['left']['status']=='AGREES'
    assert r['lane_width_m'] is None
