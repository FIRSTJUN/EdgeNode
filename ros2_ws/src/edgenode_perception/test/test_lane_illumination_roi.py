"""Lighting, road envelope and bounded reacquisition regression cases."""
import cv2
import numpy as np
import pytest
from edgenode_perception.lane_pipeline import KCITY,LanePipeline
from edgenode_perception.lane_roi import DynamicLaneROI


def scene(scale=1.,shadow=False):
    im=np.full((480,640,3),75,np.uint8)
    cv2.line(im,(225,195),(130,326),(20,180,210),9)
    cv2.line(im,(415,195),(510,326),(235,235,235),9)
    if shadow:im[245:285]=(im[245:285].astype(float)*.45).astype(np.uint8)
    return np.clip(im.astype(float)*scale,0,255).astype(np.uint8)


def improved(**kw):return LanePipeline(dict(KCITY,illumination_enabled=True,dynamic_roi_enabled=True,**kw))


@pytest.mark.parametrize('scale',[.45,.7,1.,1.3])
def test_lighting_has_observed_paint_without_actuation(scale):
    r,_=improved().process(scene(scale))
    assert r['left'] is not None and r['right'] is not None
    assert r['center_source']=='OBSERVED_PAIR' and not r['actuation_enabled']


def test_shadow_continuity_and_uniform_bright_road():
    r,_=improved().process(scene(shadow=True))
    assert r['left'] is not None and r['right'] is not None
    for value in (35,170,240):
        r,_=improved().process(np.full((480,640,3),value,np.uint8))
        assert r['left'] is None and r['right'] is None


def test_text_and_nonroad_do_not_create_pair():
    im=np.full((480,640,3),80,np.uint8)
    cv2.putText(im,'STOP 50',(100,280),cv2.FONT_HERSHEY_SIMPLEX,1.5,(255,255,255),4)
    cv2.rectangle(im,(0,0),(639,180),(255,255,255),-1)
    cv2.rectangle(im,(0,340),(639,479),(255,255,255),-1)
    r,_=improved().process(im)
    assert r['detection_mode']!='PAIR'


def test_loss_never_replays_old_boundaries_and_expires_prior():
    pipe=improved();pipe.process(scene())
    for _ in range(15):
        r,_=pipe.process(np.zeros((480,640,3),np.uint8))
        assert r['left'] is None and r['right'] is None and r['center_x_px'] is None
    assert pipe.tracker.previous is None and pipe.tracker.width_fit is None


def test_roi_scales_and_reacquires_with_bounded_step():
    params=dict(KCITY,dynamic_roi_enabled=True)
    roi=DynamicLaneROI();roi.parameters(params)
    roi.observed=(.4,.6)
    previous=roi.bounds.copy()
    for _ in range(12):
        roi.parameters(params)
        assert np.max(np.abs(roi.bounds-previous))<=params['roi_max_step_ratio']+1e-9
        previous=roi.bounds.copy()
    roi.observed=None;roi.misses=1;roi.parameters(params)
    assert roi.bounds[0]<previous[0] and roi.bounds[1]>previous[1]
    pipe=improved();a,_=pipe.process(scene());b,_=pipe.process(cv2.resize(scene(),(1280,960)))
    assert np.allclose(np.array(a['roi_diagnostics']['polygon_px'])*2,b['roi_diagnostics']['polygon_px'],atol=1)
    assert pipe.frame_index==1


@pytest.mark.parametrize('kw',[{'roi_safe_bottom_ratio':.3},{'roi_max_step_ratio':0.},{'roi_reset_after_misses':0}])
def test_invalid_roi_parameters(kw):
    with pytest.raises(ValueError):improved(**kw)
