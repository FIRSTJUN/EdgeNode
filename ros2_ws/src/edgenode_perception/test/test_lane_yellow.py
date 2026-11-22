"""Color recovery must retain geometry, uncertainty and shadow boundaries."""
import cv2
import numpy as np
from edgenode_perception.lane_pipeline import LanePipeline,KCITY


def scene():
    im=np.full((480,640,3),110,np.uint8)
    cv2.line(im,(240,215),(130,340),(20,160,190),7)
    cv2.line(im,(400,215),(510,340),(230,230,230),7)
    return im


def test_dim_yellow_recovers_with_bilateral_ridge_and_no_semantic_permission():
    r,_=LanePipeline().process(scene())
    assert r['left'] is not None and r['right'] is not None
    assert r['bus_lane_status']=='UNKNOWN' and r['lane_change_permission']=='UNKNOWN'
    assert not r['actuation_enabled']
    assert any(c['yellow_fraction']>.6 for c in r['candidate_decisions'])


def test_single_center_is_inferred_and_low_confidence_is_unknown():
    im=scene();im[:,:320]=110
    r,_=LanePipeline().process(im)
    assert r['left'] is None and r['right']['observed']
    assert r['observed_center_x_px'] is None
    assert r['inferred_center_x_px'] is not None and r['lane_status']=='UNKNOWN'


def test_yellow_filled_pavement_is_rejected():
    im=np.full((480,640,3),110,np.uint8)
    cv2.rectangle(im,(0,210),(280,345),(20,160,190),-1)
    r,_=LanePipeline().process(im)
    assert r['left'] is None and r['right'] is None


def test_white_path_identical_when_color_disabled():
    im=scene();im[:,:320]=110
    a,_=LanePipeline().process(im)
    b,_=LanePipeline(dict(KCITY,yellow_mask_enabled=False)).process(im)
    assert a['right']==b['right'] and a['confidence']==b['confidence']
