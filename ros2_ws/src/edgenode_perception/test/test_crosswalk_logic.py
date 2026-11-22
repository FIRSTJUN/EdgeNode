import cv2
import numpy as np
import pytest
from edgenode_perception.crosswalk_logic import CrosswalkConfig,CrosswalkStability,detect_crosswalk,estimate_distance


def image(ys=(230,270,310)):
    frame=np.zeros((480,640,3),np.uint8)
    for y in ys:cv2.rectangle(frame,(180,y),(460,y+8),(255,255,255),-1)
    return frame


def test_three_parallel_stripes_detected_and_nominal_distance_available():
    r=detect_crosswalk(image())
    assert r['detected'] and len(r['stripes'])>=3 and r['score']>=.8
    assert r['nearest_stripe_y']>=318 and 0<r['distance_m']<40
    assert not r['distance_calibrated']


@pytest.mark.parametrize('ys',[(270,), (230,270),(225,240,325)])
def test_single_stopline_two_lines_and_irregular_spacing_rejected(ys):
    assert not detect_crosswalk(image(ys))['detected']


def test_lane_boundaries_letter_fragments_and_white_hood_rejected():
    frame=np.zeros((480,640,3),np.uint8)
    cv2.line(frame,(220,220),(240,345),(255,255,255),8)
    cv2.line(frame,(420,220),(400,345),(255,255,255),8)
    assert not detect_crosswalk(frame)['detected']
    frame[:]=0;cv2.putText(frame,'STOP',(220,300),cv2.FONT_HERSHEY_SIMPLEX,1.5,(255,255,255),5)
    assert not detect_crosswalk(frame)['detected']
    frame[:]=0;cv2.rectangle(frame,(150,260),(500,400),(255,255,255),-1)
    assert not detect_crosswalk(frame)['detected']


def test_slanted_or_off_center_stripes_rejected():
    frame=np.zeros((480,640,3),np.uint8)
    for y in (230,270,310):
        poly=cv2.boxPoints(((320.,float(y)),(200.,8.),30.))
        cv2.fillPoly(frame,[poly.astype(np.int32)],(255,255,255))
    assert not detect_crosswalk(frame)['detected']
    frame[:]=0
    for y in (230,270,310):cv2.rectangle(frame,(130,y),(245,y+8),(255,255,255),-1)
    assert not detect_crosswalk(frame)['detected']


def test_stability_requires_distinct_frames_duration_and_continuity():
    cfg=CrosswalkConfig();s=CrosswalkStability();r=detect_crosswalk(image())
    assert not s.update(r,1_000_000_000,cfg)
    assert not s.update(r,1_000_000_000,cfg)
    assert not s.update(r,1_150_000_000,cfg)
    assert s.update(r,1_300_000_000,cfg)
    miss=detect_crosswalk(image(()));assert not s.update(miss,1_450_000_000,cfg)
    assert not s.update(r,1_600_000_000,cfg)
    assert not s.update(r,2_600_000_000,cfg)


def test_ground_plane_approximation_distance_decreases_toward_image_bottom():
    cfg=CrosswalkConfig()
    assert estimate_distance(300,640,480,cfg)>estimate_distance(340,640,480,cfg)
    assert estimate_distance(0,640,480,cfg) is None


def test_minimum_stripes_cannot_be_configured_as_one():
    with pytest.raises(ValueError):CrosswalkConfig(crosswalk_min_stripes=1).validate()


def test_perspective_zebra_pieces_across_road_row():
    frame=np.zeros((480,640,3),np.uint8)
    for x in (225,300,375):cv2.rectangle(frame,(x-18,272),(x+18,280),(255,255,255),-1)
    r=detect_crosswalk(frame)
    assert r['detected'] and len(r['stripes'])>=3
    # Three fragments with incompatible row alignment are not a crosswalk.
    frame[:]=0
    for x,y in ((225,240),(300,270),(375,310)):cv2.rectangle(frame,(x-18,y),(x+18,y+8),(255,255,255),-1)
    assert not detect_crosswalk(frame)['detected']


def test_saved_morai_crosswalk_and_crosswalkless_road():
    from pathlib import Path
    root=Path(__file__).resolve().parents[4]
    positive=root/'local_data/drive_diagnostics/traffic_association_20261108/live_evidence/camera_1794109224511000000_1053.compressed'
    negative=root/'local_data/drive_diagnostics/traffic_light_20261108/camera_smoke/camera.jpg'
    if not positive.exists() or not negative.exists():pytest.skip('Local recorded MORAI images not installed')
    for p,expected in ((positive,True),(negative,False)):
        frame=cv2.imdecode(np.frombuffer(p.read_bytes(),np.uint8),cv2.IMREAD_COLOR)
        assert detect_crosswalk(frame)['detected'] is expected
