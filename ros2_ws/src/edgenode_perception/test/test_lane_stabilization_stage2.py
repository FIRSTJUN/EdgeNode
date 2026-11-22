"""Raw evidence remains inspectable, while bounded temporal fitting never coasts."""
import cv2
import numpy as np
from edgenode_perception.lane_pipeline import LanePipeline,KCITY


def road(shift=0):
    im=np.full((480,640,3),75,np.uint8)
    cv2.line(im,(225+shift,210),(130+shift,325),(20,180,210),9)
    cv2.line(im,(415+shift,210),(510+shift,325),(235,235,235),9)
    return im


def pipeline():return LanePipeline(dict(KCITY,illumination_enabled=True,dynamic_roi_enabled=True,stabilization_enabled=True,bev_enabled=True))


def test_temporal_filter_reduces_small_jitter_keeps_raw_and_never_coasts():
    p=pipeline();raw=[];filtered=[];applied=[]
    for shift in [0,1,0,-1,0,1,0,-1]:
        r,_=p.process(road(shift));assert r['detection_mode']=='PAIR'
        raw.append(r['raw_center_x_px']);filtered.append(r['center_x_px'])
        applied.append(any(r[s]['temporal_filter_applied'] for s in ('left','right')))
        for side in ('left','right'):
            assert r[side]['raw_points_px'] and r[side]['observed']
            lo,hi=r[side]['support_y_px']
            assert all(lo<=point[1]<=hi for point in r[side]['points_px'])
    assert any(applied)
    assert np.median(np.abs(np.diff(filtered)))<np.median(np.abs(np.diff(raw)))
    for _ in range(20):
        r,_=p.process(np.zeros_like(road()))
        assert r['left'] is None and r['right'] is None and r['center_x_px'] is None
        assert not p.stabilizer.previous
    recovered,_=p.process(road())
    assert all(not recovered[s]['temporal_filter_applied'] for s in ('left','right'))


def test_large_current_motion_is_not_hidden_by_previous_lane():
    p=pipeline();p.process(road());moved,_=p.process(road(35))
    assert moved['detection_mode']=='PAIR'
    assert all(not moved[s]['temporal_filter_applied'] for s in ('left','right'))
    assert moved['raw_center_x_px']==moved['center_x_px']


def test_highly_curling_ridge_is_not_approved_as_lane_pair():
    im=np.full((480,640,3),65,np.uint8)
    yy=np.arange(210,325);xx=350+.07*(yy-265)**2
    cv2.polylines(im,[np.column_stack((xx,yy)).astype(np.int32)],False,(240,240,240),7)
    r,_=pipeline().process(im)
    assert r['detection_mode']!='PAIR'
    assert r['lane_status']=='UNKNOWN'


def test_bright_one_sided_pavement_and_road_text_do_not_create_confirmed_pair():
    for kind in ('pavement','text'):
        im=np.full((480,640,3),70,np.uint8)
        if kind=='pavement':cv2.rectangle(im,(430,200),(639,330),(240,240,240),-1)
        else:cv2.putText(im,'STOP 50',(100,280),cv2.FONT_HERSHEY_SIMPLEX,1.5,(255,255,255),4)
        r,_=pipeline().process(im)
        assert r['lane_status']=='UNKNOWN'
        assert not r['calibration_verified'] and r['lane_width_m'] is None
