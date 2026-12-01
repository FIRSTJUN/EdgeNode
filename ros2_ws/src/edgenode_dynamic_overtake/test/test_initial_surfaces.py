"""Resolve fully supported passenger faces before the first persistent ID."""
from types import SimpleNamespace
import numpy as np
import pytest
from edgenode_dynamic_overtake.vehicle_observation import vehicle_observation
from edgenode_dynamic_overtake.view_tracker import ViewConsistentTracker
from edgenode_dynamic_overtake.road_kinematics import RoadObstacleTracking
from edgenode_dynamic_tracking.kinematics import Observation


def rect(x0,x1,y0,y1):
    return ((x0,y0),((x0+x1)/2,y0),(x1,y0),(x1,(y0+y1)/2),
            (x1,y1),((x0+x1)/2,y1),(x0,y1),(x0,(y0+y1)/2))


def matcher():
    return SimpleNamespace(links=[dict(idx=str(y),points=[(0.,y,0.),(100.,y,0.)],_bbox=(0.,y-2.,100.,y+2.)) for y in (0.,3.8)],bbox_candidate=lambda *args:True)


def test_full_transverse_face_does_not_jump_with_near_square_patch_span():
    centers=[]
    for span in (1.7,1.8,1.9):
        part=rect(20.,20.+span,-.9,.9)
        fitted,debug=vehicle_observation(Observation((20.+span/2,0.),(part,)),(0.,0.,0.),matcher())
        assert len(fitted.point_axes)==2
        centers.append(fitted.center_xy)
    assert all(x==pytest.approx((22.465,0.)) for x in centers)


def test_small_transverse_patch_keeps_unobserved_longitudinal_interval():
    part=rect(20.,21.9,-.5,.5)
    fitted,debug=vehicle_observation(Observation((20.95,0.),(part,)),(0.,0.,0.),matcher())
    assert debug['view_constraints'][0]['kind']=='VISIBLE_SUPPORT_INTERVAL'
    assert any(abs(axis[0])>.99 for axis,lo,hi in fitted.interval_axes)


def test_oversized_raw_support_stays_static_collision_not_passenger_track():
    part=rect(20.,28.,-4.,4.)
    raw=Observation((24.,0.),(part,))
    fitted,debug=vehicle_observation(raw,(0.,0.,0.),matcher())
    assert fitted is None
    assert debug['reason']=='D_RAW_SUPPORT_EXCEEDS_PASSENGER_BODY'
    assert debug['raw_collision_solids_unchanged'] is True
    assert raw.footprints==(part,)


def test_initial_measured_body_components_merge_but_adjacent_vehicle_does_not():
    tracker=ViewConsistentTracker.__new__(ViewConsistentTracker)
    tracker.matcher=matcher();tracker.filter=RoadObstacleTracking(heading_provider=lambda p:0.)
    tracker.length_prior=4.93;tracker.width_prior=2.12;tracker.reset()
    parts=[rect(20.,21.9,-.9,.9),rect(20.1,21.95,-.9,.9),rect(20.,21.9,2.9,4.7)]
    frame=dict(status=dict(source_stamp_ns=1_000_000_000),points=[p for part in parts for p in part],objects=[dict(center_xy=np.mean(part,axis=0).tolist(),footprint_indices=[i],point_count=50) for i,part in enumerate(parts)])
    tracker.update(frame,(0.,0.,0.))
    assert len(tracker.filter.tracks)==2
    first,other=tracker.filter.tracks.values()
    assert len(first.observation.footprints)==2 and len(other.observation.footprints)==1
    assert abs(first.state[1]-other.state[1])>3.
