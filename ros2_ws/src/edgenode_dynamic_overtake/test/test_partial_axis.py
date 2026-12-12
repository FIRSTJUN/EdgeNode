"""A bounded hidden position is not a directly measured position or velocity."""
import numpy as np
import pytest
from edgenode_dynamic_overtake.road_kinematics import RoadObstacleTracking
from edgenode_dynamic_overtake.vehicle_observation import PartialVehicleObservation
from edgenode_dynamic_tracking.kinematics import Observation


def side(x,y=0.):
    return PartialVehicleObservation((x,y),(),None,4.93,2.12,
        ((0.,1.),),(((1.,0.),x-2.,x+2.),))


def test_moving_interval_bounds_cannot_create_motion_or_precise_hidden_position():
    tracker=RoadObstacleTracking(heading_provider=lambda p:0.)
    for i in range(21):
        tracker.update(1_000_000_000+i*100_000_000,[side(20.+.3*i)])
    assert list(tracker.tracks)==[1]
    track=tracker.tracks[1]
    assert track.state[0]==pytest.approx(20.) and track.state[2]==pytest.approx(0.)
    assert track.motion=='UNKNOWN' and not track.history
    assert track.covariance[0,0]>4. and np.linalg.eigvalsh(track.covariance).min()>0.


def test_newly_visible_face_uses_retained_uncertainty_to_preserve_identity():
    tracker=RoadObstacleTracking(heading_provider=lambda p:0.)
    for i in range(21):tracker.update(1_000_000_000+i*100_000_000,[side(20.+.3*i)])
    assert abs(tracker.tracks[1].state[0]-26.3)>3.
    tracker.update(3_100_000_000,[Observation((26.3,0.),(),model_length_m=4.93,model_width_m=2.12)])
    assert list(tracker.tracks)==[1] and tracker.tracks[1].observed_ns==3_100_000_000
    assert tracker.tracks[1].state[0]==pytest.approx(26.3,abs=.05)


def test_two_adjacent_vehicles_remain_separate_during_partial_to_face_transition():
    tracker=RoadObstacleTracking(heading_provider=lambda p:0.)
    for i in range(21):tracker.update(1_000_000_000+i*100_000_000,[side(20.+.3*i,0.),side(20.+.3*i,3.8)])
    tracker.update(3_100_000_000,[Observation((26.3,3.8),()),Observation((26.3,0.),())])
    assert list(tracker.tracks)==[1,2]
    assert tracker.tracks[1].state[1]==pytest.approx(0.,abs=.01)
    assert tracker.tracks[2].state[1]==pytest.approx(3.8,abs=.01)
    assert all(t.observed_ns==3_100_000_000 for t in tracker.tracks.values())


def test_direct_position_outlier_still_fails_original_covariance_gate():
    tracker=RoadObstacleTracking()
    tracker.update(1_000_000_000,[Observation((20.,0.),())])
    tracker.update(1_100_000_000,[Observation((24.,0.),())])
    assert list(tracker.tracks)==[1,2]
    assert tracker.tracks[1].observed_ns==1_000_000_000
