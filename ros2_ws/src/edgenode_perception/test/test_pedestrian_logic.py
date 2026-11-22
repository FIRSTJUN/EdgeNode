import math
import numpy as np
import pytest
from edgenode_perception.pedestrian_logic import Track, Tracker, SafetyGate, clusters, avoidance_candidate

PATH = [(float(x), 0.) for x in range(61)]


def assess(gate, objects=(), now=10., fresh=True, braking=2.):
    return gate.evaluate(objects, PATH, (0., 0.), 5., 8., now,
                         fresh=fresh, braking_decel=braking)


def ready():
    g = SafetyGate()
    assess(g, now=0.)
    assess(g, now=2.1)
    assert not g.hold
    return g


def test_roadside_stationary():
    result = assess(ready(), [Track(1, 10., 6., .4, 10.)])
    assert not result['risk'] and result['speed_cap_mps'] == 8.


def test_crossing_pedestrian():
    result = assess(ready(), [Track(1, 12., 5., .4, 10., vy=-2., pedestrian=True)])
    assert result['risk'] and result['speed_cap_mps'] < 8.


def test_stops_in_front():
    result = assess(ready(), [Track(1, 6., 0., .4, 10.)])
    assert result['speed_cap_mps'] == 0. and result['stop_hold']
    assert result['can_stop'] is False


def test_clear_requires_dwell():
    g = ready()
    assess(g, [Track(1, 6., 0., .4, 10.)])
    assert assess(g, now=10.1)['stop_hold']
    assert assess(g, now=11.)['stop_hold']
    assert not assess(g, now=12.2)['stop_hold']


def test_missed_frames_preserve_track_and_hold():
    tracker = Tracker()
    tracker.update([(6., 0., .4, False)], 10.)
    tracks = tracker.update([], 10.1)
    assert len(tracks) == 1
    assert assess(ready(), tracks, now=10.1)['stop_hold']


def test_unconfirmed_lidar_still_hazard():
    result = assess(ready(), [Track(1, 6., 0., .4, 10., pedestrian=False)])
    assert result['risk'] and result['stop_hold']


def test_sensor_outage_never_releases():
    g = ready()
    assert assess(g, fresh=False)['stop_hold']
    assert assess(g, fresh=False, now=100.)['speed_cap_mps'] == 0.
    assert assess(g, now=100.1)['stop_hold']


def test_insufficient_space():
    candidate, reason = avoidance_candidate(PATH, [], offset=1., corridor_check=lambda *args: False)
    assert candidate is None and reason == 'INSUFFICIENT_SPACE'


def test_steering_limit():
    candidate, reason = avoidance_candidate([(x*.1, 0.) for x in range(61)], [],
                                             offset=2., corridor_check=lambda *args: True)
    assert candidate is None and reason == 'STEERING_LIMIT'


def test_candidate_returns_to_reference():
    candidate, reason = avoidance_candidate(PATH, [], offset=1., corridor_check=lambda *args: True)
    assert reason == 'OFFLINE_CANDIDATE_ONLY'
    assert candidate[0] == list(PATH[0]) and candidate[-1] == list(PATH[-1])
    assert abs(candidate[1][1]) < .001


def test_moving_bypass_rejected():
    t = Track(1, 20., 0., .4, 10., vx=1., uncertainty=.3, hits=4)
    assert avoidance_candidate(PATH, [t], offset=1., corridor_check=lambda *args: True)[1] == 'MOVING_OR_UNCERTAIN_OBJECT'


def test_unverified_corridor_and_braking():
    assert avoidance_candidate(PATH, [], offset=1.)[0] is None
    assert assess(ready(), braking=None)['reason'] == 'BRAKING_UNVERIFIED'


def test_clusters_remove_ground_self_and_nan():
    points = [[8.+i*.02, 0., .1+i*.01] for i in range(10)]
    points += [[0., 0., 0.], [10., 0., -2.], [math.nan, 0., 1.]]
    objects = clusters(points)
    assert len(objects) == 1 and objects[0]['center'][0] > 7.


def test_tracking_velocity_and_timestamp_rejection():
    tr = Tracker()
    tr.update([(10., 0., .4, False)], 1.)
    t = tr.update([(10., .2, .4, True)], 1.1)[0]
    assert t.id == 1 and t.vy == pytest.approx(2.)
    with pytest.raises(ValueError):
        tr.update([], 1.)


def test_planning_cap_is_never_increased():
    g = ready()
    result = g.evaluate([], PATH, (0., 0.), 1., .5, 10., fresh=True, braking_decel=2.)
    assert result['speed_cap_mps'] <= .5


def test_invalid_path_stops():
    result = SafetyGate().evaluate([], [(math.nan, 0.), (1., 0.)], (0., 0.), 1., 2., 10., fresh=True, braking_decel=2.)
    assert result['speed_cap_mps'] == 0.


def test_future_direction_change_envelope():
    result = assess(ready(), [Track(1, 10., 2.8, .4, 10., uncertainty=1.5)])
    assert result['risk']


def test_point_budget():
    with pytest.raises(ValueError):
        clusters(np.zeros((120001, 3)))
