"""Synthetic geometry/policy tests, not real MORAI approval evidence."""
import hashlib
import json
import math
import pytest
from edgenode_perception.morai_trial import TrialPolicy, preview_paths, validate_stage_two


def path(length=40):
    return [(float(i), 0.) for i in range(length+1)]


def test_unknown_is_never_clear():
    result = TrialPolicy().evaluate({}, path(), (0.,0.), 1., True)
    assert result['target_speed_kmh'] == 0
    assert not result['actuation_enabled']
    assert 'TTC_OR_RISK_UNKNOWN' in result['rejection_reasons']
    assert not result['avoidance_available']


def test_left_right_return_smoothly_but_are_unapproved():
    result = preview_paths(path())
    for side, sign in [('left',1), ('right',-1)]:
        points = result[side]['points']
        assert points[0] == [0., 0.] and points[-1] == [40.,0.]
        assert sign*points[len(points)//2][1] == pytest.approx(1.8)
        assert abs(points[1][1]) < .001
        assert result[side]['approved'] is False
        assert max(abs(y) for x,y in points) < 2.


def test_tight_geometry_is_rejected():
    result = preview_paths(path(5))
    assert not result['left']['points']
    assert result['left']['geometry_reason'] == 'STEERING_LIMIT'


@pytest.mark.parametrize('motion,reason',[('MOVING','MOVING_CROSSING_STOP'), ('UNKNOWN','MOVING_CROSSING_STOP'), ('STATIONARY','STATIONARY_PATH_BLOCKED')])
def test_motion_and_unknown_stop(motion,reason):
    diag = dict(tracks=[dict(observed_map_xy_m=[20.,0.],uncertainty_m=.5,pedestrian_risk=dict(path_conflict=True,motion=motion))])
    r=TrialPolicy().evaluate(diag, path(), (0.,0.), 0., True)
    assert reason in r['rejection_reasons'] and r['target_speed_kmh']==0
    if motion != 'STATIONARY':
        assert not r['candidates']


def test_missing_frames_cannot_release_hold_even_after_long_delay():
    policy=TrialPolicy()
    for t in range(100):
        r=policy.evaluate({}, [], (0.,0.), t, False)
        assert r['state']=='STOP_HOLD' and r['target_speed_kmh']==0


def test_flags_cannot_approve_road_or_remove_deviation_limit():
    d=dict(calibration_verified=True,validation=dict(risk_ready=True),pedestrian_risk_evaluation_status='VALID',road_verified=True)
    r=TrialPolicy().evaluate(d,path(),(0.,3.),1.,True)
    assert 'ROAD_BOUNDARY_AND_OCCUPANCY_UNVERIFIED' in r['rejection_reasons']
    assert 'PATH_DEVIATION_LIMIT' in r['rejection_reasons']
    assert r['target_speed_kmh']==0


def test_bad_geometry():
    with pytest.raises(ValueError):
        preview_paths([(math.nan,0.)]*5)


def test_stage_two_requires_real_record_shape_and_hash(tmp_path):
    assert not validate_stage_two('')
    log=tmp_path/'log.jsonl'
    row=dict(stage=1,actuation_enabled=False,target_speed_kmh=0,state='STOP_HOLD',ego_stopped_valid=True)
    log.write_text('\n'.join(json.dumps(row) for _ in range(10)))
    manifest=tmp_path/'review.json'
    record=dict(schema=1,stage=1,reviewed=True,reviewer='synthetic test',scope='ISOLATED_MORAI_STOP_SINK',log_path='log.jsonl',sha256=hashlib.sha256(log.read_bytes()).hexdigest())
    manifest.write_text(json.dumps(record))
    assert validate_stage_two(manifest)
    log.write_text('changed')
    assert not validate_stage_two(manifest)


def test_stage_two_rejects_moving_ego_record(tmp_path):
    log=tmp_path/'log'
    log.write_text('\n'.join(json.dumps(dict(stage=1,actuation_enabled=False,target_speed_kmh=0,state='STOP_HOLD',ego_stopped_valid=False)) for _ in range(10)))
    manifest=tmp_path/'review'
    manifest.write_text(json.dumps(dict(schema=1,stage=1,reviewed=True,reviewer='test',scope='ISOLATED_MORAI_STOP_SINK',log_path='log',sha256=hashlib.sha256(log.read_bytes()).hexdigest())))
    assert not validate_stage_two(manifest)


def test_known_occupant_rejects_both_preview_paths():
    r=preview_paths(path(),[dict(observed_map_xy_m=[20.,0.],uncertainty_m=.5)])
    assert all(c['reason']=='KNOWN_OBSTACLE_COLLISION' and not c['approved'] for c in r.values())
