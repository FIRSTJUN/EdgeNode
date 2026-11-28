import time
from types import SimpleNamespace

import pytest

from edgenode_dynamic_overtake.planner import DynamicPlanner
from edgenode_planning.dynamic_traffic import following_speed_kmh


REFERENCE = [(0., 0., 0.), (100., 0., 0.)]
POSE = (0., 0., 0.)


def moving_track(**changes):
    value = dict(
        id=7,
        center_xy=[30., 0.],
        usable=True,
        missed=False,
        motion='MOVING',
        road_motion_conditioned=True,
        vehicle_length_model_m=4.93,
    )
    value.update(changes)
    return value


def planner_with_body():
    planner = DynamicPlanner.__new__(DynamicPlanner)
    planner.body = SimpleNamespace(wheelbase_m=2.8, front_overhang_m=.9)
    return planner


def test_time_unproved_lead_uses_current_position_and_zero_assumed_speed():
    planner = planner_with_body()
    track = moving_track(velocity_xy_mps=['not', 'consumed'])
    lead = planner._stationary_time_warmup_lead(
        dict(tracks=[track]), REFERENCE, POSE)
    assert lead['track'] is track
    assert lead['forward_speed_mps'] == 0.
    assert lead['gap_m'] == pytest.approx(30. - 4.93 / 2 - 2.8 - .9)
    assert following_speed_kmh(lead['gap_m'], 0., 20.) == 20.


@pytest.mark.parametrize('change', (
    dict(center_xy=[30., 1.01]),
    dict(center_xy=[-1., 0.]),
    dict(road_motion_conditioned=False),
    dict(usable=False),
    dict(missed=True),
    dict(motion='STATIC'),
))
def test_time_unproved_lead_rejects_non_current_lane_risk(change):
    planner = planner_with_body()
    assert planner._stationary_time_warmup_lead(
        dict(tracks=[moving_track(**change)]), REFERENCE, POSE) is None


def test_plan_keeps_lateral_closed_but_uses_stationary_lead_during_time_warmup():
    planner = planner_with_body()
    source = time.time_ns()
    value = dict(
        ready=True,
        source_stamp_ns=source,
        tracker_session_id='warmup-session',
        tracks=[moving_track()],
    )
    planner.input_admitter = None
    planner.coverage_provider = lambda: {}
    planner.traffic_provider = lambda: value
    planner.dynamic = None
    planner.state = 'NORMAL'
    planner.reported_time_enabled = True
    planner.normal_guard = SimpleNamespace(
        occupancy=SimpleNamespace(vehicles={}))
    captured = {}

    def follow(reference, groups, pose, kwargs, lead=None, reason='',
               native_clear=False):
        captured.update(lead=lead, reason=reason,
                        native_clear=native_clear)
        return 'FOLLOW'

    planner._follow = follow
    result = planner._plan(
        REFERENCE, (), POSE, observation_valid=True,
        motion_authorized=True)
    assert result == 'FOLLOW'
    assert captured['reason'] == 'D_KINEMATIC_TIME_WARMUP'
    assert captured['lead']['track']['id'] == 7
    assert captured['lead']['forward_speed_mps'] == 0.
    proof = planner.dynamic_debug['time_warmup_longitudinal_proof']
    assert proof['raw_velocity_not_used'] is True
    assert proof['current_source_only'] is True
    assert proof['lateral_permission'] is False
    assert proof['entry_permission'] is False


def test_disarmed_time_warmup_does_not_raise_the_existing_blind_cap():
    planner = planner_with_body()
    value = dict(
        ready=True,
        source_stamp_ns=time.time_ns(),
        tracker_session_id='warmup-session',
        tracks=[moving_track()],
    )
    planner.input_admitter = None
    planner.coverage_provider = lambda: {}
    planner.traffic_provider = lambda: value
    planner.dynamic = None
    planner.state = 'NORMAL'
    planner.reported_time_enabled = True
    planner.normal_guard = SimpleNamespace(
        occupancy=SimpleNamespace(vehicles={}))
    captured = {}
    planner._follow = lambda reference, groups, pose, kwargs, lead=None, \
        reason='', native_clear=False: captured.update(lead=lead) or 'FOLLOW'
    assert planner._plan(
        REFERENCE, (), POSE, observation_valid=True,
        motion_authorized=False) == 'FOLLOW'
    assert captured['lead'] is None
    assert 'time_warmup_longitudinal_proof' not in planner.dynamic_debug
