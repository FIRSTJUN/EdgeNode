import time
from types import SimpleNamespace

import pytest

from edgenode_dynamic_overtake.planner import (
    DynamicPlanner,TIME_HOLD_REACQUISITION_SPEED_KMH)
from edgenode_planning.dynamic_traffic import following_speed_kmh


REFERENCE = [(0., 0., 0.), (100., 0., 0.)]
POSE = (0., 0., 0.)
SOURCE = 1_000_000_000


def moving_track(*, source_ns=SOURCE, **changes):
    value = dict(
        id=7,
        center_xy=[30., 0.],
        usable=True,
        missed=False,
        motion='MOVING',
        road_motion_conditioned=True,
        vehicle_length_model_m=4.93,
        vehicle_width_model_m=2.12,
        velocity_xy_mps=[1., 0.],
        observed_ns=source_ns,
        state_source_ns=source_ns,
        source_footprints_raw=[[(27.5, -1.), (32.5, -1.),
                                (32.5, 1.), (27.5, 1.)]],
    )
    value.update(changes)
    return value


def current_value(track, *, source_ns=SOURCE):
    return dict(ready=True, source_stamp_ns=source_ns,
                observation_scene=dict(source_ns=source_ns), tracks=[track])


def planner_with_body():
    planner = DynamicPlanner.__new__(DynamicPlanner)
    planner.body = SimpleNamespace(
        wheelbase_m=2.8, front_overhang_m=.9, width_m=2.12)
    planner.config = SimpleNamespace(
        obstacle_margin_m=.2, tracking_limit_m=.2)
    planner.stationary_body_envelope_enabled = False
    planner.lateral_admission_allowed = True
    return planner


def test_time_unproved_lead_uses_current_position_and_zero_assumed_speed():
    planner = planner_with_body()
    track = moving_track(velocity_xy_mps=['not', 'consumed'])
    lead = planner._stationary_time_warmup_lead(
        current_value(track), REFERENCE, POSE)
    assert lead['track'] is track
    assert lead['forward_speed_mps'] == 0.
    assert lead['gap_m'] == pytest.approx(30. - 4.93 / 2 - 2.8 - .9)
    assert following_speed_kmh(lead['gap_m'], 0., 20.) == 20.


@pytest.mark.parametrize('change', (
    dict(center_xy=[30., 2.13]),
    dict(center_xy=[-1., 0.]),
    dict(road_motion_conditioned=False),
    dict(usable=False),
    dict(missed=True),
    dict(motion='STATIC'),
))
def test_time_unproved_lead_rejects_non_current_lane_risk(change):
    planner = planner_with_body()
    assert planner._stationary_time_warmup_lead(
        current_value(moving_track(**change)), REFERENCE, POSE) is None


@pytest.mark.parametrize('change', (
    dict(observed_ns=SOURCE - 1),
    dict(state_source_ns=SOURCE - 1),
    dict(source_footprints_raw=[]),
))
def test_time_unproved_lead_requires_current_source_body_support(change):
    planner = planner_with_body()
    assert planner._stationary_time_warmup_lead(
        current_value(moving_track(**change)), REFERENCE, POSE) is None


@pytest.mark.parametrize('value', (
    dict(ready=False, source_stamp_ns=SOURCE,
         observation_scene=dict(source_ns=SOURCE)),
    dict(ready=True, source_stamp_ns=SOURCE,
         observation_scene=dict(source_ns=SOURCE - 1)),
))
def test_time_unproved_lead_requires_coherent_ready_source(value):
    planner = planner_with_body()
    value = dict(value, tracks=[moving_track()])
    assert planner._stationary_time_warmup_lead(
        value, REFERENCE, POSE) is None


def test_clipped_face_center_is_a_conservative_lead_but_adjacent_lane_is_not():
    planner = planner_with_body()
    clipped = moving_track(center_xy=[30., 1.66])
    adjacent = moving_track(center_xy=[30., 3.5])

    warmup = planner._stationary_time_warmup_lead(
        current_value(clipped), REFERENCE, POSE)
    measured = planner._lead(dict(tracks=[clipped]), REFERENCE, POSE)

    assert warmup['track'] is clipped
    assert measured['track'] is clipped
    assert planner._stationary_time_warmup_lead(
        current_value(adjacent), REFERENCE, POSE) is None
    assert planner._lead(dict(tracks=[adjacent]), REFERENCE, POSE) is None


def test_plan_keeps_lateral_closed_but_uses_stationary_lead_during_time_warmup():
    planner = planner_with_body()
    source = time.time_ns()
    value = dict(
        ready=True,
        source_stamp_ns=source,
        observation_scene=dict(source_ns=source),
        tracker_session_id='warmup-session',
        tracks=[moving_track(source_ns=source)],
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
               native_clear=False, normal_clear=False):
        captured.update(lead=lead, reason=reason,
                        native_clear=native_clear,
                        normal_clear=normal_clear)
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


def test_plan_keeps_continuation_lateral_closed_until_native_time_reacquired(
        monkeypatch):
    planner = planner_with_body()
    source = time.time_ns()
    track = moving_track(source_ns=source, frames=30,
                         motion_sigma_mps=.1)
    value = dict(
        ready=True, source_stamp_ns=source,
        observation_scene=dict(source_ns=source),
        tracker_session_id='reacquisition-session', tracks=[track],
        kinematic_time={'low_speed_continuation': {
            'basis':'BOUNDED_LOW_SPEED_LAST_VALID_RATE_V1'}})
    planner.input_admitter = None
    planner.coverage_provider = lambda: {}
    planner.traffic_provider = lambda: value
    planner.dynamic = None
    planner.state = 'NORMAL'
    planner.reported_time_enabled = True
    planner.prediction_time_basis = 'test'
    planner.normal_guard = SimpleNamespace(
        occupancy=SimpleNamespace(vehicles={}))
    lead = dict(track=track, gap_m=30., forward_speed_mps=1.)
    planner._lead = lambda *args: lead
    captured = {}

    def follow(reference, groups, pose, kwargs, observed=None, reason='',
               native_clear=False, normal_clear=False):
        captured.update(lead=observed, reason=reason)
        return 'FOLLOW'

    planner._follow = follow
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.reported_time.reported_time_view',
        lambda observed: observed)
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.planner.select_basis',
        lambda observed, basis: observed)

    assert planner._plan(REFERENCE, (), POSE, observation_valid=True,
                         motion_authorized=True) == 'FOLLOW'
    assert captured['lead'] is lead
    assert captured['reason'] == 'D_KINEMATIC_TIME_REACQUISITION'
    proof = planner.dynamic_debug['kinematic_time_reacquisition']
    assert proof['speed_cap_kmh'] == TIME_HOLD_REACQUISITION_SPEED_KMH
    assert proof['precision_limit_unchanged'] == .15
    assert not proof['lateral_permission'] and not proof['entry_permission']


def test_lateral_rejection_diagnostic_does_not_replace_follow_control_reason():
    planner = planner_with_body()
    source = time.time_ns()
    track = moving_track(source_ns=source, frames=30,
                         motion_sigma_mps=.1)
    value = dict(
        ready=True, source_stamp_ns=source,
        observation_scene=dict(source_ns=source),
        tracker_session_id='current-session', tracks=[track])
    planner.input_admitter = None
    planner.coverage_provider = lambda: {}
    planner.traffic_provider = lambda: value
    planner.dynamic = None
    planner.state = 'NORMAL'
    planner.reported_time_enabled = False
    planner.normal_guard = SimpleNamespace(
        occupancy=SimpleNamespace(vehicles={}))
    lead = dict(track=track, gap_m=30., forward_speed_mps=1.)
    planner._lead = lambda *args: lead

    def reject(*args):
        planner.dynamic_debug['proposal_rejected'] = \
            'D_CURRENT_PARALLEL_CLEARANCE_UNPROVEN'
        return False

    captured = {}
    planner._try_entry = reject
    planner._follow = lambda reference, groups, pose, kwargs, lead=None, \
        reason='', native_clear=False, normal_clear=False: \
        captured.update(reason=reason) or 'FOLLOW'

    assert planner._plan(
        REFERENCE, (), POSE, observation_valid=True,
        motion_authorized=True, speed_kmh=30.) == 'FOLLOW'
    assert captured['reason'] == 'D_PASSING_UNPROVEN'
    assert planner.dynamic_debug['proposal_rejected'] == \
        'D_CURRENT_PARALLEL_CLEARANCE_UNPROVEN'


def test_disarmed_time_warmup_does_not_raise_the_existing_blind_cap():
    planner = planner_with_body()
    source = time.time_ns()
    value = dict(
        ready=True,
        source_stamp_ns=source,
        observation_scene=dict(source_ns=source),
        tracker_session_id='warmup-session',
        tracks=[moving_track(source_ns=source)],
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
        reason='', native_clear=False, normal_clear=False: \
        captured.update(lead=lead) or 'FOLLOW'
    assert planner._plan(
        REFERENCE, (), POSE, observation_valid=True,
        motion_authorized=False) == 'FOLLOW'
    assert captured['lead'] is None
    assert 'time_warmup_longitudinal_proof' not in planner.dynamic_debug


@pytest.mark.parametrize('center,normal_clear', [
    ([-20., 0.], True),
    ([30., 3.5], False),
])
def test_phase_f_time_warmup_releases_only_strictly_behind_traffic(
        center, normal_clear):
    planner = planner_with_body()
    source = time.time_ns()
    value = dict(
        ready=True,
        source_stamp_ns=source,
        observation_scene=dict(source_ns=source),
        tracker_session_id='warmup-session',
        tracks=[moving_track(source_ns=source, center_xy=center)],
    )
    planner.input_admitter = None
    planner.coverage_provider = lambda: {}
    planner.traffic_provider = lambda: value
    planner.dynamic = None
    planner.state = 'NORMAL'
    planner.reported_time_enabled = True
    planner.mixed_traffic_normal_enabled = True
    planner.normal_guard = SimpleNamespace(
        occupancy=SimpleNamespace(vehicles={}))
    captured = {}

    def follow(reference, groups, pose, kwargs, lead=None, reason='',
               native_clear=False, normal_clear=False):
        captured.update(lead=lead, reason=reason,
                        normal_clear=normal_clear)
        return 'FOLLOW'

    planner._follow = follow
    assert planner._plan(
        REFERENCE, (), POSE, observation_valid=True,
        motion_authorized=True) == 'FOLLOW'
    assert captured['lead'] is None
    assert captured['normal_clear'] is normal_clear


def follow_owner(*, mixed=True, normal_cap=64.6, available_distance=74.0):
    planner = DynamicPlanner.__new__(DynamicPlanner)
    planner.mixed_traffic_normal_enabled = mixed
    planner.maximum_rear_traffic_speed_kmh = 60.0
    planner._dynamic_speed = lambda: 30.0
    planner.entry_speed_kmh = 30.0
    planner.entry_command_speed_kmh = 30.0
    planner.config = SimpleNamespace(avoid_speed_kmh=20.0)
    planner.normal_guard = SimpleNamespace(
        occupancy=SimpleNamespace(timing_ms={}), timing_ms={},
        _distance_context=dict(
            available_distance_m=available_distance,
            scope='NORMAL_ONLY_NO_LATERAL_MANEUVER'),
        plan=lambda *args, **kwargs: dict(
            blocked=False, speed_cap_kmh=normal_cap,
            phase_a_normal_safety=dict(visibility_speed_cap_kmh=None),
            phase_a_normal_visibility_authority='PHASE_A_TEST_AUTHORITY'))
    planner.dynamic_debug = {}
    planner.state = 'NORMAL'
    planner._result = lambda path, speed_cap=None: dict(
        path=path, speed_cap_kmh=speed_cap)
    return planner


def test_phase_f_time_warmup_keeps_raw_conflict_in_normal_braking_only():
    planner = follow_owner(normal_cap=3.1265674746,
                           available_distance=3.0496246313)

    result = planner._follow(
        REFERENCE, (), POSE, dict(motion_authorized=True),
        reason='D_KINEMATIC_TIME_WARMUP')

    assert result['speed_cap_kmh'] == pytest.approx(3.1265674746)
    assert 'phase_f_known_lead_follow' not in planner.dynamic_debug
    assert result['phase_a_normal_visibility_authority']=='PHASE_A_TEST_AUTHORITY'


def test_phase_f_behind_only_traffic_keeps_normal_longitudinal_speed():
    planner = follow_owner(normal_cap=None)

    result = planner._follow(
        REFERENCE, (), POSE, dict(motion_authorized=True),
        reason='D_KINEMATIC_TIME_WARMUP', normal_clear=True)

    assert result['speed_cap_kmh'] is None
    proof = planner.dynamic_debug['phase_f_behind_traffic_normal_speed']
    assert proof['lateral_planning_enabled'] is False
    assert proof['normal_safety_speed_cap_unchanged'] is True


@pytest.mark.parametrize('mixed,authorized', [(False, True), (True, False)])
def test_behind_only_normal_speed_requires_armed_phase_f(mixed, authorized):
    planner = follow_owner(mixed=mixed, normal_cap=None)

    result = planner._follow(
        REFERENCE, (), POSE, dict(motion_authorized=authorized),
        reason='D_KINEMATIC_TIME_WARMUP', normal_clear=True)

    assert result['speed_cap_kmh'] == pytest.approx(5.0)
    assert 'phase_f_behind_traffic_normal_speed' not in planner.dynamic_debug


def test_phase_f_known_lead_bounds_approach_until_recovery_is_proven():
    planner = follow_owner()
    planner._proposal_future = object()
    lead = dict(track=dict(id=7, frames=30, usable=True, missed=False,
                motion_sigma_mps=.6,
                d_source_motion=dict(motion_sigma_source_mps=.1)),
                gap_m=74.0, forward_speed_mps=14.0 / 3.6)

    result = planner._follow(
        REFERENCE, (), POSE, dict(motion_authorized=True), lead=lead,
        reason='D_VELOCITY_WARMUP')

    assert result['speed_cap_kmh'] == pytest.approx(20.0)
    proof = planner.dynamic_debug['phase_f_known_lead_follow']
    assert proof['geometry_preparation_speed_cap_kmh'] == pytest.approx(20.0)
    assert proof['committed_dynamic_speed_kmh'] == pytest.approx(30.0)
    assert proof['preparation_speed_basis'] == \
        'CURRENT_RAW_FOLLOW_WITH_BOUNDED_PREPARATION_CAP'
    assert proof['geometry_preparation_grants_no_lateral_permission'] is True
    assert proof['current_raw_stopping_cap_unchanged'] is True


def test_phase_f_preparation_preserves_gap_without_persistent_permission():
    planner = follow_owner()
    planner._proposal_future = object()
    planner.speed_recovery_acceleration_mps2 = 2.0
    lead = dict(track=dict(id=7, frames=30, usable=True, missed=False,
                motion_sigma_mps=.1,
                d_source_motion=dict(motion_sigma_source_mps=.1)),
                gap_m=40.0, forward_speed_mps=5.0 / 3.6)

    result = planner._follow(
        REFERENCE, (), POSE, dict(motion_authorized=True, speed_kmh=18.0),
        lead=lead, reason='D_PASSING_UNPROVEN')

    assert 5.0 < result['speed_cap_kmh'] < 20.0
    proof = planner.dynamic_debug['phase_f_known_lead_follow'][
        'preparation_gap_reservation']
    assert proof['instantaneous_strategy_only'] is True
    assert proof['retained_as_permission'] is False
    assert getattr(planner, '_phase_f_staging_gap', None) is None


def test_phase_f_time_warmup_drops_strategy_staging_without_stopping():
    planner = follow_owner()
    planner._proposal_future = object()
    planner._phase_f_staging_gap = dict(
        lead_id=7, tracker_session='current-session', required_gap_m=80.0)
    lead = dict(track=dict(id=7, frames=30, usable=True, missed=False,
                motion_sigma_mps=.1), gap_m=74.0, forward_speed_mps=0.0)

    result = planner._follow(
        REFERENCE, (), POSE,
        dict(motion_authorized=True, tracker_session_id='current-session'),
        lead=lead, reason='D_KINEMATIC_TIME_WARMUP')

    assert result['speed_cap_kmh'] == pytest.approx(20.0)
    assert planner._phase_f_staging_gap is None
    proof = planner.dynamic_debug['phase_f_known_lead_follow']
    assert proof['longitudinal_staging_invalidated'] is True
    assert proof['current_raw_lead_and_normal_safety_unchanged'] is True
    assert not proof['lateral_permission'] and not proof['entry_permission']


def test_phase_f_continuation_stays_below_native_reacquisition_speed():
    planner = follow_owner()
    lead = dict(track=dict(id=7, frames=30, usable=True, missed=False,
                motion_sigma_mps=.1), gap_m=74.0,
                forward_speed_mps=18.0 / 3.6)

    result = planner._follow(
        REFERENCE, (), POSE, dict(motion_authorized=True), lead=lead,
        reason='D_KINEMATIC_TIME_REACQUISITION')

    assert result['speed_cap_kmh'] == TIME_HOLD_REACQUISITION_SPEED_KMH
    proof = planner.dynamic_debug['kinematic_time_reacquisition']
    assert proof['precision_limit_unchanged'] == .15
    assert proof['current_raw_lead_and_normal_safety_unchanged'] is True
    assert not proof['lateral_permission'] and not proof['entry_permission']


def test_phase_f_recovery_never_crosses_tracker_session():
    planner = follow_owner()
    planner._proposal_future = object()
    planner._entry_speed = lambda: 30.0
    planner._phase_f_longitudinal_recovery = dict(
        ready=True, lead_id=7, tracker_session='old-session',
        lateral_permission=False, entry_permission=False)
    lead = dict(track=dict(id=7, frames=30, usable=True, missed=False,
                motion_sigma_mps=.6,
                d_source_motion=dict(motion_sigma_source_mps=.1)),
                gap_m=42.0, forward_speed_mps=8.0 / 3.6)

    result = planner._follow(
        REFERENCE, (), POSE,
        dict(motion_authorized=True, tracker_session_id='new-session'),
        lead=lead, reason='D_VELOCITY_WARMUP')

    assert result['speed_cap_kmh'] == pytest.approx(20.0)
    assert planner._phase_f_longitudinal_recovery is None


def test_phase_f_current_owner_proof_can_recover_to_command_speed_only():
    planner = follow_owner()
    planner._proposal_future = object()
    planner._entry_speed = lambda: 30.0
    planner.dynamic_debug['proposal_kinematic_recovery'] = dict(
        ready=True, speed_cap_kmh=20.0,
        lateral_permission=False, entry_permission=False)
    lead = dict(gap_m=42.0, forward_speed_mps=8.0 / 3.6)

    result = planner._follow(
        REFERENCE, (), POSE, dict(motion_authorized=True), lead=lead,
        reason='D_PASSING_UNPROVEN')

    assert result['speed_cap_kmh'] == pytest.approx(20.0)
    proof = planner.dynamic_debug['phase_f_known_lead_follow']
    assert proof['preparation_speed_basis'] == \
        'CURRENT_OWNER_PROVED_COMMAND_SPEED_RECOVERY'
    assert proof['kinematic_recovery_ready'] is True
    assert proof['geometry_preparation_grants_no_lateral_permission'] is True


def test_phase_f_recovery_persists_only_for_same_mature_lead_refresh():
    planner = follow_owner()
    planner._proposal_future = object()
    planner._entry_speed = lambda: 30.0
    planner._phase_f_longitudinal_recovery = dict(
        ready=True, speed_cap_kmh=20.0, lead_id=7, lateral_permission=False,
        entry_permission=False)
    lead = dict(track=dict(id=7, frames=30, usable=True, missed=False,
                motion_sigma_mps=.1), gap_m=42.0,
                forward_speed_mps=8.0 / 3.6)

    result = planner._follow(
        REFERENCE, (), POSE, dict(motion_authorized=True), lead=lead,
        reason='D_PASSING_UNPROVEN')

    assert result['speed_cap_kmh'] == pytest.approx(20.0)
    proof = planner.dynamic_debug['phase_f_known_lead_follow']
    assert proof['preparation_speed_basis'] == \
        'PERSISTED_CURRENT_OWNER_COMMAND_SPEED_RECOVERY'
    assert proof['persisted_kinematic_recovery'] is True

    planner.dynamic_debug = {}
    result = planner._follow(
        REFERENCE, (), POSE, dict(motion_authorized=True), lead=lead,
        reason='D_KINEMATIC_TIME_WARMUP')
    assert result['speed_cap_kmh'] == pytest.approx(20.0)
    proof = planner.dynamic_debug['phase_f_known_lead_follow']
    assert proof['preparation_speed_basis'] == \
        'PERSISTED_CURRENT_OWNER_COMMAND_SPEED_RECOVERY'

    planner.dynamic_debug = {}
    other = dict(lead, track=dict(id=8, frames=30, usable=True,
                 missed=False, motion_sigma_mps=.1))
    result = planner._follow(
        REFERENCE, (), POSE, dict(motion_authorized=True), lead=other,
        reason='D_PASSING_UNPROVEN')
    assert result['speed_cap_kmh'] == pytest.approx(20.0)
    assert planner._phase_f_longitudinal_recovery is None


def test_phase_f_recovery_token_survives_one_missing_lead_without_motion_grant():
    planner = follow_owner()
    planner._proposal_future = object()
    planner._entry_speed = lambda: 30.0
    planner._phase_f_longitudinal_recovery = dict(
        ready=True, speed_cap_kmh=20.0, lead_id=7, lateral_permission=False,
        entry_permission=False)
    lead = dict(track=dict(id=7, frames=30, usable=True, missed=False,
                motion_sigma_mps=.1), gap_m=42.0,
                forward_speed_mps=8.0 / 3.6)

    missing = planner._follow(
        REFERENCE, (), POSE, dict(motion_authorized=True), lead=None,
        reason='D_MOVING_OR_UNKNOWN_OBSERVATION_UNCERTAIN')
    assert missing['speed_cap_kmh'] == pytest.approx(5.0)
    assert planner._phase_f_longitudinal_recovery is not None

    planner.dynamic_debug = {}
    returned = planner._follow(
        REFERENCE, (), POSE, dict(motion_authorized=True), lead=lead,
        reason='D_PASSING_UNPROVEN')
    assert returned['speed_cap_kmh'] == pytest.approx(20.0)
    assert planner.dynamic_debug['phase_f_known_lead_follow'][
        'persisted_kinematic_recovery'] is True


def test_phase_f_recovery_identity_uses_preserved_source_sigma_during_clock_warmup():
    planner = follow_owner()
    planner._proposal_future = object()
    planner._entry_speed = lambda: 30.0
    planner._phase_f_longitudinal_recovery = dict(
        ready=True, speed_cap_kmh=20.0, lead_id=7, lateral_permission=False,
        entry_permission=False)
    lead = dict(track=dict(id=7, frames=30, usable=True, missed=False,
                motion_sigma_mps=.6,
                d_source_motion=dict(motion_sigma_source_mps=.1)),
                gap_m=42.0, forward_speed_mps=8.0 / 3.6)

    result = planner._follow(
        REFERENCE, (), POSE, dict(motion_authorized=True), lead=lead,
        reason='D_VELOCITY_WARMUP')

    assert result['speed_cap_kmh'] == pytest.approx(20.0)
    proof = planner.dynamic_debug['phase_f_known_lead_follow']
    assert proof['persisted_kinematic_recovery'] is True
    assert proof['recovery_identity_motion_sigma_mps'] == pytest.approx(.1)
    assert proof['recovery_identity_sigma_basis'] == 'ORIGINAL_SOURCE_TRACK'


@pytest.mark.parametrize('mixed,reason,authorized', [
    (False, 'D_KINEMATIC_TIME_WARMUP', True),
    (True, 'D_KINEMATIC_TIME_WARMUP', False),
])
def test_non_f_or_unproven_raw_warmup_keeps_blind_cap(
        mixed, reason, authorized):
    planner = follow_owner(mixed=mixed)

    result = planner._follow(
        REFERENCE, (), POSE, dict(motion_authorized=authorized),
        reason=reason)

    assert result['speed_cap_kmh'] == pytest.approx(5.0)


def test_phase_f_forward_uncertainty_uses_raw_distance_and_approach_caps():
    planner = follow_owner(mixed=True, normal_cap=64.6,
                           available_distance=74.0)

    result = planner._follow(
        REFERENCE, (), POSE, dict(motion_authorized=True),
        reason='D_MOVING_OR_UNKNOWN_OBSERVATION_UNCERTAIN')

    assert result['speed_cap_kmh'] == pytest.approx(20.0)
    proof = planner.dynamic_debug[
        'phase_f_forward_uncertainty_distance_proof']
    assert proof['available_distance_m'] == pytest.approx(74.0)
    assert proof['raw_safety_speed_cap_kmh'] == pytest.approx(64.6)
    assert proof['unproven_motion_approach_cap_kmh'] == pytest.approx(20.0)
    assert proof['lateral_permission'] is False
    assert proof['entry_permission'] is False


@pytest.mark.parametrize('available,normal_cap', [
    (None, 64.6), (74.0, None), (float('nan'), 64.6),
])
def test_phase_f_forward_uncertainty_without_raw_distance_proof_keeps_blind_cap(
        available, normal_cap):
    planner = follow_owner(mixed=True, normal_cap=normal_cap,
                           available_distance=available)

    result = planner._follow(
        REFERENCE, (), POSE, dict(motion_authorized=True),
        reason='D_MOVING_OR_UNKNOWN_OBSERVATION_UNCERTAIN')

    assert result['speed_cap_kmh'] == pytest.approx(5.0)
    assert 'phase_f_forward_uncertainty_distance_proof' not in \
        planner.dynamic_debug
