import time
import pytest
import numpy as np
from types import SimpleNamespace
from shapely.geometry import Polygon
from edgenode_dynamic_tracking.kinematics import Observation

from edgenode_control.pure_pursuit import PurePursuit
from edgenode_dynamic_overtake.command_envelope import command_limit
from edgenode_dynamic_overtake.dynamic_rollout import (
    _rollout_distance,
    dynamic_rollout,
)
from edgenode_dynamic_overtake.prepared_pp import PreparedPurePursuit
from edgenode_dynamic_overtake.planner import (
    DynamicPlanner,
    _live_prediction_tracks,
    _phase_f_lead_handoff_target,
    _phase_f_lead_split_bridge,
    _phase_f_return_prediction_tracks,
    _rear_lane_reference,
    _return_lead_handoff,
    mixed_traffic_follow_speed_kmh,
    required_rear_proof_distance_m,
)
from edgenode_dynamic_overtake.scene_memory import SceneMemory
from edgenode_planning.lane_geometry import LanePair, PolylineIndex
from edgenode_planning.vehicle_geometry import sonata_geometry
from edgenode_planning.static_obstacle_planner import AvoidanceConfig


def test_phase_f_rejects_only_outside_native_fitted_vehicle_center(
        monkeypatch):
    from edgenode_dynamic_overtake import vehicle_observation as module

    matcher = SimpleNamespace(
        links=[dict(idx='native', points=[[-100.0, 0.0, 0.0],
              [100.0, 0.0, 0.0]], _bbox=(-100.0, 100.0, 0.0, 0.0))],
        bbox_candidate=lambda *args: True)
    piece = ((7.535, 0.74), (10.0, 0.74), (12.465, 0.74),
             (12.465, 1.8), (12.465, 2.86), (10.0, 2.86),
             (7.535, 2.86), (7.535, 1.8))
    raw = Observation((10.0, 1.8), (piece,))
    fitted = Observation((10.0, 1.8), raw.footprints, raw.center_xy,
                         4.93, 2.12)
    monkeypatch.setattr(module, 'original_observation',
        lambda *args, **kwargs: (fitted, dict(reason='TEST_VISIBLE_FACE')))

    accepted, _ = module.vehicle_observation(raw, (0.0, 0.0, 0.0),
        matcher, maximum_fitted_native_distance_m=2.2)
    rejected, proof = module.vehicle_observation(raw, (0.0, 0.0, 0.0),
        matcher, maximum_fitted_native_distance_m=1.5)

    assert accepted is not None
    assert rejected is None
    assert proof['fitted_native_distance_m'] == pytest.approx(1.8)
    assert proof['maximum_fitted_native_distance_m'] == pytest.approx(1.5)
    assert proof['raw_collision_solids_unchanged'] is True


def test_phase_f_60_kmh_rear_bound_requires_more_coverage_than_d():
    phase_d = required_rear_proof_distance_m(30.0, 18.0, 5.0)
    phase_f = required_rear_proof_distance_m(60.0, 18.0, 5.0)

    assert phase_d == pytest.approx(30.0)
    assert phase_f == pytest.approx(72.0)
    assert phase_f > phase_d


def committed_return():
    return dict(required_return_gap_m=8.0, return_commit_proof=dict(
        ready=True,
        reason='D_RETURN_CURRENT_COVARIANCE_ENCLOSED_FRONT',
        conservative_gap_m=25.65,
        source_ns=1_000_000_000,
        observation_ns=1_000_000_000,
        source_age_s=.19,
        covariance_and_original_motion_uncertainty_included=True))


def test_phase_f_return_keeps_fixed_path_after_passed_lead_leaves_front_view():
    proof = _return_lead_handoff('RETURN', committed_return(), True)

    assert proof['ready']
    assert proof['committed_gap_m'] == pytest.approx(25.65)
    assert proof['required_gap_m'] == pytest.approx(8.0)
    assert proof['missing_lead_is_not_free_space'] is True
    assert proof['current_raw_and_retained_obstacles_required'] is True
    assert proof['full_live_path_body_pp_and_traffic_validation_required'] is True
    assert _return_lead_handoff('AVOID_HOLD', committed_return(), True) is None
    assert _return_lead_handoff('RETURN', committed_return(), False) is None


def test_phase_f_return_prediction_excludes_only_committed_missed_lead_and_alias():
    handoff=_return_lead_handoff('RETURN',committed_return(),True)
    lead=dict(id=1,missed=True)
    alias=dict(id=4,missed=True)
    other=dict(id=5,missed=True)
    selected,proof=_phase_f_return_prediction_tracks(
        [lead,alias,other],[lead,alias,other],[dict(
            alias_id=4,owner_id=1,kind='same_body_split')],1,handoff)

    assert selected==[other]
    assert proof[0]['excluded_prediction_ids']==[1,4]
    assert proof[0]['committed_gap_m']==pytest.approx(25.65)
    assert proof[0]['current_raw_and_retained_obstacles_preserved'] is True
    assert proof[0][
        'full_live_path_body_pp_and_other_traffic_validation_required'] is True


@pytest.mark.parametrize('mutation',[
    'no_handoff','lead_current','alias_current','invalid_proof',
])
def test_phase_f_return_prediction_handoff_fails_closed(mutation):
    handoff=_return_lead_handoff('RETURN',committed_return(),True)
    lead=dict(id=1,missed=True);alias=dict(id=4,missed=True)
    if mutation=='no_handoff':handoff=None
    elif mutation=='lead_current':lead['missed']=False
    elif mutation=='alias_current':alias['missed']=False
    else:handoff['current_raw_and_retained_obstacles_required']=False
    tracks=[lead,alias]
    selected,proof=_phase_f_return_prediction_tracks(
        tracks,tracks,[dict(alias_id=4,owner_id=1,
            kind='same_body_split')],1,handoff)

    if mutation=='alias_current' and lead['missed']:
        assert selected==[alias]
        assert proof[0]['excluded_prediction_ids']==[1]
    else:
        assert selected==tracks
        assert proof==[]


@pytest.mark.parametrize('mutation', [
    'reason', 'gap', 'age', 'covariance', 'source',
])
def test_phase_f_return_lead_handoff_fails_closed_without_commit_proof(mutation):
    dynamic = committed_return()
    proof = dynamic['return_commit_proof']
    if mutation == 'reason':
        proof['reason'] = 'D_RETURN_GAP_UNPROVEN'
    elif mutation == 'gap':
        proof['conservative_gap_m'] = 7.99
    elif mutation == 'age':
        proof['source_age_s'] = .600001
    elif mutation == 'covariance':
        proof['covariance_and_original_motion_uncertainty_included'] = False
    else:
        proof['observation_ns'] += 1

    assert _return_lead_handoff('RETURN', dynamic, True) is None


def test_phase_f_timed_prediction_excludes_only_proven_missed_alias_with_current_owner():
    source = 2_000_000_000
    owner = dict(id=3, lane={'link_id': 'adjacent'}, heading_rad=0.0,
        missed=False, usable=True, observed_ns=source)
    alias = dict(id=4, lane={'link_id': 'adjacent'}, heading_rad=0.0,
        missed=True, usable=False, observed_ns=source-800_000_000)
    other = dict(id=5, lane={'link_id': 'adjacent'}, heading_rad=0.0,
        missed=True, usable=False, observed_ns=source-800_000_000)
    selected, proof = _live_prediction_tracks([owner,alias,other], [dict(
        alias_id=4,owner_id=3,kind='unknown_alias_chain')],source,True)

    assert [track['id'] for track in selected] == [3,5]
    assert proof[0]['alias_id'] == 4 and proof[0]['owner_id'] == 3
    assert proof[0]['current_raw_solids_preserved'] is True
    assert proof[0]['retained_collision_memory_preserved'] is True


@pytest.mark.parametrize('owner_usable,alias_missed',[(True,False),(False,True)])
def test_phase_f_timed_prediction_bridges_recent_missed_owner_with_proven_face(
        owner_usable,alias_missed):
    source=3_000_000_000;owner,alias=split_bridge_tracks(source)
    owner.update(usable=owner_usable,age_s=.8,
        observed_ns=source-650_000_000,state_source_ns=source)
    alias.update(missed=alias_missed,age_s=.2,
        observed_ns=source-100_000_000 if alias_missed else source,
        state_source_ns=source)
    selected,proof=_live_prediction_tracks([owner,alias],[dict(
        alias_id=alias['id'],owner_id=owner['id'],kind='same_body_split')],
        source,True)

    assert [track['id'] for track in selected]==[owner['id']]
    bridged=selected[0]
    assert bridged['missed'] is False and bridged['usable'] is True
    assert bridged['observed_ns']==source==bridged['state_source_ns']
    assert bridged['covariance'][0][0]>owner['covariance'][0][0]
    assert proof[0]['kind']=='same_body_split_prediction_bridge'
    assert proof[0]['current_raw_solids_preserved'] is True


def test_phase_f_timed_prediction_handoffs_proven_split_to_newer_short_moving_face():
    source=3_000_000_000;owner,alias=split_bridge_tracks(source)
    owner.update(observed_ns=source-800_000_000,state_source_ns=source,
        age_s=.8,center_xy=[10.,0.])
    alias.update(motion='MOVING',missed=True,usable=True,
        velocity_valid=True,road_motion_conditioned=True,frames=5,
        motion_sigma_mps=.86,velocity_xy_mps=[1.4,.02],
        observed_ns=source-450_000_000,state_source_ns=source,age_s=.45,
        center_xy=[10.8,.1])
    selected,proof=_live_prediction_tracks([owner,alias],[dict(
        alias_id=alias['id'],owner_id=owner['id'],kind='same_body_split')],
        source,True)

    assert [track['id'] for track in selected]==[alias['id']]
    assert selected[0]['observed_ns']==alias['observed_ns']
    assert selected[0]['covariance'][0][0]>alias['covariance'][0][0]
    assert proof[0]['kind']=='same_body_split_moving_handoff'
    assert proof[0]['stale_prediction_used_as_free_space'] is False


@pytest.mark.parametrize('mutation',[
    'wrong_kind','older_face','different_body','opposite_motion',
])
def test_phase_f_timed_prediction_moving_split_handoff_fails_closed(mutation):
    source=3_000_000_000;owner,alias=split_bridge_tracks(source)
    owner.update(observed_ns=source-800_000_000,state_source_ns=source,
        age_s=.8,center_xy=[10.,0.])
    alias.update(motion='MOVING',missed=True,usable=True,
        velocity_valid=True,road_motion_conditioned=True,frames=5,
        motion_sigma_mps=.86,velocity_xy_mps=[1.4,.02],
        observed_ns=source-450_000_000,state_source_ns=source,age_s=.45,
        center_xy=[10.8,.1])
    row=dict(alias_id=alias['id'],owner_id=owner['id'],kind='same_body_split')
    if mutation=='wrong_kind':row['kind']='track_handoff'
    elif mutation=='older_face':alias['observed_ns']=owner['observed_ns']
    elif mutation=='different_body':alias['center_xy']=[10.8,3.5]
    else:alias['velocity_xy_mps']=[-1.4,0.]
    selected,proof=_live_prediction_tracks([owner,alias],[row],source,True)

    assert selected==[owner,alias]
    assert proof==[]


@pytest.mark.parametrize('mutation',[
    'wrong_kind','owner_too_old','alias_too_old','different_model',
])
def test_phase_f_timed_prediction_split_bridge_fails_closed(mutation):
    source=3_000_000_000;owner,alias=split_bridge_tracks(source)
    owner.update(usable=False,age_s=.8,
        observed_ns=source-650_000_000,state_source_ns=source)
    alias.update(missed=True,age_s=.2,
        observed_ns=source-100_000_000,state_source_ns=source)
    row=dict(alias_id=alias['id'],owner_id=owner['id'],
        kind='same_body_split')
    if mutation=='wrong_kind':row['kind']='track_handoff'
    elif mutation=='owner_too_old':owner['age_s']=1.21
    elif mutation=='alias_too_old':alias.update(
        age_s=.61,observed_ns=source-610_000_000)
    else:alias['vehicle_width_model_m']+=.31
    selected,proof=_live_prediction_tracks([owner,alias],[row],source,True)

    assert selected==[owner,alias]
    assert proof==[]


@pytest.mark.parametrize('mutation', [
    'disabled', 'owner_missing', 'owner_missed', 'owner_stale', 'alias_current',
])
def test_phase_f_timed_prediction_keeps_unproved_stale_track_fail_closed(mutation):
    source = 2_000_000_000
    owner = dict(id=3, lane={'link_id': 'adjacent'}, heading_rad=0.0,
        missed=False, usable=True, observed_ns=source)
    alias = dict(id=4, lane={'link_id': 'adjacent'}, heading_rad=0.0,
        missed=True, usable=False, observed_ns=source-800_000_000)
    tracks=[owner,alias];enabled=True
    if mutation == 'disabled': enabled=False
    elif mutation == 'owner_missing': tracks=[alias]
    elif mutation == 'owner_missed': owner['missed']=True
    elif mutation == 'owner_stale': owner['observed_ns']-=100_000_000
    else: alias['missed']=False
    selected,proof=_live_prediction_tracks(tracks,[dict(
        alias_id=4,owner_id=3,kind='track_handoff')],source,enabled)

    assert [track['id'] for track in selected] == [
        track['id'] for track in tracks]
    assert proof == []


def split_bridge_tracks(source):
    footprint = (((7.5, -1.0), (12.5, -1.0), (12.5, 1.0),
                  (7.5, 1.0)),)
    owner = dict(id=3, center_xy=[10.0, 0.0],
        velocity_xy_mps=[1.5, 0.0], covariance=(np.eye(4)*.04).tolist(),
        vehicle_length_model_m=4.93, vehicle_width_model_m=2.12,
        heading_rad=0.0, source_footprints_raw=footprint,
        motion='MOVING', missed=True, usable=True, velocity_valid=True,
        road_motion_conditioned=True, frames=157, motion_sigma_mps=.08,
        observed_ns=source-100_000_000, state_source_ns=source, age_s=.2,
        lane={'link_id': 'original'})
    alias = dict(id=5, center_xy=[10.4, .1],
        velocity_xy_mps=[0.0, 0.0], covariance=(np.eye(4)*.1).tolist(),
        vehicle_length_model_m=4.93, vehicle_width_model_m=2.12,
        heading_rad=.01, source_footprints_raw=footprint,
        motion='UNKNOWN', missed=False, usable=False, velocity_valid=False,
        road_motion_conditioned=False, frames=3, motion_sigma_mps=None,
        observed_ns=source, state_source_ns=source, age_s=.1,
        lane={'link_id': 'original'})
    return owner,alias


def test_phase_f_current_same_body_split_bridges_mature_lead_without_free_space():
    source=3_000_000_000;owner,alias=split_bridge_tracks(source)
    target,proof=_phase_f_lead_split_bridge(
        [owner,alias],3,source,True)

    assert target['id']==3 and target['missed'] is False
    assert target['observed_ns']==source==target['state_source_ns']
    assert target['covariance'][0][0]>owner['covariance'][0][0]
    assert proof['alias_id']==5 and proof['owner_id']==3
    assert proof['covariance_encloses_owner_alias_delta'] is True
    assert proof['current_raw_solids_preserved'] is True
    assert proof['missing_vehicle_is_not_free_space'] is True
    assert owner['missed'] is True


@pytest.mark.parametrize('mutation',[
    'disabled','owner_not_missed','owner_stale','owner_state_stale',
    'alias_stale','ambiguous_alias','invalid_covariance',
])
def test_phase_f_lead_split_bridge_fails_closed_without_exact_current_proof(
        mutation):
    source=3_000_000_000;owner,alias=split_bridge_tracks(source)
    enabled=True;tracks=[owner,alias]
    if mutation=='disabled':enabled=False
    elif mutation=='owner_not_missed':owner['missed']=False
    elif mutation=='owner_stale':owner['age_s']=.600001
    elif mutation=='owner_state_stale':owner['state_source_ns']-=1
    elif mutation=='alias_stale':alias['observed_ns']-=1
    elif mutation=='ambiguous_alias':
        tracks.append(dict(alias,id=6,center_xy=[10.5,.1]))
    else:owner['covariance']=[[1.0]]

    assert _phase_f_lead_split_bridge(
        tracks,3,source,enabled)==(None,None)


def test_phase_f_scene_memory_handoff_adopts_only_current_mature_owner():
    source=4_000_000_000;_,owner=split_bridge_tracks(source)
    owner.update(id=5,motion='MOVING',missed=False,usable=True,
        velocity_valid=True,road_motion_conditioned=True,frames=12,
        motion_sigma_mps=.12,observed_ns=source,state_source_ns=source)
    target,proof=_phase_f_lead_handoff_target([owner],[dict(
        alias_id=3,owner_id=5,kind='track_handoff')],3,source,True)

    assert target is owner
    assert proof['previous_lead_id']==3 and proof['current_lead_id']==5
    assert proof['same_body_motion_continuity_required'] is True
    assert proof['full_live_path_body_pp_and_traffic_validation_required'] is True


def test_phase_f_proven_split_handoff_adopts_current_short_moving_lead_face():
    source=4_000_000_000;owner,alias=split_bridge_tracks(source)
    alias.update(motion='MOVING',missed=False,usable=True,
        velocity_valid=True,road_motion_conditioned=True,frames=7,
        motion_sigma_mps=.12,velocity_xy_mps=[1.45,.02],
        observed_ns=source,state_source_ns=source)
    target,proof=_phase_f_lead_handoff_target([owner,alias],[dict(
        alias_id=5,owner_id=3,kind='same_body_split')],3,source,True)

    assert target['id']==5 and target['missed'] is False
    assert target['covariance'][0][0]>alias['covariance'][0][0]
    assert proof['basis']=='SCENE_MEMORY_PROVEN_SPLIT_MOVING_HANDOFF'
    assert proof['previous_lead_id']==3 and proof['current_lead_id']==5
    assert proof['identity_edge_established_while_unknown'] is True
    assert proof['current_raw_solids_preserved'] is True
    assert proof['full_live_path_body_pp_and_traffic_validation_required'] is True


@pytest.mark.parametrize('mutation',[
    'alias_missed','alias_immature','alias_stale','alias_unconditioned',
    'opposite_motion','ambiguous',
])
def test_phase_f_proven_split_lead_handoff_fails_closed(mutation):
    source=4_000_000_000;owner,alias=split_bridge_tracks(source)
    alias.update(motion='MOVING',missed=False,usable=True,
        velocity_valid=True,road_motion_conditioned=True,frames=7,
        motion_sigma_mps=.12,velocity_xy_mps=[1.45,.02],
        observed_ns=source,state_source_ns=source)
    rows=[dict(alias_id=5,owner_id=3,kind='same_body_split')]
    if mutation=='alias_missed':alias['missed']=True
    elif mutation=='alias_immature':alias['frames']=4
    elif mutation=='alias_stale':alias['observed_ns']-=1
    elif mutation=='alias_unconditioned':alias['road_motion_conditioned']=False
    elif mutation=='opposite_motion':alias['velocity_xy_mps']=[-1.45,0.]
    else:rows.append(dict(alias_id=6,owner_id=3,kind='same_body_split'))

    assert _phase_f_lead_handoff_target(
        [owner,alias],rows,3,source,True)==(None,None)


@pytest.mark.parametrize('mutation',[
    'disabled','wrong_kind','owner_missed','owner_stale','owner_immature',
])
def test_phase_f_scene_memory_handoff_fails_closed_without_current_owner(
        mutation):
    source=4_000_000_000;_,owner=split_bridge_tracks(source)
    owner.update(id=5,motion='MOVING',missed=False,usable=True,
        velocity_valid=True,road_motion_conditioned=True,frames=12,
        motion_sigma_mps=.12,observed_ns=source,state_source_ns=source)
    row=dict(alias_id=3,owner_id=5,kind='track_handoff');enabled=True
    if mutation=='disabled':enabled=False
    elif mutation=='wrong_kind':row['kind']='same_body_split'
    elif mutation=='owner_missed':owner['missed']=True
    elif mutation=='owner_stale':owner['observed_ns']-=1
    else:owner['frames']=9

    assert _phase_f_lead_handoff_target(
        [owner],[row],3,source,enabled)==(None,None)


def test_phase_f_30_kmh_rollout_uses_window_longer_than_d_default():
    config = AvoidanceConfig(
        avoid_speed_kmh=20.0,
        command_delay_s=0.3,
        steering_slew_limit_radps=0.6,
        tracking_limit_m=0.15,
        continuous_lane_follow=True,
        lookahead_min_m=2.5,
        lookahead_max_m=12.0,
        lookahead_preview_time_sec=0.8,
    )
    owner = SimpleNamespace(
        config=config,
        pp=PreparedPurePursuit(PurePursuit()),
        body=sonata_geometry(),
        _control_horizon_m=20.0,
        _d_command_limit=command_limit(30.0, 30.0, 2.84, 0.610865, 0.7),
        _body_safety=lambda *args: '',
    )
    owner._rollout_distance = lambda speed: _rollout_distance(
        owner, speed, config.avoid_speed_kmh)
    path = [(index * 0.25, 0.0, 0.0) for index in range(241)]

    required = owner._rollout_distance(30.0)
    assert required == pytest.approx(23.6333333333)
    assert dynamic_rollout(owner, path, (0.0, 0.0, 0.0),
                           30.0, 0.0, ()) == 'SHORT_CONTROL_HORIZON'

    owner._control_horizon_m = 25.0
    assert dynamic_rollout(owner, path, (0.0, 0.0, 0.0),
                           30.0, 0.0, ()) == ''


def test_phase_f_measured_entry_overshoot_uses_30m_control_window():
    config = AvoidanceConfig(
        avoid_speed_kmh=20.0,
        command_delay_s=0.3,
        steering_slew_limit_radps=0.6,
        tracking_limit_m=0.15,
        continuous_lane_follow=True,
        lookahead_min_m=2.5,
        lookahead_max_m=12.0,
        lookahead_preview_time_sec=0.8,
    )
    owner = SimpleNamespace(
        config=config,
        pp=PreparedPurePursuit(PurePursuit()),
        body=sonata_geometry(),
        _control_horizon_m=25.0,
        _d_command_limit=command_limit(32.5, 30.0, 2.84, 0.610865, 0.7),
        _body_safety=lambda *args: '',
    )
    owner._rollout_distance = lambda speed: _rollout_distance(
        owner, speed, config.avoid_speed_kmh)
    path = [(index * 0.25, 0.0, 0.0) for index in range(321)]

    assert dynamic_rollout(owner, path, (0.0, 0.0, 0.0),
                           32.5, 0.0, ()) == 'SHORT_CONTROL_HORIZON'
    owner._control_horizon_m = 30.0
    assert dynamic_rollout(owner, path, (0.0, 0.0, 0.0),
                           32.5, 0.0, ()) == ''


def test_phase_f_worker_uses_current_control_horizon_not_process_default(
        monkeypatch):
    from edgenode_dynamic_overtake import preparation

    prototype = SimpleNamespace(_control_horizon_m=20.0)
    observed = {}
    monkeypatch.setattr(preparation, '_PROTOTYPE', prototype)

    def capture(probe, *args):
        observed['horizon_m'] = probe._control_horizon_m
        return 'prepared'

    monkeypatch.setattr(preparation, 'prepare', capture)
    result = preparation.prepare_current(
        snapshot='lanes', config='config', static_records=(), reference=(),
        groups=(), pose=(0.0, 0.0, 0.0), lead={}, value={},
        kwargs={'control_horizon_m': 25.0}, generation=1)

    assert result == 'prepared'
    assert observed['horizon_m'] == pytest.approx(25.0)
    assert prototype._control_horizon_m == pytest.approx(20.0)


def test_phase_f_owner_uses_same_current_control_horizon_as_worker():
    owner = DynamicPlanner.__new__(DynamicPlanner)
    owner._control_horizon_m = 20.0
    observed = {}

    def capture(reference, groups, pose, **kwargs):
        observed['horizon_m'] = owner._control_horizon_m
        return 'planned'

    owner._plan = capture
    result = owner.plan((), (), (0.0, 0.0, 0.0),
                        control_horizon_m=25.0)

    assert result == 'planned'
    assert observed['horizon_m'] == pytest.approx(25.0)


def test_phase_f_entry_command_does_not_change_certified_geometry_speed():
    owner = DynamicPlanner.__new__(DynamicPlanner)
    owner.config = SimpleNamespace(avoid_speed_kmh=20.0)
    owner.dynamic_avoid_speed_kmh = 30.0
    owner.entry_speed_kmh = 30.0
    owner.entry_command_speed_kmh = 20.0
    owner.state = 'AVOID_ENTRY'

    assert owner._dynamic_speed() == pytest.approx(30.0)
    assert owner._entry_speed() == pytest.approx(30.0)
    assert owner._entry_command_speed() == pytest.approx(20.0)
    assert owner._active_prediction_command_speed() == pytest.approx(20.0)
    owner.state = 'AVOID_HOLD'
    assert owner._active_prediction_command_speed() == pytest.approx(30.0)


def test_phase_f_committed_conflict_entry_cap_applies_only_during_entry():
    owner = DynamicPlanner.__new__(DynamicPlanner)
    owner.config = SimpleNamespace(avoid_speed_kmh=20.0)
    owner.dynamic_avoid_speed_kmh = 30.0
    owner.entry_speed_kmh = 30.0
    owner.entry_command_speed_kmh = 30.0
    owner.dynamic = {'adaptive_entry_command_speed_kmh':25.0}
    owner.state = 'AVOID_ENTRY'
    assert owner._entry_command_speed() == pytest.approx(25.0)
    assert owner._active_prediction_command_speed() == pytest.approx(25.0)
    owner.state = 'AVOID_HOLD'
    assert owner._entry_command_speed() == pytest.approx(30.0)
    assert owner._active_prediction_command_speed() == pytest.approx(30.0)


def test_phase_f_known_far_lead_keeps_normal_speed_with_raw_stopping_cap():
    context = dict(available_distance_m=74.0,
                   normal_safety_cap_kmh=64.6)
    cap, proof = mixed_traffic_follow_speed_kmh(
        74.0, 14.0, 30.0, 60.0, context, enabled=True)

    assert cap == pytest.approx(60.0)
    assert proof['raw_distance_stopping_cap_applied'] is True
    assert proof['normal_guard_block_unchanged'] is True
    assert proof['lateral_permission'] is False


def test_phase_f_known_lead_decelerates_at_raw_stopping_distance():
    context = dict(available_distance_m=37.0,
                   normal_safety_cap_kmh=55.2)
    cap, proof = mixed_traffic_follow_speed_kmh(
        37.0, 14.0, 30.0, 60.0, context, enabled=True)

    assert 55.0 < cap < 55.3
    assert cap == pytest.approx(proof['raw_distance_stopping_cap_kmh'])
    assert proof['selected_cap_kmh'] == pytest.approx(cap)


def test_phase_f_follow_falls_back_to_d_cap_without_raw_distance_context():
    cap, proof = mixed_traffic_follow_speed_kmh(
        74.0, 14.0, 30.0, 60.0, {}, enabled=True)

    assert cap == pytest.approx(30.0)
    assert proof['reason'] == 'F_NORMAL_RAW_DISTANCE_CONTEXT_UNAVAILABLE'


def test_d_follow_cap_is_unchanged():
    cap, proof = mixed_traffic_follow_speed_kmh(
        74.0, 14.0, 30.0, 60.0,
        dict(available_distance_m=74.0,
             normal_safety_cap_kmh=64.6), enabled=False)

    assert cap == pytest.approx(30.0)
    assert proof['enabled'] is False


@pytest.mark.parametrize('values', [
    (0.0, 18.0, 5.0),
    (60.0, 0.0, 5.0),
    (60.0, 18.0, 0.0),
    (float('nan'), 18.0, 5.0),
    (True, 18.0, 5.0),
])
def test_rear_bound_rejects_invalid_inputs(values):
    with pytest.raises(ValueError, match='positive finite'):
        required_rear_proof_distance_m(*values)


def test_phase_f_prepared_admission_proves_only_remaining_entry_exposure():
    planner = DynamicPlanner.__new__(DynamicPlanner)
    planner.config = SimpleNamespace(avoid_speed_kmh=20.0)
    planner.entry_speed_kmh = 18.0
    planner.maximum_rear_traffic_speed_kmh = 60.0
    planner.body = sonata_geometry()
    planner._rear_proof_cache = {}
    source_ns = time.time_ns()
    support_calls = []
    def support(*args, **kwargs):
        support_calls.append(args)
        return {'proven': True}
    ray = SimpleNamespace(
        source_ns=source_ns,
        support=support)
    planner.coverage_provider = lambda: {
        'ray': ray,
        'ego_source_pose': (100.0, 0.0, 0.0),
    }
    pair = LanePair(
        [(0.0, 0.0, 0.0), (200.0, 0.0, 0.0)],
        [(0.0, 3.5, 0.0), (200.0, 3.5, 0.0)],
        [('native', 'adjacent')], 'left', [200.0])
    links = {
        'adjacent': {'idx': 'adjacent', 'from_node_idx': 'n0',
                     'to_node_idx': 'n1', 'link_type': '6',
                     'points': pair.adjacent},
        'rear': {'idx': 'rear', 'from_node_idx': 'n-1',
                 'to_node_idx': 'n0', 'link_type': '6',
                 'points': [(-200.0, 3.5, 0.0), (0.0, 3.5, 0.0)]},
    }
    planner.network = SimpleNamespace(
        road_corridor=SimpleNamespace(covers=lambda polygon: True),
        links=links,valid=set(links))

    full = planner._rear_proof(
        pair, (100.0, 0.0, 0.0), {'source_stamp_ns': source_ns}, 20.0)
    remaining = planner._rear_proof(
        pair, (100.0, 0.0, 0.0), {'source_stamp_ns': source_ns}, 20.0,
        remaining_entry_distance_m=20.0)
    calls_after_first_remaining = len(support_calls)
    repeated = planner._rear_proof(
        pair, (100.0, 0.0, 0.0), {'source_stamp_ns': source_ns}, 20.0,
        remaining_entry_distance_m=20.0)

    assert full['proven'] and remaining['proven']
    assert remaining['entry_distance_m'] == pytest.approx(20.0)
    assert remaining['rear_exposure_duration_s'] == pytest.approx(4.0)
    assert remaining['rear_distance_m'] == pytest.approx(60.0)
    assert remaining['continuous_supported_through_m'] == pytest.approx(60.0)
    assert remaining['first_unproven_distance_m'] is None
    assert remaining['first_unproven_offsets_m'] == []
    assert remaining['rear_distance_m'] < full['rear_distance_m']
    assert remaining['distance_basis'] == \
        'PREPARED_PATH_REMAINING_TO_ENTRY_COMPLETION'
    assert repeated['transaction_rear_certificate_reused'] is True
    assert len(support_calls) == calls_after_first_remaining

    planner.dynamic_avoid_speed_kmh = 30.0
    planner.entry_speed_kmh = 30.0
    faster_entry = planner._rear_proof(
        pair, (100.0, 0.0, 0.0), {'source_stamp_ns': source_ns}, 30.0,
        remaining_entry_distance_m=20.0)
    assert planner.config.avoid_speed_kmh == pytest.approx(20.0)
    assert planner._dynamic_speed() == pytest.approx(30.0)
    assert faster_entry['proven']
    assert faster_entry['rear_distance_m'] < remaining['rear_distance_m']


def test_phase_f_rear_reference_uses_only_unique_directed_predecessors():
    pair = LanePair(
        [(0.0, 0.0, 0.0), (100.0, 0.0, 0.0)],
        [(0.0, 3.5, 0.0), (100.0, 3.5, 0.0)],
        [('native', 'adjacent')], 'left', [100.0])
    links = {
        'adjacent': {'idx': 'adjacent', 'from_node_idx': 'n0',
                     'to_node_idx': 'n1', 'link_type': '6',
                     'points': pair.adjacent},
        'rear': {'idx': 'rear', 'from_node_idx': 'n-1',
                 'to_node_idx': 'n0', 'link_type': '6',
                 'points': [(-80.0, 3.5, 0.0), (0.0, 3.5, 0.0)]},
    }
    network = SimpleNamespace(links=links, valid=set(links))

    proof = _rear_lane_reference(network, pair, (10.0, 3.5), 60.0)

    assert proof['proven']
    assert proof['extension_link_ids'] == ['rear']
    assert proof['available_rear_m'] == pytest.approx(90.0)
    assert proof['basis'] == 'UNIQUE_DIRECTED_MGEO_PREDECESSOR_CHAIN'
    assert len(proof['lengths']) == len(proof['points'])
    assert proof['lengths'][-1] == pytest.approx(
        PolylineIndex(proof['points']).lengths[-1])


def test_phase_f_rear_reference_fails_closed_on_ambiguous_predecessor():
    pair = LanePair(
        [(0.0, 0.0, 0.0), (100.0, 0.0, 0.0)],
        [(0.0, 3.5, 0.0), (100.0, 3.5, 0.0)],
        [('native', 'adjacent')], 'left', [100.0])
    current = {'idx': 'adjacent', 'from_node_idx': 'n0',
               'to_node_idx': 'n1', 'link_type': '6',
               'points': pair.adjacent}
    links = {'adjacent': current}
    for key in ('rear-a', 'rear-b'):
        links[key] = {'idx': key, 'from_node_idx': key,
                      'to_node_idx': 'n0', 'link_type': '6',
                      'points': [(-80.0, 3.5, 0.0),
                                 (0.0, 3.5, 0.0)]}
    network = SimpleNamespace(links=links, valid=set(links))

    proof = _rear_lane_reference(network, pair, (10.0, 3.5), 60.0)

    assert not proof['proven']
    assert proof['reason'] == 'D_REAR_DIRECTED_PREDECESSOR_UNPROVEN'
    assert proof['predecessor_candidate_ids'] == ['rear-a', 'rear-b']


def phase_f_owner():
    planner = DynamicPlanner.__new__(DynamicPlanner)
    planner.mixed_traffic_normal_enabled = True
    planner.config = SimpleNamespace(
        obstacle_margin_m=0.25,
        tracking_limit_m=0.15,
    )
    planner.body = sonata_geometry()
    return planner


def moving_track(y=3.5, motion='MOVING'):
    return {
        'id': 7,
        'motion': motion,
        'usable': True,
        'missed': False,
        'road_motion_conditioned': True,
        'center_xy': [20.0, y],
        'vehicle_width_model_m': 2.12,
    }


def empty_stationary_partition():
    return {
        'stable_ids': [],
        'recent_missed_static_owner_ids': [],
        'stationary_hypothesis_ids': [],
        'continuity_unknown': [],
    }


def test_phase_f_runs_normal_only_for_proven_adjacent_moving_traffic():
    proof = phase_f_owner()._phase_f_adjacent_moving_traffic(
        {'tracks': [moving_track()]},
        [(0.0, 0.0, 0.0), (100.0, 0.0, 0.0)],
        (0.0, 0.0, 0.0),
        empty_stationary_partition(),
    )

    assert proof['proven']
    assert proof['tracks'][0]['body_clearance_m'] > 0.4
    assert not proof['lateral_permission']


def retained_memory(shape, motion='MOVING'):
    return SimpleNamespace(vehicles={
        ('phase-f-retained', 11): {
            'shape': shape,
            'motion': motion,
        },
    })


def test_phase_f_runs_normal_for_exact_retained_outer_lane_shape():
    proof = phase_f_owner()._phase_f_adjacent_moving_traffic(
        {'tracks': []},
        [(0.0, 0.0, 0.0), (100.0, 0.0, 0.0)],
        (0.0, 0.0, 0.0),
        empty_stationary_partition(),
        retained_memory(Polygon([(18.0, 2.5), (22.0, 2.5),
                                 (22.0, 4.5), (18.0, 4.5)]), 'UNKNOWN'),
    )

    assert proof['proven']
    assert proof['retained_tracks'][0][
        'distance_from_original_reference_m'] == pytest.approx(2.5)
    assert proof['exact_retained_shapes_still_in_normal_guard'] is True
    assert proof['missing_vehicle_is_not_free_space'] is True
    assert proof['current_raw_obstacles_still_validated'] is True
    assert proof['lateral_permission'] is False


def test_phase_f_raw_only_mapped_infrastructure_is_not_traffic_state():
    memory = retained_memory(Polygon([(18.0, -1.0), (22.0, -1.0),
                                      (22.0, 1.0), (18.0, 1.0)]),
                             'UNKNOWN')
    next(iter(memory.vehicles.values()))[
        'mapped_physical_infrastructure_raw_only'] = True
    proof = phase_f_owner()._phase_f_adjacent_moving_traffic(
        {'tracks': []},
        [(0.0, 0.0, 0.0), (100.0, 0.0, 0.0)],
        (0.0, 0.0, 0.0), empty_stationary_partition(), memory)
    assert not proof['proven']
    assert proof['reason'] == \
        'F_NO_CURRENT_OR_FORWARD_RETAINED_MOVING_TRACK'
    assert proof['retained_tracks'] == []


def test_phase_f_retained_same_lane_shape_stays_fail_closed():
    proof = phase_f_owner()._phase_f_adjacent_moving_traffic(
        {'tracks': []},
        [(0.0, 0.0, 0.0), (100.0, 0.0, 0.0)],
        (0.0, 0.0, 0.0),
        empty_stationary_partition(),
        retained_memory(Polygon([(18.0, -1.0), (22.0, -1.0),
                                 (22.0, 1.0), (18.0, 1.0)])),
    )

    assert not proof['proven']
    assert proof['reason'] == \
        'F_RETAINED_SAME_LANE_OR_INSUFFICIENT_CLEARANCE'


def test_phase_f_retained_missing_shape_stays_fail_closed():
    proof = phase_f_owner()._phase_f_adjacent_moving_traffic(
        {'tracks': []},
        [(0.0, 0.0, 0.0), (100.0, 0.0, 0.0)],
        (0.0, 0.0, 0.0),
        empty_stationary_partition(),
        retained_memory(None),
    )

    assert not proof['proven']
    assert proof['reason'] == 'F_RETAINED_GEOMETRY_UNPROVEN'


@pytest.mark.parametrize('track,partition,reason', [
    (moving_track(y=0.5), empty_stationary_partition(),
     'F_SAME_LANE_OR_INSUFFICIENT_CLEARANCE'),
    (moving_track(motion='UNKNOWN'), empty_stationary_partition(),
     'F_MOVING_TRACK_UNCERTAIN'),
    (moving_track(), {**empty_stationary_partition(), 'stable_ids': [2]},
     'F_STATIC_OR_PARTIAL_BODY_PRESENT'),
])
def test_phase_f_adjacent_dispatch_fails_closed(track, partition, reason):
    proof = phase_f_owner()._phase_f_adjacent_moving_traffic(
        {'tracks': [track]},
        [(0.0, 0.0, 0.0), (100.0, 0.0, 0.0)],
        (0.0, 0.0, 0.0),
        partition,
    )

    assert not proof['proven']
    assert proof['reason'] == reason


def vehicle_piece(x, y):
    return [
        (x-2.4, y-1.0), (x, y-1.0), (x+2.4, y-1.0), (x+2.4, y),
        (x+2.4, y+1.0), (x, y+1.0), (x-2.4, y+1.0), (x-2.4, y),
    ]


def tracked_body(identifier, center, source, *, mature):
    piece = vehicle_piece(*center)
    return {
        'id': identifier,
        'center_xy': list(center),
        # An unusable UNKNOWN birth has no valid velocity.  The mature owner,
        # same-body pose and unchanged raw geometry are the only permissible
        # evidence for coalescing it.
        'velocity_xy_mps': [1.0, 0.0] if mature else [0.0, 0.0],
        'covariance': [[.04, 0.0, 0.0, 0.0], [0.0, .04, 0.0, 0.0],
                       [0.0, 0.0, .04, 0.0], [0.0, 0.0, 0.0, .04]],
        'heading_rad': 0.0,
        'vehicle_length_model_m': 4.93,
        'vehicle_width_model_m': 2.12,
        'source_footprints_raw': [piece],
        'observed_ns': source if mature else source-500_000_000,
        'state_source_ns': source if mature else source-500_000_000,
        'age_s': 0.0 if mature else .5,
        'motion': 'MOVING' if mature else 'UNKNOWN',
        'motion_sigma_mps': .1 if mature else None,
        'missed': not mature,
        'usable': mature,
        'road_motion_conditioned': mature,
        'velocity_valid': mature,
        'frames': 20 if mature else 3,
    }


@pytest.mark.parametrize('partial_center,coalesced', [
    ((8.0, 0.0), True),
    ((10.0, 3.5), False),
])
def test_phase_f_scene_memory_coalesces_only_impossible_same_body_split(
        partial_center, coalesced):
    source = 2_000_000_000
    mature = tracked_body(1, (10.0, 0.0), source, mature=True)
    partial = tracked_body(2, partial_center, source, mature=False)
    raw = mature['source_footprints_raw'][0] + partial['source_footprints_raw'][0]
    provider = {
        'source_stamp_ns': source,
        'tracker_session_id': 'phase-f',
        'observation_scene': {'source_ns': source, 'points': raw},
        'tracks': [mature, partial],
    }
    memory = SceneMemory(lambda: provider)
    index = PolylineIndex([(0.0, 0.0, 0.0), (80.0, 0.0, 0.0)])

    memory.update([mature['source_footprints_raw'][0],
                   partial['source_footprints_raw'][0]],
                  index, 0.0, 1.0, .1, pose=(0.0, 0.0, 0.0),
                  stamp=source, now=source/1e9)

    assert (('phase-f', 2) not in memory.vehicles) is coalesced
    assert memory.debug['coalesced_same_body_split_ids'] == ([2] if coalesced else [])
    assert memory.debug['current_raw_solids'] == 2


def test_phase_f_same_body_split_survives_alternating_face_misses():
    source = 2_500_000_000
    owner = tracked_body(1, (10.0, 0.0), source, mature=True)
    owner.update(missed=True, age_s=.3)
    partial = tracked_body(2, (10.6, 0.0), source, mature=False)
    partial.update(missed=False, frames=13, observed_ns=source+100_000_000,
                   state_source_ns=source+100_000_000, age_s=.1)
    provider = {
        'source_stamp_ns': source+100_000_000,
        'tracker_session_id': 'phase-f-alternating-faces',
        'observation_scene': {
            'source_ns': source+100_000_000,
            'points': (owner['source_footprints_raw'][0]+
                       partial['source_footprints_raw'][0]),
        },
        'tracks': [owner, partial],
    }
    memory = SceneMemory(lambda: provider)
    index = PolylineIndex([(0.0, 0.0, 0.0), (80.0, 0.0, 0.0)])

    memory.update([owner['source_footprints_raw'][0],
                   partial['source_footprints_raw'][0]],
                  index, 0.0, 1.0, .1, pose=(0.0, 0.0, 0.0),
                  stamp=source+100_000_000, now=2.6)

    assert ('phase-f-alternating-faces', 2) not in memory.vehicles
    assert memory.debug['coalesced_same_body_split_ids'] == [2]
    assert memory.debug['current_raw_solids'] == 2


@pytest.mark.parametrize('road_conditioned',[False,True])
def test_phase_f_proven_split_survives_short_moving_fit_at_view_boundary(
        road_conditioned):
    source=2_550_000_000
    owner=tracked_body(1,(10.,0.),source,mature=True)
    partial=tracked_body(2,(10.6,.1),source,mature=False)
    partial.update(missed=False,frames=3,observed_ns=source,
        state_source_ns=source,age_s=0.)
    provider=dict(source_stamp_ns=source,
        tracker_session_id='phase-f-moving-split',
        observation_scene={'source_ns':source,'points':
            owner['source_footprints_raw'][0]+partial['source_footprints_raw'][0]},
        tracks=[owner,partial])
    memory=SceneMemory(lambda:provider)
    index=PolylineIndex([(0.,0.,0.),(80.,0.,0.)])
    memory.update([owner['source_footprints_raw'][0],
                   partial['source_footprints_raw'][0]],
        index,0.,1.,.1,pose=(0.,0.,0.),stamp=source,now=source/1e9)
    assert memory.debug['coalesced_same_body_split_ids']==[2]

    later=source+400_000_000
    owner_missed=dict(owner,missed=True,age_s=.4,
        state_source_ns=later,center_xy=[10.4,0.])
    partial_moving=dict(partial,motion='MOVING',missed=False,usable=True,
        velocity_valid=True,road_motion_conditioned=road_conditioned,frames=5,
        motion_sigma_mps=.8,velocity_xy_mps=[1.1,.01],
        observed_ns=later,state_source_ns=later,age_s=0.,
        center_xy=[10.8,.1])
    provider.update(source_stamp_ns=later,
        observation_scene={'source_ns':later,'points':
            partial_moving['source_footprints_raw'][0]},
        tracks=[owner_missed,partial_moving])
    memory.update(partial_moving['source_footprints_raw'],
        index,0.,1.,.1,pose=(0.,0.,0.),stamp=later,now=later/1e9)

    assert ('phase-f-moving-split',2) not in memory.vehicles
    assert memory.debug['coalesced_missed_alias_owners']==[dict(
        alias_id=2,owner_id=1,kind='same_body_split')]
    assert memory.debug['current_raw_solids']==1


@pytest.mark.parametrize('alias_center,coalesced', [
    ((11.6, 0.0), True),
    ((10.0, 3.5), False),
])
def test_phase_f_mature_id_coalesces_only_exact_simultaneous_unknown_birth_alias(
        alias_center, coalesced):
    source = 2_650_000_000
    owner_birth = tracked_body(1, (10.0, 0.0), source, mature=False)
    alias_birth = tracked_body(2, alias_center, source, mature=False)
    for track in (owner_birth, alias_birth):
        track.update(missed=False, observed_ns=source,
                     state_source_ns=source, age_s=0.0, frames=1)
    provider = {
        'source_stamp_ns': source,
        'tracker_session_id': 'phase-f-simultaneous-birth',
        'observation_scene': {'source_ns': source, 'points':
            owner_birth['source_footprints_raw'][0] +
            alias_birth['source_footprints_raw'][0]},
        'tracks': [owner_birth, alias_birth],
    }
    memory = SceneMemory(lambda: provider)
    index = PolylineIndex([(0.0, 0.0, 0.0), (80.0, 0.0, 0.0)])
    memory.update([owner_birth['source_footprints_raw'][0],
                   alias_birth['source_footprints_raw'][0]],
                  index, 0.0, 1.0, .1, pose=(0.0, 0.0, 0.0),
                  stamp=source, now=source/1e9)

    current_source = source + 5_500_000_000
    owner = tracked_body(1, (25.0, 0.0), current_source, mature=True)
    owner.update(frames=50, road_motion_conditioned=False,
                 velocity_xy_mps=[3.0, 0.0], motion_sigma_mps=.07)
    provider.update(
        source_stamp_ns=current_source,
        observation_scene={'source_ns': current_source,
            'points': owner['source_footprints_raw'][0]},
        tracks=[owner])
    memory.update(owner['source_footprints_raw'], index, 0.0, 1.0, .1,
                  pose=(0.0, 0.0, 0.0), stamp=current_source,
                  now=current_source/1e9)

    assert (('phase-f-simultaneous-birth', 2)
            not in memory.vehicles) is coalesced
    assert memory.debug['coalesced_unknown_birth_alias_ids'] == (
        [2] if coalesced else [])
    assert ('phase-f-simultaneous-birth', 1) in memory.vehicles
    assert memory.debug['current_raw_solids'] == 1


@pytest.mark.parametrize('mutation,coalesced', [
    (None, True),
    ('lateral_residual', False),
    ('delay', False),
    ('vehicle_model', False),
    ('first_seen_missed', False),
])
def test_phase_f_stable_motion_coalesces_only_backprojected_unknown_body(
        mutation,coalesced):
    source=2_675_000_000
    old=tracked_body(1,(10.0,0.0),source,mature=False)
    old.update(missed=mutation=='first_seen_missed',observed_ns=source,
        state_source_ns=source,age_s=0.0,frames=1)
    provider={'source_stamp_ns':source,
        'tracker_session_id':'phase-f-backprojected-handoff',
        'observation_scene':{'source_ns':source,
            'points':old['source_footprints_raw'][0]},'tracks':[old]}
    memory=SceneMemory(lambda:provider)
    index=PolylineIndex([(0.0,0.0,0.0),(80.0,0.0,0.0)])
    memory.update(old['source_footprints_raw'],index,0.0,1.0,.1,
        pose=(0.0,0.0,0.0),stamp=source,now=source/1e9)

    birth_source=source+200_000_000
    birth=tracked_body(2,(10.2,0.0),birth_source,mature=False)
    birth.update(missed=False,observed_ns=birth_source,
        state_source_ns=birth_source,age_s=0.0,frames=1)
    provider.update(source_stamp_ns=birth_source,
        observation_scene={'source_ns':birth_source,
            'points':birth['source_footprints_raw'][0]},tracks=[birth])
    memory.update(birth['source_footprints_raw'],index,0.0,1.0,.1,
        pose=(0.0,0.0,0.0),stamp=birth_source,now=birth_source/1e9)

    delay_s=4.1 if mutation=='delay' else 3.0
    current_source=source+round(delay_s*1e9)
    lateral=1.0 if mutation=='lateral_residual' else 0.0
    owner=tracked_body(2,(10.0+delay_s,lateral),current_source,mature=True)
    owner.update(frames=30,road_motion_conditioned=False,
        velocity_xy_mps=[1.0,0.0],motion_sigma_mps=.07)
    if mutation=='vehicle_model':owner['vehicle_length_model_m']+=.4
    provider.update(source_stamp_ns=current_source,
        observation_scene={'source_ns':current_source,
            'points':owner['source_footprints_raw'][0]},tracks=[owner])
    memory.update(owner['source_footprints_raw'],index,0.0,1.0,.1,
        pose=(0.0,0.0,0.0),stamp=current_source,now=current_source/1e9)

    assert (('phase-f-backprojected-handoff',1)
            not in memory.vehicles) is coalesced
    assert memory.debug['coalesced_track_handoff_ids']==(
        [1] if coalesced else [])
    assert ('phase-f-backprojected-handoff',2) in memory.vehicles
    assert memory.debug['current_raw_solids']==1


@pytest.mark.parametrize('new_center,coalesced', [
    ((12.7, 0.0), True),
    ((11.5, 3.5), False),
])
def test_phase_f_mature_id_coalesces_only_proven_unknown_alias_chain(
        new_center, coalesced):
    source = 2_700_000_000
    first = tracked_body(1, (10.0, 0.0), source, mature=False)
    middle = tracked_body(2, (11.2, 0.0), source, mature=False)
    for track in (first, middle):
        track.update(missed=False, observed_ns=source,
                     state_source_ns=source, age_s=0.0, frames=1)
    provider = {
        'source_stamp_ns': source,
        'tracker_session_id': 'phase-f-unknown-chain',
        'observation_scene': {'source_ns': source, 'points':
            first['source_footprints_raw'][0] +
            middle['source_footprints_raw'][0]},
        'tracks': [first, middle],
    }
    memory = SceneMemory(lambda: provider)
    index = PolylineIndex([(0.0, 0.0, 0.0), (80.0, 0.0, 0.0)])
    memory.update([first['source_footprints_raw'][0],
                   middle['source_footprints_raw'][0]],
                  index, 0.0, 1.0, .1, pose=(0.0, 0.0, 0.0),
                  stamp=source, now=source/1e9)

    handoff_source = source+1_300_000_000
    middle_fresh = dict(middle, center_xy=[11.5, 0.0], frames=4,
        observed_ns=handoff_source, state_source_ns=handoff_source)
    new = tracked_body(3, new_center, handoff_source, mature=False)
    new.update(missed=False, observed_ns=handoff_source,
               state_source_ns=handoff_source, age_s=0.0, frames=1)
    provider.update(source_stamp_ns=handoff_source,
        observation_scene={'source_ns':handoff_source,'points':
            middle_fresh['source_footprints_raw'][0]+
            new['source_footprints_raw'][0]},
        tracks=[middle_fresh,new])
    memory.update([middle_fresh['source_footprints_raw'][0],
                   new['source_footprints_raw'][0]],
                  index, 0.0, 1.0, .1, pose=(0.0, 0.0, 0.0),
                  stamp=handoff_source, now=handoff_source/1e9)

    mature_source=source+4_800_000_000
    owner=tracked_body(3, (20.0,new_center[1]), mature_source, mature=True)
    owner.update(frames=50, road_motion_conditioned=False,
                 velocity_xy_mps=[3.0,0.0], motion_sigma_mps=.07)
    provider.update(source_stamp_ns=mature_source,
        observation_scene={'source_ns':mature_source,
            'points':owner['source_footprints_raw'][0]},
        tracks=[owner])
    memory.update(owner['source_footprints_raw'],index,0.0,1.0,.1,
                  pose=(0.0,0.0,0.0),stamp=mature_source,
                  now=mature_source/1e9)

    for identifier in (1,2):
        assert (('phase-f-unknown-chain',identifier)
                not in memory.vehicles) is coalesced
    assert memory.debug['coalesced_unknown_chain_alias_ids']==(
        [1,2] if coalesced else [])
    assert ('phase-f-unknown-chain',3) in memory.vehicles
    assert memory.debug['current_raw_solids']==1


@pytest.mark.parametrize(
    'alias_frames,alias_sigma,road_conditioned,usable,coalesced', [
    (7, .369, False, True, True),
    (7, .369, False, False, True),
    (10, .1, True, False, False),
])
def test_phase_f_unknown_chain_coalesces_only_short_uncertain_moving_alias(
        alias_frames,alias_sigma,road_conditioned,usable,coalesced):
    source=2_750_000_000
    owner_birth=tracked_body(2,(10.0,0.0),source,mature=False)
    owner_birth.update(missed=False,observed_ns=source,
        state_source_ns=source,age_s=0.0,frames=1)
    provider={'source_stamp_ns':source,
        'tracker_session_id':'phase-f-short-moving-chain',
        'observation_scene':{'source_ns':source,
            'points':owner_birth['source_footprints_raw'][0]},
        'tracks':[owner_birth]}
    memory=SceneMemory(lambda:provider)
    index=PolylineIndex([(0.0,0.0,0.0),(80.0,0.0,0.0)])
    memory.update(owner_birth['source_footprints_raw'],index,0.0,1.0,.1,
        pose=(0.0,0.0,0.0),stamp=source,now=source/1e9)

    edge_source=source+1_000_000_000
    owner_face=dict(owner_birth,center_xy=[11.0,0.0],frames=7,
        observed_ns=edge_source,state_source_ns=edge_source)
    alias_birth=tracked_body(3,(12.0,0.0),edge_source,mature=False)
    alias_birth.update(missed=False,observed_ns=edge_source,
        state_source_ns=edge_source,age_s=0.0,frames=1)
    provider.update(source_stamp_ns=edge_source,
        observation_scene={'source_ns':edge_source,'points':
            owner_face['source_footprints_raw'][0]+
            alias_birth['source_footprints_raw'][0]},
        tracks=[owner_face,alias_birth])
    memory.update([owner_face['source_footprints_raw'][0],
                   alias_birth['source_footprints_raw'][0]],
        index,0.0,1.0,.1,pose=(0.0,0.0,0.0),stamp=edge_source,
        now=edge_source/1e9)

    moving_source=edge_source+500_000_000
    alias_moving=dict(alias_birth,motion='MOVING',usable=usable,
        velocity_valid=True,velocity_xy_mps=[1.7,0.0],
        motion_sigma_mps=alias_sigma,frames=alias_frames,
        road_motion_conditioned=road_conditioned,
        center_xy=[12.8,0.0],observed_ns=moving_source,
        state_source_ns=moving_source)
    provider.update(source_stamp_ns=moving_source,
        observation_scene={'source_ns':moving_source,
            'points':alias_moving['source_footprints_raw'][0]},
        tracks=[alias_moving])
    memory.update(alias_moving['source_footprints_raw'],index,0.0,1.0,.1,
        pose=(0.0,0.0,0.0),stamp=moving_source,now=moving_source/1e9)

    mature_source=source+5_000_000_000
    owner=tracked_body(2,(20.0,0.0),mature_source,mature=True)
    owner.update(frames=50,road_motion_conditioned=False,
        velocity_xy_mps=[3.0,0.0],motion_sigma_mps=.07)
    provider.update(source_stamp_ns=mature_source,
        observation_scene={'source_ns':mature_source,
            'points':owner['source_footprints_raw'][0]},tracks=[owner])
    memory.update(owner['source_footprints_raw'],index,0.0,1.0,.1,
        pose=(0.0,0.0,0.0),stamp=mature_source,now=mature_source/1e9)

    assert (('phase-f-short-moving-chain',3)
            not in memory.vehicles) is coalesced
    assert memory.debug['coalesced_unknown_chain_alias_ids']==(
        [3] if coalesced else [])
    assert ('phase-f-short-moving-chain',2) in memory.vehicles
    assert memory.debug['current_raw_solids']==1


def test_phase_f_proven_split_survives_fresh_stale_face_then_miss():
    source = 2_800_000_000
    owner = tracked_body(1, (10.0, 0.0), source, mature=True)
    partial = tracked_body(2, (10.6, 0.0), source, mature=False)
    partial.update(missed=False, frames=3, observed_ns=source,
                   state_source_ns=source, age_s=.1)
    provider = {
        'source_stamp_ns': source,
        'tracker_session_id': 'phase-f-stale-face',
        'observation_scene': {'source_ns': source, 'points':
            owner['source_footprints_raw'][0]+partial['source_footprints_raw'][0]},
        'tracks': [owner, partial],
    }
    memory = SceneMemory(lambda: provider)
    index = PolylineIndex([(0.0, 0.0, 0.0), (80.0, 0.0, 0.0)])
    memory.update([owner['source_footprints_raw'][0],
                   partial['source_footprints_raw'][0]],
                  index, 0.0, 1.0, .1, pose=(0.0, 0.0, 0.0),
                  stamp=source, now=source/1e9)
    assert memory.debug['coalesced_same_body_split_ids'] == [2]

    # The moving owner advances while the other visible face stays at its
    # prior location for one source.  It is no longer coincident with the
    # owner, but remains coincident with the exact previously proven split.
    fresh_source = source+600_000_000
    owner_fresh = dict(owner, center_xy=[14.0, 0.0],
                       observed_ns=fresh_source,
                       state_source_ns=fresh_source, frames=26)
    partial_fresh = dict(partial, frames=4, observed_ns=fresh_source,
                         state_source_ns=fresh_source, age_s=.1)
    provider.update(source_stamp_ns=fresh_source,
        observation_scene={'source_ns':fresh_source,'points':
            owner_fresh['source_footprints_raw'][0]+
            partial_fresh['source_footprints_raw'][0]},
        tracks=[owner_fresh,partial_fresh])
    memory.update([owner_fresh['source_footprints_raw'][0],
                   partial_fresh['source_footprints_raw'][0]],
                  index, 0.0, 1.0, .1, pose=(0.0, 0.0, 0.0),
                  stamp=fresh_source, now=fresh_source/1e9)
    assert ('phase-f-stale-face',2) not in memory.vehicles
    assert memory.debug['coalesced_missed_alias_ids'] == [2]

    missed_source=fresh_source+250_000_000
    partial_missed=dict(partial_fresh,missed=True,age_s=.35)
    owner_later=dict(owner_fresh,center_xy=[15.0,0.0],
                     observed_ns=missed_source,state_source_ns=missed_source,
                     frames=28)
    provider.update(source_stamp_ns=missed_source,
        observation_scene={'source_ns':missed_source,'points':
            owner_later['source_footprints_raw'][0]},
        tracks=[owner_later,partial_missed])
    memory.update(owner_later['source_footprints_raw'],
                  index, 0.0, 1.0, .1, pose=(0.0, 0.0, 0.0),
                  stamp=missed_source, now=missed_source/1e9)
    assert ('phase-f-stale-face',2) not in memory.vehicles
    assert memory.debug['coalesced_missed_alias_ids'] == [2]
    assert memory.debug['current_raw_solids'] == 1


@pytest.mark.parametrize('next_center,coalesced', [
    ((12.0, 0.0), True),
    ((10.0, 3.5), False),
])
def test_phase_f_scene_memory_coalesces_only_proven_track_handoff(
        next_center, coalesced):
    source = 3_000_000_000
    old = tracked_body(1, (10.0, 0.0), source, mature=True)
    old['road_motion_conditioned'] = False
    provider = {
        'source_stamp_ns': source,
        'tracker_session_id': 'phase-f-handoff',
        'observation_scene': {
            'source_ns': source,
            'points': old['source_footprints_raw'][0],
        },
        'tracks': [old],
    }
    memory = SceneMemory(lambda: provider)
    index = PolylineIndex([(0.0, 0.0, 0.0), (80.0, 0.0, 0.0)])
    memory.update(old['source_footprints_raw'], index, 0.0, 1.0, .1,
                  pose=(0.0, 0.0, 0.0), stamp=source, now=source/1e9)

    current_source = source+2_000_000_000
    current = tracked_body(2, next_center, current_source, mature=True)
    old_missed = dict(old, missed=True, usable=False,
                      center_xy=[10.5, 0.0], observed_ns=source)
    provider.update(
        source_stamp_ns=current_source,
        observation_scene={
            'source_ns': current_source,
            'points': (old_missed['source_footprints_raw'][0]+
                       current['source_footprints_raw'][0]),
        },
        tracks=[old_missed, current],
    )
    memory.update([old_missed['source_footprints_raw'][0],
                   current['source_footprints_raw'][0]],
                  index, 0.0, 1.0, .1,
                  pose=(0.0, 0.0, 0.0), stamp=current_source,
                  now=current_source/1e9)

    assert (('phase-f-handoff', 1) not in memory.vehicles) is coalesced
    assert memory.debug['coalesced_track_handoff_ids'] == ([1] if coalesced else [])
    assert ('phase-f-handoff', 2) in memory.vehicles

    if coalesced:
        # Once the old ID was positively matched, later missed predictions of
        # that alias cannot recreate a growing stale envelope, including
        # after a one-source tracker omission.  Current raw pieces remain in
        # the collision input on every update.
        gap_source = current_source+250_000_000
        current_gap = dict(current, center_xy=[13.0, 0.0],
                           observed_ns=gap_source,
                           state_source_ns=gap_source)
        provider.update(
            source_stamp_ns=gap_source,
            observation_scene={
                'source_ns': gap_source,
                'points': current_gap['source_footprints_raw'][0],
            },
            tracks=[current_gap],
        )
        memory.update(current_gap['source_footprints_raw'],
                      index, 0.0, 1.0, .1,
                      pose=(0.0, 0.0, 0.0), stamp=gap_source,
                      now=gap_source/1e9)
        assert memory.debug['coalesced_missed_alias_ids'] == [1]

        later_source = current_source+500_000_000
        old_later = dict(old_missed, center_xy=[18.0, 0.0],
                         observed_ns=source, state_source_ns=source)
        current_later = dict(current, center_xy=[14.0, 0.0],
                             observed_ns=later_source,
                             state_source_ns=later_source)
        provider.update(
            source_stamp_ns=later_source,
            observation_scene={
                'source_ns': later_source,
                'points': (old_later['source_footprints_raw'][0]+
                           current_later['source_footprints_raw'][0]),
            },
            tracks=[old_later, current_later],
        )
        memory.update([old_later['source_footprints_raw'][0],
                       current_later['source_footprints_raw'][0]],
                      index, 0.0, 1.0, .1,
                      pose=(0.0, 0.0, 0.0), stamp=later_source,
                      now=later_source/1e9)

        assert ('phase-f-handoff', 1) not in memory.vehicles
        assert memory.debug['coalesced_missed_alias_ids'] == [1]
        assert memory.debug['current_raw_solids'] == 2


def test_first_seen_missed_record_has_no_handoff_identity_and_stays_fail_closed():
    source = 6_000_000_000
    missed = tracked_body(1, (20.0, 0.0), source, mature=False)
    provider = {
        'source_stamp_ns': source,
        'tracker_session_id': 'phase-f-missed',
        'observation_scene': {
            'source_ns': source,
            'points': missed['source_footprints_raw'][0],
        },
        'tracks': [missed],
    }
    memory = SceneMemory(lambda: provider)
    index = PolylineIndex([(0.0, 0.0, 0.0), (80.0, 0.0, 0.0)])
    memory.update(missed['source_footprints_raw'], index, 0.0, 1.0, .1,
                  pose=(0.0, 0.0, 0.0), stamp=source, now=source/1e9)

    next_source = source+100_000_000
    current = tracked_body(2, (40.0, 0.0), next_source, mature=True)
    provider.update(
        source_stamp_ns=next_source,
        observation_scene={
            'source_ns': next_source,
            'points': current['source_footprints_raw'][0],
        },
        tracks=[current],
    )
    memory.update(current['source_footprints_raw'], index, 0.0, 1.0, .1,
                  pose=(0.0, 0.0, 0.0), stamp=next_source,
                  now=next_source/1e9)

    assert set(memory.vehicles) == {
        ('phase-f-missed', 1), ('phase-f-missed', 2),
    }
    assert memory.debug['coalesced_track_handoff_ids'] == []
