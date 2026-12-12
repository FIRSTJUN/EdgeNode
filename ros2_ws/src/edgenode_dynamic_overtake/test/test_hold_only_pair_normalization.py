"""HOLD-only normalization never turns pair identity into motion permission."""
import copy
from dataclasses import replace
import json
import math
from pathlib import Path

import numpy as np
import pytest
from shapely.geometry import Polygon
from shapely.ops import nearest_points, unary_union

import edgenode_dynamic_overtake.duplicate_partial_surface as duplicate
from edgenode_dynamic_overtake.identity_hold import (
    FLAG_KEY, HOLD_ONLY_BASIS, HOLD_ONLY_EVIDENCE_KIND, IdentityHoldState,
    derive_identity_flag, validate_identity_flag)
from edgenode_dynamic_tracking.kinematics import Observation
from test_unconditioned_turning_ambiguity import fixture, _shift


RECEIPT = Path(__file__).parent / 'data' / (
    'd100-r8-hold-only-pair-normalization.json')


def _start_fixture():
    value, tracker, observations, models, sidecars = fixture()
    tracker.heading_provider = lambda center: math.atan2(
        tracker.tracks[1].state[3], tracker.tracks[1].state[2])
    assert tracker.predict_track(tracker.tracks[1], value['source_ns'])[2]
    # Exercise the physical-pair contract rather than exact timestamp
    # equality: roof is the recorded paired frame 1 ms after main/tracking.
    sidecars[1]['components'][0]['frame_source_ns'] += 1_000_000
    return value, tracker, observations, models, sidecars


def _merge(value, tracker, observations, models, sidecars, *, owners=None,
           state=None, identity=True, tracks=None, process_modes=None):
    return duplicate.merge_unowned_duplicate_partials(
        observations, ([None] * len(observations)
                       if owners is None else owners), models,
        tracker.tracks if tracks is None else tracks, value['source_ns'],
        tracker.process_modes if process_modes is None else process_modes,
        tracker.source_ns, tracker, 4.93, 2.12,
        source_provenance=sidecars, identity_hold_enabled=identity,
        hold_only_state=state, return_hold_only_state=True)


def _advance_inputs(value, tracker, observations, models, sidecars,
                    dt_ns=100_000_000):
    dt = dt_ns / 1e9
    vector = dt * tracker.tracks[1].state[2:]
    advanced = [_shift(observation, model, sidecar, vector)
                for observation, model, sidecar in
                zip(observations, models, sidecars)]
    next_value = dict(value, source_ns=value['source_ns'] + dt_ns)
    next_observations = [row[0] for row in advanced]
    next_models = [row[1] for row in advanced]
    next_sidecars = [row[2] for row in advanced]
    for index, sidecar in enumerate(next_sidecars):
        component = sidecar['components'][0]
        component['frame_source_ns'] += dt_ns
        component['frame_status_seq'] += 1
        component['frame_seq'] += 1
        component['frame_obstacle_digest'] = f'{index + 11:064x}'
    return next_value, next_observations, next_models, next_sidecars


def _start_and_update():
    value, tracker, observations, models, sidecars = _start_fixture()
    combined, owners, evidence, state = _merge(
        value, tracker, observations, models, sidecars)
    assert len(combined) == 1 and evidence[0]['hold_only_pair_normalization_start']
    tracker.update(value['source_ns'], combined, source_owners=owners)
    return value, tracker, observations, models, sidecars, evidence[0], state


def _union(observation):
    return unary_union([Polygon(piece) for piece in observation.footprints])


def _original_status_from_evidence(evidence):
    component = evidence['exact_cross_sensor_provenance']['components'][0]
    return dict(source_stamp_ns=component['frame_source_ns'],
        state=component['frame_status_state'],
        session_id=component['frame_session_id'],
        status_seq=component['frame_status_seq'],frame_seq=component['frame_seq'],
        obstacle_digest=component['frame_obstacle_digest'])


def _snapshot(source_ns, evidence):
    return dict(source_stamp_ns=source_ns, ready=True,
        tracks=[dict(id=1,motion='MOVING',observed_ns=source_ns,
            state_source_ns=source_ns,missed=False,
            road_motion_conditioned=evidence['current_prediction_conditioned'],
            usable=True)],
        source_support_association=dict(merged_views=[evidence]))


def test_closed_r8_receipt_seals_actual_start_and_required_link_fail_close():
    value = json.loads(RECEIPT.read_text())
    assert value['start_source_ns'] == 1795549208319000000
    assert value['physical_source_span_ns'] == 1_000_000
    assert value['tracking_gap_ns'] == 124_000_000
    assert value['actual_start_metrics'][
        'raw_union_minimum_rotated_spans_m'] == pytest.approx(
            [1.8420163594337284, 4.301499703040224])
    assert value['actual_start_metrics']['merged_raw_piece_count'] == 8
    assert value['first_same_owner_source_ns'] == 1795549209864000000
    assert value['first_required_fail_closed_source_ns'] == 1795549209982000000
    assert value['first_required_fail_closed_reason'] == 'DIFFERENT_NATIVE_LINK'


def test_conditioned_start_is_stop_only_and_primary_kf_update_is_bit_exact():
    value, tracker, observations, models, sidecars = _start_fixture()
    before_state = tracker.tracks[1].state.copy()
    before_covariance = tracker.tracks[1].covariance.copy()
    combined, owners, evidence, state = _merge(
        value, tracker, observations, models, sidecars)
    assert len(combined) == 1 and owners == [None]
    assert len(combined[0].footprints) == 7
    assert np.array_equal(tracker.tracks[1].state, before_state)
    assert np.array_equal(tracker.tracks[1].covariance, before_covariance)
    proof = evidence[0]
    assert proof['kind'] == duplicate.HOLD_ONLY_KIND
    assert proof['identity_ambiguous_stop_required'] is True
    assert proof['motion_permission'] is False
    assert proof['identity_not_resolved'] is True
    assert proof['hold_only_pair_normalization_start'] is True
    assert proof['current_prediction_conditioned'] is True
    assert proof['owner_metadata_remains_unowned'] is True
    assert proof['full_production_hungarian_global_equivalence_proven'] is True
    provenance = proof['exact_cross_sensor_provenance']
    assert provenance['main_and_roof_sources_equal_tracking_source'] is False
    assert provenance['physical_source_span_ns'] == 1_000_000
    assert state['owner_identifier'] == 1
    assert state['previous_source_ns'] == value['source_ns']

    baseline = copy.deepcopy(tracker)
    primary = proof['primary_source_observation_index']
    baseline.update(value['source_ns'], [observations[primary]],
                    source_owners=[None])
    tracks = tracker.update(value['source_ns'], combined,
                            source_owners=owners)
    assert [track.identifier for track in tracks] == [1]
    assert tracker._next_id == baseline._next_id == 2
    assert np.array_equal(tracker.tracks[1].state, baseline.tracks[1].state)
    assert np.array_equal(tracker.tracks[1].covariance,
                          baseline.tracks[1].covariance)


def test_same_source_atomic_flag_strictly_validates_new_start_schema():
    value, tracker, observations, models, sidecars = _start_fixture()
    _, _, evidence, _ = _merge(
        value, tracker, observations, models, sidecars)
    proof = evidence[0]
    snapshot = _snapshot(value['source_ns'], proof)
    original = _original_status_from_evidence(proof)
    flag = derive_identity_flag(snapshot, original)
    assert flag == dict(source_ns=value['source_ns'],basis=HOLD_ONLY_BASIS,
        stop_required=True,evidence_kind=HOLD_ONLY_EVIDENCE_KIND,
        source_association_evidence_index=0)
    snapshot[FLAG_KEY] = flag
    assert validate_identity_flag(snapshot, value['source_ns'], original) == flag


@pytest.mark.parametrize('mutation', (
    'kind', 'body_mrr', 'hungarian', 'raw_count', 'physical_span',
    'flag_source', 'missing_flag'))
def test_malformed_hold_only_evidence_or_flag_is_terminal_invalid(mutation):
    value, tracker, observations, models, sidecars = _start_fixture()
    _, _, evidence, _ = _merge(
        value, tracker, observations, models, sidecars)
    proof = evidence[0]
    snapshot = _snapshot(value['source_ns'], proof)
    original = _original_status_from_evidence(proof)
    snapshot[FLAG_KEY] = derive_identity_flag(snapshot, original)
    if mutation == 'kind':
        proof['kind'] = 'UNKNOWN_STOP_CLAIM'
    elif mutation == 'body_mrr':
        proof['raw_union_minimum_rotated_spans_m'][0] = 2.120001
    elif mutation == 'hungarian':
        proof['full_production_hungarian_global_equivalence_proven'] = False
    elif mutation == 'raw_count':
        proof['merged_footprint_count'] += 1
    elif mutation == 'physical_span':
        proof['exact_cross_sensor_provenance']['physical_source_span_ns'] += 1
    elif mutation == 'flag_source':
        snapshot[FLAG_KEY]['source_ns'] += 1
    elif mutation == 'missing_flag':
        del snapshot[FLAG_KEY]
    with pytest.raises(ValueError):
        validate_identity_flag(snapshot, value['source_ns'], original)


def test_continuation_repeats_stop_and_preserves_unowned_then_same_owner():
    (value, tracker, observations, models, sidecars,
     _, state) = _start_and_update()
    next_value, next_observations, next_models, next_sidecars = _advance_inputs(
        value, tracker, observations, models, sidecars)
    combined, owners, evidence, next_state = _merge(
        next_value, tracker, next_observations, next_models, next_sidecars,
        state=state)
    assert len(combined) == 1 and owners == [None]
    proof = evidence[0]
    assert proof['hold_only_pair_normalization_continuation'] is True
    assert proof['identity_ambiguous_stop_required'] is True
    assert proof['previous_hold_source_ns'] == value['source_ns']
    assert proof['exact_cross_sensor_provenance'][
        'per_sensor_session_unchanged_and_sequences_strictly_increasing'] is True
    tracker.update(next_value['source_ns'], combined, source_owners=owners)

    third_value, third_observations, third_models, third_sidecars = _advance_inputs(
        next_value, tracker, next_observations, next_models, next_sidecars)
    for model in third_models:
        model['raw_support_owner'] = 1
    combined, owners, evidence, third_state = _merge(
        third_value, tracker, third_observations, third_models, third_sidecars,
        owners=[1, 1], state=next_state)
    assert len(combined) == 1 and owners == [1]
    assert evidence[0]['owner_metadata_remains_unowned'] is False
    assert evidence[0]['preserved_source_owner'] == 1
    assert evidence[0]['no_owner_alias_created'] is True
    assert third_state['owner_identifier'] == 1


def test_continuation_token_and_session_are_independently_validated():
    (value, tracker, observations, models, sidecars,
     _, state) = _start_and_update()
    next_value, next_observations, next_models, next_sidecars = _advance_inputs(
        value, tracker, observations, models, sidecars)
    _, _, evidence, _ = _merge(
        next_value, tracker, next_observations, next_models, next_sidecars,
        state=state)
    proof = evidence[0]
    snapshot = _snapshot(next_value['source_ns'], proof)
    original = _original_status_from_evidence(proof)
    snapshot[FLAG_KEY] = derive_identity_flag(snapshot, original)
    assert validate_identity_flag(
        snapshot, next_value['source_ns'], original) is not None
    corrupted = copy.deepcopy(snapshot)
    provenance = corrupted['source_support_association']['merged_views'][0][
        'exact_cross_sensor_provenance']
    provenance['previous_components'][0]['frame_session_id'] = 'wrong-session'
    with pytest.raises(ValueError):
        validate_identity_flag(corrupted, next_value['source_ns'], original)


def test_hold_only_evidence_disappearance_is_restart_only_not_clean_recovery():
    value, tracker, observations, models, sidecars = _start_fixture()
    _, _, evidence, _ = _merge(
        value, tracker, observations, models, sidecars)
    snapshot = _snapshot(value['source_ns'], evidence[0])
    flag = derive_identity_flag(snapshot,
        _original_status_from_evidence(evidence[0]))
    state = IdentityHoldState()
    state.activate(flag, 'test', expected_owner_id=1)
    next_source = value['source_ns'] + 100_000_000
    clean = dict(source_stamp_ns=next_source,ready=True,
        tracks=[dict(id=1,motion='MOVING',observed_ns=next_source,
            state_source_ns=next_source,missed=False,
            road_motion_conditioned=True,usable=True)],
        source_support_association=dict(merged_views=[]))
    assert not state.observe_clean(next_source, clean,
                                   stationary=True, steady_ns=300_000_000)
    assert state.active and state.terminal and state.restart_required
    assert state.reason == 'D_HOLD_ONLY_NORMALIZATION_EVIDENCE_LOST'


@pytest.mark.parametrize('defect', (
    'disabled', 'source_delta', 'role_swap', 'rear', 'prejoined',
    'not_ready', 'digest_reuse', 'digest_mismatch', 'mixed_component',
    'different_link', 'nan_heading', 'body_mrr'))
def test_start_contract_defects_never_normalize_or_create_permission(
        defect, monkeypatch):
    value, tracker, observations, models, sidecars = _start_fixture()
    identity = True
    if defect == 'disabled':
        identity = False
    elif defect == 'source_delta':
        sidecars[1]['components'][0]['frame_source_ns'] = (
            value['source_ns'] + 20_000_001)
    elif defect == 'role_swap':
        sidecars.reverse()
    elif defect == 'rear':
        sidecars[1]['components'][0]['sensor_kind'] = 'roof_rear'
    elif defect == 'prejoined':
        sidecars[1]['prejoined'] = True
    elif defect == 'not_ready':
        sidecars[1]['components'][0]['frame_status_state'] = 'HOLD_STALE'
    elif defect == 'digest_reuse':
        sidecars[1]['components'][0]['piece_sha256'] = tuple(
            [sidecars[0]['components'][0]['piece_sha256'][0]]
            + list(sidecars[1]['components'][0]['piece_sha256'][1:]))
    elif defect == 'digest_mismatch':
        sidecars[1]['components'][0]['piece_sha256'] = tuple(
            ['f' * 64] + list(
                sidecars[1]['components'][0]['piece_sha256'][1:]))
    elif defect == 'mixed_component':
        sidecars[1]['components'] += (
            copy.deepcopy(sidecars[1]['components'][0]),)
    elif defect == 'different_link':
        models[1]['native_link'] = 'DIFFERENT_LINK'
    elif defect == 'nan_heading':
        models[1]['native_heading_rad'] = float('nan')
    elif defect == 'body_mrr':
        monkeypatch.setattr(duplicate, '_minimum_rotated_spans',
                            lambda shape: (2.12000001, 4.3))
    combined, owners, evidence, state = _merge(
        value, tracker, observations, models, sidecars, identity=identity)
    assert len(combined) == 2 and owners == [None, None]
    assert evidence == [] and state is None


@pytest.mark.parametrize('defect', (
    'session', 'status_seq', 'frame_seq', 'source_order', 'gap'))
def test_continuity_breaks_fail_closed_and_leave_two_hypotheses(defect):
    (value, tracker, observations, models, sidecars,
     _, state) = _start_and_update()
    gap = 150_000_001 if defect == 'gap' else 100_000_000
    next_value, next_observations, next_models, next_sidecars = _advance_inputs(
        value, tracker, observations, models, sidecars, gap)
    component = next_sidecars[0]['components'][0]
    if defect == 'session':
        component['frame_session_id'] = 'new-session'
    elif defect == 'status_seq':
        component['frame_status_seq'] -= 1
    elif defect == 'frame_seq':
        component['frame_seq'] -= 1
    elif defect == 'source_order':
        component['frame_source_ns'] -= gap
    combined, owners, evidence, next_state = _merge(
        next_value, tracker, next_observations, next_models, next_sidecars,
        state=state)
    assert len(combined) == 2 and owners == [None, None]
    assert evidence == [] and next_state is None


@pytest.mark.parametrize('geometry', (
    'adjacent', 'nose_tail', 'contact', 'nonoverlap', 'crossing'))
def test_distinct_or_crossing_bodies_fail_the_physical_pair_proof(geometry):
    value, tracker, observations, models, sidecars = _start_fixture()
    yaw = models[1]['native_heading_rad']
    forward = np.array((math.cos(yaw), math.sin(yaw)))
    left = np.array((-forward[1], forward[0]))
    if geometry == 'crossing':
        models[1]['native_heading_rad'] += .2
    else:
        vector = {'adjacent': 2.2 * left, 'nose_tail': 4.93 * forward,
                  'nonoverlap': 3. * left}.get(geometry)
        if geometry == 'contact':
            far, far_model, far_sidecar = _shift(
                observations[1], models[1], sidecars[1], 5. * left)
            first_point, second_point = nearest_points(
                _union(observations[0]), _union(far))
            vector = np.asarray(first_point.coords[0]) - np.asarray(
                second_point.coords[0]) + 5. * left
        observations[1], models[1], sidecars[1] = _shift(
            observations[1], models[1], sidecars[1], vector)
    combined, owners, evidence, state = _merge(
        value, tracker, observations, models, sidecars)
    assert len(combined) == 2 and owners == [None, None]
    assert evidence == [] and state is None


def test_reversed_order_is_stable_but_third_or_competing_track_fails_closed():
    value, tracker, observations, models, sidecars = _start_fixture()
    combined, owners, evidence, _ = _merge(
        value, tracker, list(reversed(observations)), list(reversed(models)),
        list(reversed(sidecars)))
    assert len(combined) == 1 and owners == [None]
    assert combined[0].center_xy == observations[0].center_xy
    assert evidence[0]['primary_source_observation_index'] == 1

    value, tracker, observations, models, sidecars = _start_fixture()
    third = Observation((999., 999.), (), (999., 999.), 4.93, 2.12)
    combined, owners, evidence, state = _merge(
        value, tracker, observations + [third], models,
        sidecars + [None])
    assert len(combined) == 3 and evidence == [] and state is None

    value, tracker, observations, models, sidecars = _start_fixture()
    competitor = copy.deepcopy(tracker.tracks[1])
    competitor.identifier = 2
    tracker.tracks[2] = competitor
    tracker.process_modes[2] = False
    combined, owners, evidence, state = _merge(
        value, tracker, observations, models, sidecars)
    assert len(combined) == 2 and evidence == [] and state is None


def test_two_pairs_fail_closed_and_equal_association_cost_uses_input_order(
        monkeypatch):
    value, tracker, observations, models, sidecars = _start_fixture()
    expanded_observations = observations + copy.deepcopy(observations)
    expanded_models = models + copy.deepcopy(models)
    expanded_sidecars = sidecars + copy.deepcopy(sidecars)
    combined, owners, evidence, state = _merge(
        value, tracker, expanded_observations, expanded_models,
        expanded_sidecars)
    assert len(combined) == 4 and owners == [None] * 4
    assert evidence == [] and state is None

    value, tracker, observations, models, sidecars = _start_fixture()
    original = duplicate._hold_only_gate_proof

    def tied(*args, **kwargs):
        proof = original(*args, **kwargs)
        if proof is not None:
            proof['original_association_gate_costs'] = [1., 1.]
        return proof

    monkeypatch.setattr(duplicate, '_hold_only_gate_proof', tied)
    combined, owners, evidence, _ = _merge(
        value, tracker, observations, models, sidecars)
    assert len(combined) == 1 and owners == [None]
    assert combined[0].center_xy == observations[0].center_xy
    assert evidence[0]['primary_source_observation_index'] == 0


def test_same_owner_mixed_owner_or_third_observation_is_never_suppressed():
    (value, tracker, observations, models, sidecars,
     _, state) = _start_and_update()
    next_value, next_observations, next_models, next_sidecars = _advance_inputs(
        value, tracker, observations, models, sidecars)
    for model in next_models:
        model['raw_support_owner'] = 1
    for owners in ([1, None], [1, 2]):
        combined, _, evidence, next_state = _merge(
            next_value, tracker, next_observations, next_models,
            next_sidecars, owners=owners, state=state)
        assert len(combined) == 2 and evidence == [] and next_state is None
    third = Observation((999., 999.), (), (999., 999.), 4.93, 2.12)
    combined, _, evidence, next_state = _merge(
        next_value, tracker, next_observations + [third], next_models,
        next_sidecars + [None], owners=[1, 1, None], state=state)
    assert len(combined) == 3 and evidence == [] and next_state is None


def test_scene_memory_keeps_one_vehicle_all_raw_solids_without_static_ghost():
    from edgenode_dynamic_overtake.scene_memory import SceneMemory
    from edgenode_planning.lane_geometry import PolylineIndex
    value, tracker, observations, models, sidecars = _start_fixture()
    combined, owners, _, _ = _merge(
        value, tracker, observations, models, sidecars)
    raw = [list(map(list, piece)) for piece in combined[0].footprints]
    provider = dict(source_stamp_ns=value['source_ns'],
        tracker_session_id='hold-only-source',
        observation_scene=dict(source_ns=value['source_ns'],
                               points=[point for piece in raw for point in piece]),
        tracks=[dict(id=1, observed_ns=value['source_ns'],
                     state_source_ns=value['source_ns'],
                     source_footprints_raw=raw, missed=False, motion='MOVING')])
    memory = SceneMemory(lambda: provider)
    index = PolylineIndex([(205., 1650., 0.), (205., 1500., 0.)])
    pose = (205., 1616., -math.pi / 2)
    memory.update(raw, index, index.project(pose[:2]), 10., .4,
                  pose=pose, stamp=value['source_ns'],
                  now=value['source_ns'] / 1e9)
    assert len(combined[0].footprints) == sum(
        len(observation.footprints) for observation in observations)
    assert len(memory.vehicles) == 1
    assert not memory.static.tracks
