"""Actual R8 one-source conditioned-to-unconditioned identity ambiguity."""
import copy
from dataclasses import replace
import json
import math
from pathlib import Path

import numpy as np
import pytest
from shapely.geometry import Polygon

import edgenode_dynamic_overtake.duplicate_partial_surface as duplicate
from edgenode_dynamic_overtake.component_provenance import (
    AMBIGUITY_BASIS, AMBIGUITY_KIND, piece_sha256)
from edgenode_dynamic_overtake.motion_occupancy import future_fixed_pieces
from edgenode_dynamic_overtake.road_kinematics import RoadObstacleTracking
from edgenode_dynamic_overtake.road_kinematics import measurement, point_measurement
from edgenode_dynamic_overtake.traffic import projected_piece
from edgenode_dynamic_overtake.vehicle_observation import PartialVehicleObservation
from edgenode_dynamic_tracking.kinematics import Observation, Track


DATA = Path(__file__).parent / 'data' / (
    'd100-r8-unconditioned-turning-ambiguity.json')
TURNING_SOURCE = '1795549209151000000'
NEXT_SOURCE = '1795549209277000000'


def _observation(row):
    return PartialVehicleObservation(
        tuple(row['center_xy']),
        tuple(tuple(tuple(point) for point in piece)
              for piece in row['footprints']),
        tuple(row['surface_center_xy']), row['model_length_m'],
        row['model_width_m'],
        tuple(tuple(axis) for axis in row['point_axes']),
        tuple((tuple(item['axis']), item['low'], item['high'])
              for item in row['interval_axes']))


def _sidecar(row):
    value = copy.deepcopy(row)
    value['components'] = tuple(value['components'])
    for component in value['components']:
        component['footprint_indices'] = tuple(component['footprint_indices'])
        component['piece_sha256'] = tuple(component['piece_sha256'])
    return value


def fixture(source=TURNING_SOURCE):
    value = copy.deepcopy(json.loads(DATA.read_text())['sources'][source])
    observations = [_observation(row) for row in value['observations']]
    sidecars = [_sidecar(row) for row in value['component_provenance']]
    models = copy.deepcopy(value['models'])
    before = value['filter_before']
    tracker = RoadObstacleTracking(
        heading_provider=lambda center: models[0]['native_heading_rad'])
    tracker.measurement_var = before['measurement_var']
    tracker.acceleration_var = before['acceleration_var']
    tracker.lateral_var = before['lateral_var']
    tracker.max_missed_ns = before['max_missed_ns']
    tracker.source_ns = before['source_ns']
    tracker._next_id = before['_next_id']
    tracker.source_support_association = True
    row = before['tracks']['1']
    track = Track(row['identifier'], np.asarray(row['state'], dtype=float),
        np.asarray(row['covariance'], dtype=float), row['first_ns'],
        row['observed_ns'], row['frames'], _observation(row['observation']),
        history=[(stamp, tuple(position)) for stamp, position in row['history']],
        motion_velocity=np.asarray(row['motion_velocity'], dtype=float),
        motion_sigma=(math.inf if row['motion_sigma'] is None
                      else row['motion_sigma']))
    track.motion_history_variances = [tuple(item) for item in
                                      row['motion_history_variances']]
    track.axis_motion_evidence = row['axis_motion_evidence']
    tracker.tracks = {1: track}
    tracker.process_modes = {int(key): enabled for key, enabled in
                             before['process_modes'].items()}
    tracker.axis_histories = {int(key): dict(
        axis=np.asarray(history['axis'], dtype=float),
        rows=[tuple(item) for item in history['rows']])
        for key, history in before['axis_histories'].items()}
    return value, tracker, observations, models, sidecars


def merge(value, tracker, observations, models, sidecars, **overrides):
    return duplicate.merge_unowned_duplicate_partials(
        observations, overrides.get('owners', [None, None]), models,
        overrides.get('tracks', tracker.tracks), value['source_ns'],
        overrides.get('process_modes', tracker.process_modes),
        overrides.get('filter_source_ns', tracker.source_ns),
        overrides.get('filter_model', tracker), 4.93, 2.12,
        source_provenance=overrides.get('source_provenance', sidecars),
        identity_hold_enabled=overrides.get('identity_hold_enabled', True))


def _shift(observation, model, sidecar, vector):
    vector = np.asarray(vector, dtype=float)
    changed = replace(observation,
        center_xy=tuple(np.asarray(observation.center_xy) + vector),
        surface_center_xy=tuple(np.asarray(observation.surface_center_xy) + vector),
        footprints=tuple(tuple(tuple(np.asarray(point) + vector)
                         for point in piece) for piece in observation.footprints),
        interval_axes=tuple((axis, low + float(vector @ np.asarray(axis)),
                             high + float(vector @ np.asarray(axis)))
                            for axis, low, high in observation.interval_axes))
    changed_model = copy.deepcopy(model)
    for name in ('raw_center_xy', 'fitted_center_xy'):
        changed_model[name] = (np.asarray(changed_model[name]) + vector).tolist()
    yaw = changed_model['native_heading_rad']
    axes = (np.array((math.cos(yaw), math.sin(yaw))),
            np.array((-math.sin(yaw), math.cos(yaw))))
    for constraint, axis in zip(changed_model['view_constraints'], axes):
        delta = float(vector @ axis)
        constraint['observed_bounds'] = [bound + delta for bound in
                                         constraint['observed_bounds']]
    changed_sidecar = copy.deepcopy(sidecar)
    changed_sidecar['components'][0]['piece_sha256'] = tuple(
        piece_sha256(piece) for piece in changed.footprints)
    return changed, changed_model, changed_sidecar


def test_actual_9151_merges_once_requires_stop_and_retains_exact_primary_kf_update():
    value, tracker, observations, models, sidecars = fixture()
    predicted_state, predicted_covariance, conditioned = tracker.predict_track(
        tracker.tracks[1], value['source_ns'])
    assert tracker.process_modes == {1: True} and conditioned is False
    before_state = tracker.tracks[1].state.copy()
    before_covariance = tracker.tracks[1].covariance.copy()
    combined, owners, evidence = merge(
        value, tracker, observations, models, sidecars)
    assert len(combined) == 1 and owners == [None]
    assert len(combined[0].footprints) == 7
    assert combined[0].footprints == (
        observations[0].footprints + observations[1].footprints)
    assert combined[0].model_length_m == 4.93
    assert combined[0].model_width_m == pytest.approx(3.1056914136739806)
    assert np.array_equal(tracker.tracks[1].state, before_state)
    assert np.array_equal(tracker.tracks[1].covariance, before_covariance)
    proof = evidence[0]
    assert proof['kind'] == AMBIGUITY_KIND
    assert proof['ambiguity_basis'] == AMBIGUITY_BASIS
    assert proof['source_ns'] == value['source_ns']
    assert proof['identity_ambiguous_stop_required']
    assert proof['identity_ambiguity_is_not_motion_permission']
    assert proof['previous_process_conditioned'] is True
    assert proof['current_prediction_conditioned'] is False
    assert proof['previous_conditioned_to_current_unconditioned_one_source_transition']
    assert proof['owner_metadata_remains_unowned']
    assert proof['covariance_and_state_not_mutated_by_merge']
    assert proof['covariance_update_count'] == 1
    assert proof['merged_model_dimensions_never_shrink_common_spans']
    assert np.array_equal(np.asarray(proof['current_prediction_state']),
                          predicted_state)
    assert np.array_equal(np.asarray(proof['current_prediction_covariance']),
                          predicted_covariance)
    expected_metrics = value['metrics']
    assert proof['smaller_raw_overlap_ratio'] == pytest.approx(
        expected_metrics['smaller_raw_overlap_ratio'], abs=1e-14)
    assert proof['raw_union_minimum_rotated_spans_m'] == pytest.approx(
        expected_metrics['raw_union_minimum_rotated_spans_m'], abs=1e-12)
    assert [row['smaller_overlap_ratio'] for row in proof['temporal_overlap']] \
        == pytest.approx([row['smaller_overlap_ratio'] for row in
                          expected_metrics['temporal_overlap']], abs=1e-14)
    provenance = proof['exact_cross_sensor_provenance']
    assert [row['sensor_kind'] for row in provenance['components']] == [
        'main', 'roof_front']
    assert [row['piece_count'] for row in provenance['components']] == [3, 4]
    assert provenance['shared_exact_piece_count'] == 0
    assert provenance['total_raw_piece_count'] == 7

    tracks = tracker.update(value['source_ns'], combined, source_owners=owners)
    assert [track.identifier for track in tracks] == [1]
    expected = value['expected_track_1_after']
    assert np.array_equal(tracks[0].state, np.asarray(expected['state']))
    assert np.array_equal(tracks[0].covariance,
                          np.asarray(expected['covariance']))
    assert tracker.process_modes[1] is False


def test_actual_9151_uses_real_future_fixed_and_isotropic_projection_contracts():
    value, tracker, observations, models, sidecars = fixture()
    combined, owners, evidence = merge(
        value, tracker, observations, models, sidecars)
    track = tracker.update(value['source_ns'], combined, source_owners=owners)[0]
    wire = dict(id=1, usable=True, missed=False, motion='MOVING',
        observed_ns=value['source_ns'], center_xy=track.state[:2].tolist(),
        velocity_xy_mps=track.state[2:].tolist(),
        covariance=track.covariance.tolist(), road_motion_conditioned=False,
        lane=models[0]['native_link'], heading_rad=models[0]['native_heading_rad'],
        vehicle_length_model_m=track.observation.model_length_m,
        vehicle_width_model_m=track.observation.model_width_m,
        source_footprints_raw=track.observation.footprints)
    fixed = future_fixed_pieces(track.observation.footprints,
        dict(ready=True, source_stamp_ns=value['source_ns'], tracks=[wire]),
        now_ns=value['source_ns'])
    assert fixed == track.observation.footprints
    isotropic = Polygon(projected_piece(wire, 2.3, 0., 1.5))
    conditioned = Polygon(projected_piece(
        dict(wire, road_motion_conditioned=True), 2.3, 0., 1.5))
    assert isotropic.area >= conditioned.area
    assert evidence[0]['identity_ambiguous_stop_required']


@pytest.mark.parametrize('change', [
    'no_interlock', 'missing_provenance', 'same_sensor', 'rear_sensor',
    'prejoined', 'source_mismatch', 'not_ready', 'duplicate_piece_digest',
    'missing_piece', 'mixed_component', 'piece_count', 'missing_session',
    'invalid_status_seq',
])
def test_unconditioned_provenance_or_interlock_defect_fails_closed(change):
    value, tracker, observations, models, sidecars = fixture()
    kwargs = {}
    if change == 'no_interlock':
        kwargs['identity_hold_enabled'] = False
    elif change == 'missing_provenance':
        kwargs['source_provenance'] = None
    elif change == 'same_sensor':
        sidecars[1]['components'][0]['sensor_kind'] = 'main'
    elif change == 'rear_sensor':
        sidecars[1]['components'][0]['sensor_kind'] = 'roof_rear'
    elif change == 'prejoined':
        sidecars[1]['prejoined'] = True
    elif change == 'source_mismatch':
        sidecars[1]['components'][0]['frame_source_ns'] += 1
    elif change == 'not_ready':
        sidecars[1]['components'][0]['frame_status_state'] = 'HOLD_STALE'
    elif change == 'duplicate_piece_digest':
        digests = list(sidecars[1]['components'][0]['piece_sha256'])
        digests[-1] = digests[0]
        sidecars[1]['components'][0]['piece_sha256'] = tuple(digests)
    elif change == 'missing_piece':
        sidecars[1]['components'][0]['piece_sha256'] = (
            sidecars[1]['components'][0]['piece_sha256'][:-1])
    elif change == 'mixed_component':
        sidecars[1]['components'] += (copy.deepcopy(
            sidecars[1]['components'][0]),)
    elif change == 'piece_count':
        observations[1] = replace(observations[1],
            footprints=observations[1].footprints[:-1])
    elif change == 'missing_session':
        sidecars[1]['components'][0]['frame_session_id'] = ''
    elif change == 'invalid_status_seq':
        sidecars[1]['components'][0]['frame_status_seq'] = -1
    combined, _, evidence = merge(
        value, tracker, observations, models, sidecars, **kwargs)
    assert len(combined) == 2 and evidence == []


def test_object_index_permutation_is_not_a_fixed_identity_or_permission():
    value, tracker, observations, models, sidecars = fixture()
    sidecars[0]['components'][0]['object_index'] = 37
    sidecars[1]['components'][0]['object_index'] = 4
    combined, _, evidence = merge(
        value, tracker, observations, models, sidecars)
    assert len(combined) == 1
    assert [row['object_index'] for row in
            evidence[0]['exact_cross_sensor_provenance']['components']] == [37, 4]


@pytest.mark.parametrize('name,constant,actual', [
    ('raw_center', '_TURNING_MAX_RAW_CENTER_DELTA_M', 'raw_center_delta_m'),
    ('fitted_center', '_TURNING_MAX_FITTED_CENTER_DELTA_M', 'fitted_center_delta_m'),
    ('bound', '_TURNING_MAX_NATIVE_BOUND_DELTA_M', 'native_bound_maximum_deltas_m'),
    ('pair_overlap', '_TURNING_MIN_SMALLER_OVERLAP_RATIO', 'smaller_raw_overlap_ratio'),
    ('temporal_overlap', '_TURNING_MIN_TEMPORAL_SMALLER_OVERLAP_RATIO', 'temporal_overlap'),
])
def test_each_unconditioned_numeric_boundary_independently_fails_closed(
        monkeypatch, name, constant, actual):
    value, tracker, observations, models, sidecars = fixture()
    metric = value['metrics'][actual]
    if name == 'bound':
        monkeypatch.setattr(duplicate, constant, max(metric) - 1e-12)
    elif name == 'pair_overlap':
        monkeypatch.setattr(duplicate, constant, metric + 1e-12)
    elif name == 'temporal_overlap':
        monkeypatch.setattr(duplicate, constant,
            min(row['smaller_overlap_ratio'] for row in metric) + 1e-12)
    else:
        monkeypatch.setattr(duplicate, constant, metric - 1e-12)
    combined, _, evidence = merge(
        value, tracker, observations, models, sidecars)
    assert len(combined) == 2 and evidence == []


def test_positive_expansion_above_numeric_zero_fails_closed():
    value, tracker, observations, models, sidecars = fixture()
    yaw = models[1]['native_heading_rad']
    forward = np.array((math.cos(yaw), math.sin(yaw)))
    vertices = [np.asarray([point for piece in observation.footprints
                            for point in piece]) for observation in observations]
    maximum_gap = float((vertices[1] @ forward).max()
                        - (vertices[0] @ forward).max())
    vector = (maximum_gap + 2e-9) * forward
    observations[0], models[0], sidecars[0] = _shift(
        observations[0], models[0], sidecars[0], vector)
    combined, _, evidence = merge(
        value, tracker, observations, models, sidecars)
    assert len(combined) == 2 and evidence == []


def test_mrr_body_fit_boundary_fails_closed(monkeypatch):
    value, tracker, observations, models, sidecars = fixture()
    monkeypatch.setattr(duplicate, '_minimum_rotated_spans',
                        lambda shape: (2.12000001, 4.266))
    combined, _, evidence = merge(
        value, tracker, observations, models, sidecars)
    assert len(combined) == 2 and evidence == []


def test_previous_unconditioned_or_current_conditioned_never_uses_transition():
    value, tracker, observations, models, sidecars = fixture()
    combined, _, evidence = merge(value, tracker, observations, models,
                                  sidecars, process_modes={1: False})
    assert len(combined) == 2 and evidence == []
    value, tracker, observations, models, sidecars = fixture()
    tracker.heading_provider = lambda center: math.atan2(
        tracker.tracks[1].state[3], tracker.tracks[1].state[2])
    assert tracker.predict_track(tracker.tracks[1], value['source_ns'])[2] is True
    combined, _, evidence = merge(value, tracker, observations, models, sidecars)
    assert len(combined) == 1
    assert evidence[0]['kind'] == duplicate.HOLD_ONLY_KIND
    assert evidence[0]['identity_ambiguous_stop_required'] is True
    assert evidence[0]['current_prediction_conditioned'] is True
    assert evidence[0]['hold_only_pair_normalization_start'] is True


def test_second_mature_gate_candidate_and_three_way_scene_fail_closed():
    value, tracker, observations, models, sidecars = fixture()
    second = copy.deepcopy(tracker.tracks[1])
    second.identifier = 2
    tracker.tracks[2] = second
    tracker.process_modes[2] = True
    combined, _, evidence = merge(value, tracker, observations, models,
                                  sidecars, tracks=tracker.tracks)
    assert len(combined) == 2 and evidence == []

    value, tracker, observations, models, sidecars = fixture()
    observations.append(copy.deepcopy(observations[1]))
    models.append(copy.deepcopy(models[1]))
    sidecars.append(copy.deepcopy(sidecars[1]))
    combined, _, evidence = duplicate.merge_unowned_duplicate_partials(
        observations, [None, None, None], models, tracker.tracks,
        value['source_ns'], tracker.process_modes, tracker.source_ns, tracker,
        4.93, 2.12, source_provenance=sidecars,
        identity_hold_enabled=True)
    assert len(combined) == 3 and evidence == []


def test_previous_unconditioned_mature_association_competitor_still_blocks():
    value, tracker, observations, models, sidecars = fixture()
    competitor = copy.deepcopy(tracker.tracks[1])
    competitor.identifier = 2
    tracker.tracks[2] = competitor
    tracker.process_modes[2] = False
    combined, _, evidence = merge(value, tracker, observations, models,
        sidecars, tracks=tracker.tracks, process_modes=tracker.process_modes)
    assert len(combined) == 2 and evidence == []


def test_association_pass_point_fail_competitor_still_blocks_hungarian_ambiguity():
    value, tracker, observations, models, sidecars = fixture()
    competitor = copy.deepcopy(tracker.tracks[1])
    competitor.identifier = 2
    point_axis = np.asarray(observations[0].point_axes[0])
    found = False
    for delta in np.linspace(.4, 2., 321):
        competitor.state = tracker.tracks[1].state.copy()
        competitor.state[:2] += delta * point_axis
        state, covariance, _ = tracker.predict_track(
            competitor, value['source_ns'])
        for observation in observations:
            H, z = measurement(observation, state)
            point_H, point_z = point_measurement(observation, state)
            innovation = H @ covariance @ H.T + np.eye(len(z)) * tracker.measurement_var
            residual = z - H @ state
            association_cost = float(residual @ np.linalg.inv(innovation) @ residual)
            point_innovation = (point_H @ covariance @ point_H.T
                                + np.eye(1) * tracker.measurement_var)
            point_residual = point_z - point_H @ state
            point_cost = float(point_residual
                @ np.linalg.inv(point_innovation) @ point_residual)
            association_limit = 6.635 if len(z) == 1 else 9.21
            if association_cost <= association_limit and point_cost > 6.635:
                found = True
                break
        if found:
            break
    assert found
    tracker.tracks[2] = competitor
    tracker.process_modes[2] = False
    combined, _, evidence = merge(value, tracker, observations, models,
        sidecars, tracks=tracker.tracks, process_modes=tracker.process_modes)
    assert len(combined) == 2 and evidence == []


@pytest.mark.parametrize('competitor_kind', (
    'immature', 'static', 'missed_point_nine_s'))
def test_every_other_surviving_hungarian_track_blocks_turning_merge(
        competitor_kind):
    value, tracker, observations, models, sidecars = fixture()
    competitor = copy.deepcopy(tracker.tracks[1])
    competitor.identifier = 2
    if competitor_kind == 'immature':
        competitor.frames = 1
    elif competitor_kind == 'static':
        competitor.motion_velocity[:] = 0.
        competitor.motion_sigma = .01
    elif competitor_kind == 'missed_point_nine_s':
        competitor.observed_ns = value['source_ns'] - 900_000_000
    tracker.tracks[2] = competitor
    combined, _, evidence = merge(value, tracker, observations, models,
        sidecars, tracks=tracker.tracks, process_modes=tracker.process_modes)
    assert len(combined) == 2 and evidence == []


def test_turning_surviving_competitor_prediction_failure_fails_closed(
        monkeypatch):
    value, tracker, observations, models, sidecars = fixture()
    competitor = copy.deepcopy(tracker.tracks[1])
    competitor.identifier = 2
    tracker.tracks[2] = competitor
    original = tracker.predict_track

    def predict(track, stamp):
        if track.identifier == 2:
            raise ValueError('synthetic surviving-track prediction failure')
        return original(track, stamp)

    monkeypatch.setattr(tracker, 'predict_track', predict)
    combined, _, evidence = merge(value, tracker, observations, models,
        sidecars, tracks=tracker.tracks, process_modes=tracker.process_modes)
    assert len(combined) == 2 and evidence == []


def test_turning_owner_gate_to_third_nonduplicate_blocks_global_assignment():
    value, tracker, observations, models, sidecars = fixture()
    predicted = tracker.predict_track(
        tracker.tracks[1], value['source_ns'])[0]
    third = Observation(tuple(predicted[:2]), (), tuple(predicted[:2]),
                        4.93, 2.12)
    combined, owners, evidence = duplicate.merge_unowned_duplicate_partials(
        observations + [third], [None, None, None], models, tracker.tracks,
        value['source_ns'], tracker.process_modes, tracker.source_ns, tracker,
        4.93, 2.12, source_provenance=sidecars + [None],
        identity_hold_enabled=True)
    assert len(combined) == 3 and owners == [None, None, None]
    assert evidence == []


@pytest.mark.parametrize('defect', (
    'raw_center', 'observed_span', 'raw_solids', 'base_reason',
    'interval_bounds', 'point_center', 'interval_center'))
def test_turning_detector_model_and_partial_contract_defects_fail_closed(defect):
    value, tracker, observations, models, sidecars = fixture()
    yaw = models[0]['native_heading_rad']
    forward = np.array((math.cos(yaw), math.sin(yaw)))
    left = np.array((-forward[1], forward[0]))
    if defect == 'raw_center':
        models[0]['raw_center_xy'][0] += 1e-6
    elif defect == 'observed_span':
        models[0]['observed_span_m'][0] += 1e-6
    elif defect == 'raw_solids':
        models[0]['raw_collision_solids_unchanged'] = False
    elif defect == 'base_reason':
        models[0]['base_reason'] = 'UNPROVEN_MODEL'
    elif defect == 'interval_bounds':
        axis, low, high = observations[0].interval_axes[0]
        observations[0] = replace(observations[0],
            interval_axes=((axis, low + 1e-6, high),))
    elif defect == 'point_center':
        center = np.asarray(observations[0].center_xy) + 1e-6 * left
        observations[0] = replace(observations[0], center_xy=tuple(center))
        models[0]['fitted_center_xy'] = center.tolist()
    elif defect == 'interval_center':
        _, _, high = observations[0].interval_axes[0]
        center = np.asarray(observations[0].center_xy)
        center += (high + 1e-6 - float(center @ forward)) * forward
        observations[0] = replace(observations[0], center_xy=tuple(center))
        models[0]['fitted_center_xy'] = center.tolist()
    combined, _, evidence = merge(
        value, tracker, observations, models, sidecars)
    assert len(combined) == 2 and evidence == []


def test_actual_9277_preserves_id2_and_every_documented_fail_metric():
    value, tracker, observations, models, sidecars = fixture(NEXT_SOURCE)
    metrics = value['metrics']
    assert tracker.process_modes == {1: False}
    assert metrics['smaller_raw_overlap_ratio'] == pytest.approx(
        .9543413045677934)
    assert metrics['fitted_center_delta_m'] == pytest.approx(.098936803848793)
    assert max(metrics['native_bound_maximum_deltas_m']) == pytest.approx(
        .1315136796170009)
    assert max(metrics['combined_envelope_expansion_m']) == pytest.approx(
        .06025227084182916)
    assert min(row['smaller_overlap_ratio'] for row in
               metrics['temporal_overlap']) == pytest.approx(.8001037600935967)
    assert metrics['raw_union_minimum_rotated_spans_m'] == pytest.approx(
        [1.7066165664981654, 4.499988369579249])
    combined, owners, evidence = merge(
        value, tracker, observations, models, sidecars)
    assert len(combined) == 2 and owners == [None, None] and evidence == []
    raw_pieces = sum((list(observation.footprints)
                      for observation in combined), [])
    assert len(raw_pieces) == 7
    tracks = tracker.update(value['source_ns'], combined, source_owners=owners)
    assert [track.identifier for track in tracks] == [1, 2]
