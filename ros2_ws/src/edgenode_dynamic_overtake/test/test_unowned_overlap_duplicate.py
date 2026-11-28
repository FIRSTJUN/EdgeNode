"""R8 actual-source regression for an unowned overlapping partial duplicate."""
import copy
from dataclasses import replace
import json
import math
from pathlib import Path

import numpy as np
import pytest
from shapely.affinity import translate
from shapely.geometry import Polygon
from shapely.ops import nearest_points, unary_union

from edgenode_dynamic_tracking.kinematics import Observation, Track
from edgenode_dynamic_overtake.component_provenance import (
    BASIS as PROVENANCE_BASIS, piece_sha256)
from edgenode_dynamic_overtake.duplicate_partial_surface import (
    BASIS, COMPLEMENTARY_CROSS_SENSOR_BASIS, CURVED_CROSS_SENSOR_BASIS,
    merge_unowned_duplicate_partials)
from edgenode_dynamic_overtake.road_kinematics import (
    RoadObstacleTracking, measurement, point_measurement)
from edgenode_dynamic_overtake.vehicle_observation import PartialVehicleObservation


DATA = Path(__file__).parent / 'data' / 'd100-r8-unowned-overlap-duplicate.json'


def _observation(row, model):
    yaw = model['native_heading_rad']
    forward = (math.cos(yaw), math.sin(yaw))
    left = (-forward[1], forward[0])
    low, high = model['view_constraints'][0]['observed_bounds']
    length = row['model_length_m']
    return PartialVehicleObservation(
        tuple(row['center_xy']),
        tuple(tuple(tuple(point) for point in piece)
              for piece in row['footprints']),
        tuple(row['surface_center_xy']), length, row['model_width_m'],
        (left,), ((forward, high - length / 2, low + length / 2),))


def fixture():
    value = json.loads(DATA.read_text())
    observations = [_observation(row, model)
                    for row, model in zip(value['observations'], value['models'])]
    before = value['before']
    tracker = RoadObstacleTracking(
        heading_provider=lambda center: value['process_heading_rad'])
    tracker.measurement_var = value['measurement_variance']
    tracker.source_ns = value['tracker_source_ns']
    tracker._next_id = 2
    tracker.source_support_association = True
    previous = Observation(tuple(before['state'][:2]), (),
        tuple(before['surface_center_xy']), before['model_length_m'],
        before['model_width_m'])
    track = Track(before['identifier'], np.asarray(before['state'], dtype=float),
        np.asarray(before['covariance'], dtype=float),
        value['proven_first_ns_upper_bound'], before['observed_ns'],
        before['frames'], previous,
        motion_velocity=np.asarray(before['state'][2:], dtype=float),
        motion_sigma=before['motion_sigma'])
    tracker.tracks = {track.identifier: track}
    tracker.process_modes = {track.identifier: True}
    return value, tracker, observations, copy.deepcopy(value['models'])


def merge(value, tracker, observations, models, owners=None, **overrides):
    return merge_unowned_duplicate_partials(
        observations, [None] * len(observations) if owners is None else owners,
        models, overrides.get('tracks', tracker.tracks), value['source_ns'],
        overrides.get('process_modes', tracker.process_modes),
        overrides.get('filter_source_ns', tracker.source_ns),
        overrides.get('filter_model', tracker), 4.93, 2.12,
        source_provenance=overrides.get('source_provenance'),
        identity_hold_enabled=overrides.get('identity_hold_enabled', False))


def _union(observation):
    return unary_union([Polygon(piece) for piece in observation.footprints])


def _shift(observation, model, vector):
    vector = np.asarray(vector, dtype=float)
    shifted = replace(observation,
        center_xy=tuple(np.asarray(observation.center_xy) + vector),
        surface_center_xy=tuple(np.asarray(observation.surface_center_xy) + vector),
        footprints=tuple(tuple(tuple(np.asarray(point) + vector)
                         for point in piece) for piece in observation.footprints))
    changed = copy.deepcopy(model)
    for name in ('raw_center_xy', 'fitted_center_xy'):
        changed[name] = (np.asarray(changed[name]) + vector).tolist()
    yaw = changed['native_heading_rad']
    axes = (np.array((math.cos(yaw), math.sin(yaw))),
            np.array((-math.sin(yaw), math.cos(yaw))))
    for constraint, axis in zip(changed['view_constraints'], axes):
        delta = float(vector @ axis)
        constraint['observed_bounds'] = [
            value + delta for value in constraint['observed_bounds']]
    return shifted, changed


def _scale_width(observation, model, target):
    yaw = model['native_heading_rad']
    left = np.array((-math.sin(yaw), math.cos(yaw)))
    vertices = np.asarray([point for piece in observation.footprints
                           for point in piece])
    values = vertices @ left
    midpoint = float((values.min() + values.max()) / 2)
    ratio = target / float(np.ptp(values))
    def transform(point):
        point = np.asarray(point)
        return point + (ratio - 1.) * (float(point @ left) - midpoint) * left
    changed_observation = replace(observation,
        center_xy=tuple(transform(observation.center_xy)),
        surface_center_xy=tuple(transform(observation.surface_center_xy)),
        model_width_m=target,
        footprints=tuple(tuple(tuple(transform(point)) for point in piece)
                         for piece in observation.footprints))
    changed_model = copy.deepcopy(model)
    changed_model['raw_center_xy'] = transform(model['raw_center_xy']).tolist()
    changed_model['fitted_center_xy'] = transform(model['fitted_center_xy']).tolist()
    all_vertices = np.asarray([point for piece in changed_observation.footprints
                               for point in piece])
    bounds = all_vertices @ left
    changed_model['view_constraints'][1]['observed_bounds'] = [
        float(bounds.min()), float(bounds.max())]
    return changed_observation, changed_model


def _native_heading(observation, model, yaw):
    forward = np.array((math.cos(yaw), math.sin(yaw)))
    left = np.array((-forward[1], forward[0]))
    vertices = np.asarray([point for piece in observation.footprints
                           for point in piece])
    longitudinal = vertices @ forward
    lateral = vertices @ left
    length = observation.model_length_m
    interval_low = float(longitudinal.max() - length / 2)
    interval_high = float(longitudinal.min() + length / 2)
    center = np.asarray(observation.center_xy, dtype=float)
    fitted_longitudinal = min(interval_high, max(interval_low,
        float(center @ forward)))
    fitted_lateral = float((lateral.min() + lateral.max()) / 2)
    fitted_center = (fitted_longitudinal * forward + fitted_lateral * left)
    changed_observation = replace(observation,
        center_xy=tuple(fitted_center),
        model_width_m=float(np.ptp(lateral)), point_axes=(tuple(left),),
        interval_axes=((tuple(forward), interval_low, interval_high),))
    changed_model = copy.deepcopy(model)
    changed_model['fitted_center_xy'] = fitted_center.tolist()
    changed_model['native_heading_rad'] = yaw
    changed_model['view_constraints'][0]['observed_bounds'] = [
        float(longitudinal.min()), float(longitudinal.max())]
    changed_model['view_constraints'][1]['observed_bounds'] = [
        float(lateral.min()), float(lateral.max())]
    changed_model['observed_span_m'] = [
        float(np.ptp(longitudinal)), float(np.ptp(lateral))]
    return changed_observation, changed_model


def _source_sidecar(observation, sensor_kind, source_ns, index):
    digests = tuple(piece_sha256(piece) for piece in observation.footprints)
    return dict(basis=PROVENANCE_BASIS, prejoined=False, components=(dict(
        sensor_kind=sensor_kind,
        frame_source_ns=source_ns,
        frame_status_state='READY_OBSTACLES',
        frame_obstacle_digest=('%064x' % (index + 1)),
        frame_session_id='curved-cross-sensor-test',
        frame_status_seq=100 + index,
        frame_seq=200 + index,
        object_index=index,
        footprint_indices=tuple(
            range(index * 100, index * 100 + len(digests))),
        piece_sha256=digests),))


def _curved_cross_sensor_case():
    value, tracker, observations, models = fixture()
    first = observations[0]
    first_model = models[0]
    yaw = first_model['native_heading_rad']
    left = np.array((-math.sin(yaw), math.cos(yaw)))
    second, second_model = _shift(first, first_model, .02 * left)
    second, second_model = _native_heading(
        second, second_model, yaw + .025)
    observations = [first, second]
    models = [first_model, second_model]

    track = tracker.tracks[1]
    predicted = tracker.predict_track(track, value['source_ns'])[0]
    shift = predicted[:2] - track.state[:2]
    previous, _ = _shift(first, first_model, -shift)
    track.observation = previous
    provenance = [
        _source_sidecar(first, 'main', value['source_ns'], 0),
        _source_sidecar(second, 'roof_front', value['source_ns'], 1)]
    return value, tracker, observations, models, provenance


def _complementary_cross_sensor_case():
    value, tracker, _, _ = fixture()
    stamp = value['source_ns']
    predicted = tracker.predict_track(tracker.tracks[1], stamp)[0]
    yaw = value['process_heading_rad']
    forward = np.array((math.cos(yaw), math.sin(yaw)))
    left = np.array((-forward[1], forward[0]))
    center = np.asarray(predicted[:2], dtype=float)

    def make_observation(low, high):
        lateral_low, lateral_high = -1., 1.
        corners = tuple(tuple(center + a * forward + b * left)
            for a, b in ((low, lateral_low), (high, lateral_low),
                         (high, lateral_high), (low, lateral_high)))
        raw_center = center + ((low + high) / 2) * forward
        vertices = np.asarray(corners)
        longitudinal = vertices @ forward
        lateral = vertices @ left
        observation = PartialVehicleObservation(
            tuple(center), (corners,), tuple(raw_center), 4.93, 2.,
            (tuple(left),),
            ((tuple(forward), float(longitudinal.max() - 4.93 / 2),
              float(longitudinal.min() + 4.93 / 2)),))
        model = dict(
            reason='D_EGO_VIEW_CONSISTENT_PASSENGER_FACE_PRIOR',
            fitted_center_xy=center.tolist(),
            raw_center_xy=raw_center.tolist(),
            observed_position_axes=1,
            unobserved_position_intervals=1,
            base_reason='PASSENGER_RECTANGLE_VISIBLE_FACE_MODEL',
            raw_collision_solids_unchanged=True,
            raw_support_owner=None,
            native_link='A_COMPLEMENTARY_TEST',
            native_heading_rad=yaw,
            length_prior_m=4.93,
            width_prior_m=2.12,
            observed_span_m=[float(np.ptp(longitudinal)),
                             float(np.ptp(lateral))],
            view_constraints=[
                dict(axis='longitudinal', kind='VISIBLE_SUPPORT_INTERVAL',
                     observed_bounds=[float(longitudinal.min()),
                                      float(longitudinal.max())]),
                dict(axis='lateral', kind='FULL_SPAN_MIDPOINT',
                     observed_bounds=[float(lateral.min()),
                                      float(lateral.max())])])
        return observation, model

    first, first_model = make_observation(-2.3, -.3)
    second, second_model = make_observation(.2, 2.3)
    current = [first, second]
    models = [first_model, second_model]
    track = tracker.tracks[1]
    shift = predicted[:2] - track.state[:2]
    prior_pieces = tuple(tuple(tuple(np.asarray(point) - shift)
                         for point in piece)
                         for observation in current
                         for piece in observation.footprints)
    track.observation = Observation(
        tuple(track.state[:2]), prior_pieces, tuple(track.state[:2]),
        4.93, 2.12)
    provenance = [
        _source_sidecar(first, 'main', stamp, 0),
        _source_sidecar(second, 'roof_front', stamp, 1)]
    return value, tracker, current, models, provenance


def _association_pass_point_fail_competitor(value, tracker, observations):
    competitor = copy.deepcopy(tracker.tracks[1])
    competitor.identifier = 2
    point_axis = np.asarray(observations[0].point_axes[0])
    for delta in np.linspace(.4, 2., 321):
        competitor.state = tracker.tracks[1].state.copy()
        competitor.state[:2] += delta * point_axis
        state, covariance, _ = tracker.predict_track(
            competitor, value['source_ns'])
        for observation in observations:
            H, z = measurement(observation, state)
            point_H, point_z = point_measurement(observation, state)
            innovation = (H @ covariance @ H.T
                          + np.eye(len(z)) * tracker.measurement_var)
            residual = z - H @ state
            association_cost = float(
                residual @ np.linalg.inv(innovation) @ residual)
            point_innovation = (point_H @ covariance @ point_H.T
                                + np.eye(1) * tracker.measurement_var)
            point_residual = point_z - point_H @ state
            point_cost = float(point_residual
                @ np.linalg.inv(point_innovation) @ point_residual)
            association_limit = 6.635 if len(z) == 1 else 9.21
            if association_cost <= association_limit and point_cost > 6.635:
                return competitor
    raise AssertionError('fixture did not produce association/point divergence')


def test_actual_r8_source_baseline_births_id2_but_candidate_retains_exact_id1_once():
    value, baseline, observations, models = fixture()
    original = baseline.update(value['source_ns'], observations,
                               source_owners=[None, None])
    assert [track.identifier for track in original] == [1, 2]
    expected = value['expected_primary_after']
    assert np.array_equal(original[0].state, np.asarray(expected['state']))
    assert np.array_equal(original[0].covariance,
                          np.asarray(expected['covariance']))

    value, candidate, observations, models = fixture()
    before = copy.deepcopy(candidate.tracks[1])
    combined, owners, evidence = merge(
        value, candidate, observations, models)
    assert len(combined) == 1 and owners == [None]
    assert combined[0].center_xy == observations[0].center_xy
    assert combined[0].point_axes == observations[0].point_axes
    assert combined[0].interval_axes == observations[0].interval_axes
    assert combined[0].footprints == (observations[0].footprints
                                      + observations[1].footprints)
    assert combined[0].model_length_m == 4.93
    assert combined[0].model_width_m == pytest.approx(2.752739675181033,
                                                      abs=1e-12)
    assert np.array_equal(candidate.tracks[1].state, before.state)
    assert np.array_equal(candidate.tracks[1].covariance, before.covariance)
    assert candidate.tracks[1].history == before.history
    result = candidate.update(value['source_ns'], combined,
                              source_owners=owners)
    assert [track.identifier for track in result] == [1]
    for name in ('state', 'covariance', 'motion_velocity'):
        assert np.array_equal(getattr(candidate.tracks[1], name),
                              getattr(baseline.tracks[1], name))
    for name in ('frames', 'first_ns', 'observed_ns', 'history',
                 'motion_sigma', 'motion', 'motion_history_variances'):
        assert getattr(candidate.tracks[1], name, None) == getattr(
            baseline.tracks[1], name, None)

    proof = evidence[0]
    assert proof['kind'] == BASIS
    assert proof['unique_mature_moving_owner'] == 1
    assert proof['owner_frames'] == 553 and proof['owner_motion'] == 'MOVING'
    assert proof['previous_and_current_process_conditioned']
    assert proof['original_point_gate_costs'] == pytest.approx(
        value['expected_original_point_gate_costs'], abs=1e-14)
    assert proof['original_association_gate_costs'] == pytest.approx(
        value['expected_original_association_gate_costs'], abs=1e-14)
    assert proof['original_point_gate_limits'] == [6.635, 6.635]
    assert proof['original_association_gate_limits'] == [9.21, 9.21]
    assert proof['measurement_updates'] == 1
    assert proof['secondary_fitted_center_excluded_from_kf']
    assert proof['all_raw_collision_parts_preserved']
    assert proof['merged_model_dimensions_never_shrink_raw_native_spans']
    assert proof['merged_model_width_m'] == pytest.approx(
        proof['combined_native_spans_m'][1], abs=1e-12)
    assert proof['smaller_raw_overlap_ratio'] == pytest.approx(
        .8852000163267751, abs=1e-14)
    assert proof['union_raw_overlap_ratio'] == pytest.approx(
        .6359338100305412, abs=1e-14)
    assert proof['raw_hausdorff_distance_m'] == pytest.approx(
        .45193440761609366, abs=1e-14)
    assert proof['combined_native_spans_m'] == pytest.approx(
        [3.699286165179956, 2.752739675181033], abs=1e-12)
    assert proof['combined_envelope_expansion_m'] == pytest.approx([0., 0.])
    assert proof['ordinary_joint_surface_width_allowance_unchanged_m'] == 2.72
    assert proof['maximum_duplicate_raw_width_span_m'] == 2.77


def test_reversed_actual_input_selects_same_lower_association_gate_primary_and_never_births_id2():
    value, tracker, observations, models = fixture()
    combined, owners, evidence = merge(
        value, tracker, list(reversed(observations)), list(reversed(models)))
    assert len(combined) == 1 and owners == [None]
    assert combined[0].center_xy == observations[0].center_xy
    assert evidence[0]['primary_source_observation_index'] == 1
    assert evidence[0]['primary_selected_by_minimum_original_association_gate_cost']
    tracks = tracker.update(value['source_ns'], combined, source_owners=owners)
    assert [track.identifier for track in tracks] == [1]
    assert np.array_equal(tracks[0].state,
                          np.asarray(value['expected_primary_after']['state']))
    assert np.array_equal(tracks[0].covariance,
                          np.asarray(value['expected_primary_after']['covariance']))


def test_same_link_consistent_small_heading_change_uses_common_projection():
    value, tracker, observations, models = fixture()
    observations[1], models[1] = _native_heading(
        observations[1], models[1], models[0]['native_heading_rad'] + .005)
    combined, owners, evidence = merge(value, tracker, observations, models)
    assert len(combined) == 1 and owners == [None]
    proof = evidence[0]
    assert proof['native_heading_delta_rad'] == pytest.approx(.005, abs=1e-15)
    assert proof['point_and_interval_axis_deltas_rad'] == pytest.approx(
        [.005, .005], abs=1e-15)
    assert proof['common_native_projection_used_for_pair_bounds_and_spans']


def test_same_link_consistent_heading_above_limit_remains_separate():
    value, tracker, observations, models = fixture()
    observations[1], models[1] = _native_heading(
        observations[1], models[1], models[0]['native_heading_rad'] + .0100001)
    combined, owners, evidence = merge(value, tracker, observations, models)
    assert combined == observations and owners == [None, None] and not evidence


def test_curved_cross_sensor_duplicate_renews_one_prior_without_id2_birth():
    value, tracker, observations, models, provenance = (
        _curved_cross_sensor_case())
    combined, owners, evidence = merge(
        value, tracker, observations, models,
        source_provenance=provenance, identity_hold_enabled=True)
    assert len(combined) == 1 and owners == [None]
    proof = evidence[0]
    assert proof['kind'] == CURVED_CROSS_SENSOR_BASIS
    assert proof['unique_mature_moving_owner'] == 1
    assert proof['both_cross_sensor_surfaces_renew_same_predicted_prior']
    assert proof['smaller_raw_overlap_ratio'] >= .90
    assert all(row['smaller_overlap_ratio'] >= .90
               for row in proof['temporal_overlap'])
    assert proof['raw_union_minimum_rotated_spans_m'][0] <= 2.12
    assert proof['raw_union_minimum_rotated_spans_m'][1] <= 4.93
    assert proof['identity_ambiguous_stop_required'] is False
    assert proof['all_raw_collision_parts_preserved']
    tracks = tracker.update(value['source_ns'], combined,
                            source_owners=owners)
    assert [track.identifier for track in tracks] == [1]


def test_curved_fallback_requires_two_independent_exact_sensor_components():
    value, tracker, observations, models, provenance = (
        _curved_cross_sensor_case())
    provenance[1] = _source_sidecar(
        observations[1], 'main', value['source_ns'], 1)
    combined, owners, evidence = merge(
        value, tracker, observations, models,
        source_provenance=provenance, identity_hold_enabled=True)
    assert combined == observations and owners == [None, None]
    assert not evidence


def test_curved_fallback_never_grants_motion_without_temporal_raw_overlap():
    value, tracker, observations, models, provenance = (
        _curved_cross_sensor_case())
    stale, _ = _shift(tracker.tracks[1].observation, models[0], (3., 0.))
    tracker.tracks[1].observation = stale
    _, _, evidence = merge(
        value, tracker, observations, models,
        source_provenance=provenance, identity_hold_enabled=True)
    assert all(proof['kind'] != CURVED_CROSS_SENSOR_BASIS
               for proof in evidence)
    assert all(proof.get('motion_permission') is False for proof in evidence)


def test_curved_fallback_preserves_three_hypotheses_as_ambiguous():
    value, tracker, observations, models, provenance = (
        _curved_cross_sensor_case())
    third, third_model = _shift(observations[1], models[1], (.01, 0.))
    expanded = observations + [third]
    combined, owners, evidence = merge(
        value, tracker, expanded, models + [third_model],
        source_provenance=provenance + [
            _source_sidecar(third, 'roof_rear', value['source_ns'], 2)],
        identity_hold_enabled=True)
    assert combined == expanded and owners == [None, None, None]
    assert not evidence


def test_complementary_cross_sensor_pieces_renew_one_prior_without_id2_birth():
    value, tracker, observations, models, provenance = (
        _complementary_cross_sensor_case())
    assert _union(observations[0]).intersection(
        _union(observations[1])).area == 0.
    combined, owners, evidence = merge(
        value, tracker, observations, models,
        source_provenance=provenance, identity_hold_enabled=True)
    assert len(combined) == 1 and owners == [None]
    proof = evidence[0]
    assert proof['kind'] == COMPLEMENTARY_CROSS_SENSOR_BASIS
    assert proof['unique_mature_moving_owner'] == 1
    assert proof['both_cross_sensor_surfaces_contained_by_same_predicted_prior']
    assert proof['raw_union_minimum_rotated_spans_m'][0] <= 2.12
    assert proof['raw_union_minimum_rotated_spans_m'][1] <= 4.93
    assert all(row['current_surface_coverage_ratio'] >= .80
               for row in proof['temporal_current_surface_coverage'])
    assert proof['current_union_temporal_coverage_ratio'] >= .80
    assert proof['all_raw_collision_parts_preserved']
    tracks = tracker.update(value['source_ns'], combined,
                            source_owners=owners)
    assert [track.identifier for track in tracks] == [1]


@pytest.mark.parametrize('defect', (
    'same_sensor', 'outside_prior', 'physical_body_overflow', 'third_surface'))
def test_complementary_pair_fails_closed_without_every_identity_proof(defect):
    value, tracker, observations, models, provenance = (
        _complementary_cross_sensor_case())
    yaw = models[0]['native_heading_rad']
    forward = np.array((math.cos(yaw), math.sin(yaw)))
    left = np.array((-forward[1], forward[0]))
    if defect == 'same_sensor':
        provenance[1] = _source_sidecar(
            observations[1], 'main', value['source_ns'], 1)
    elif defect == 'outside_prior':
        shifted, _ = _shift(
            tracker.tracks[1].observation, models[0], 1. * left)
        tracker.tracks[1].observation = shifted
    elif defect == 'physical_body_overflow':
        observations[1], models[1] = _shift(
            observations[1], models[1], 1. * forward)
        provenance[1] = _source_sidecar(
            observations[1], 'roof_front', value['source_ns'], 1)
    else:
        third, third_model = _shift(
            observations[0], models[0], .01 * left)
        observations.append(third);models.append(third_model)
        provenance.append(_source_sidecar(
            third, 'roof_rear', value['source_ns'], 2))
    combined, owners, evidence = merge(
        value, tracker, observations, models,
        source_provenance=provenance, identity_hold_enabled=True)
    assert combined == observations
    assert owners == [None] * len(observations)
    assert all(row.get('kind') != COMPLEMENTARY_CROSS_SENSOR_BASIS
               for row in evidence)


@pytest.mark.parametrize('case', (
    'owner_present', 'raw_owner_present', 'different_link', 'different_heading',
    'missing_model', 'duplicate_model', 'point_axis_count', 'interval_axis_count',
    'point_axis_sign', 'nonorthogonal_axes', 'invalid_polygon', 'model_width_mismatch',
    'adjacent', 'nose_to_tail', 'contact', 'nonoverlap', 'overlap_below_threshold',
    'duplicate_width_over_closed_cap', 'combined_envelope_expansion',
    'stale_prior', 'immature_prior', 'static_prior', 'prior_unconditioned',
    'wrong_filter_epoch', 'different_track_mapping', 'two_prior_candidates'))
def test_uncertain_independent_or_out_of_contract_surfaces_remain_separate(case):
    value, tracker, observations, models = fixture()
    owners = [None, None]
    overrides = {}
    yaw = models[0]['native_heading_rad']
    forward = np.array((math.cos(yaw), math.sin(yaw)))
    left = np.array((-forward[1], forward[0]))
    if case == 'owner_present': owners[0] = 1
    if case == 'raw_owner_present': models[0]['raw_support_owner'] = 1
    if case == 'different_link': models[1]['native_link'] = 'A_DIFFERENT_LINK'
    if case == 'different_heading': models[1]['native_heading_rad'] += .0100001
    if case == 'missing_model': models.pop()
    if case == 'duplicate_model': models.append(copy.deepcopy(models[0]))
    if case == 'point_axis_count':
        observations[1] = replace(observations[1], point_axes=())
    if case == 'interval_axis_count':
        observations[1] = replace(observations[1], interval_axes=())
    if case == 'point_axis_sign':
        observations[1] = replace(observations[1],
            point_axes=(tuple(-np.asarray(observations[1].point_axes[0])),))
    if case == 'nonorthogonal_axes':
        observations[1] = replace(observations[1],
            point_axes=(observations[1].interval_axes[0][0],))
    if case == 'invalid_polygon':
        point = observations[1].footprints[0][0]
        observations[1] = replace(observations[1],
            footprints=((point, point, point),) + observations[1].footprints[1:])
    if case == 'model_width_mismatch':
        observations[1] = replace(observations[1],
            model_width_m=observations[1].model_width_m + .001)
    if case in ('adjacent', 'nose_to_tail', 'nonoverlap',
                'overlap_below_threshold', 'combined_envelope_expansion'):
        vector = {
            'adjacent': 2.2 * left,
            'nose_to_tail': 4.93 * forward,
            'nonoverlap': 3. * left,
            'overlap_below_threshold': .18 * left,
            'combined_envelope_expansion': .058 * forward}[case]
        observations[1], models[1] = _shift(observations[1], models[1], vector)
    if case == 'contact':
        far, far_model = _shift(observations[1], models[1], (5., 0.))
        first_point, second_point = nearest_points(_union(observations[0]), _union(far))
        delta = (np.asarray(first_point.coords[0])
                 - np.asarray(second_point.coords[0]))
        observations[1], models[1] = _shift(far, far_model, delta)
        assert _union(observations[0]).intersection(_union(observations[1])).area == 0.
    if case == 'duplicate_width_over_closed_cap':
        observations[1], models[1] = _scale_width(
            observations[1], models[1], 2.12 + .650000001)
    if case == 'stale_prior':
        tracker.tracks[1].observed_ns = value['source_ns'] - 600_000_001
    if case == 'immature_prior': tracker.tracks[1].frames = 4
    if case == 'static_prior':
        tracker.tracks[1].motion_velocity[:] = 0.
        tracker.tracks[1].motion_sigma = .01
    if case == 'prior_unconditioned': tracker.process_modes[1] = False
    if case == 'wrong_filter_epoch':
        overrides['filter_source_ns'] = tracker.source_ns - 1
    if case == 'different_track_mapping':
        overrides['tracks'] = dict(tracker.tracks)
    if case == 'two_prior_candidates':
        second = copy.deepcopy(tracker.tracks[1])
        second.identifier = 2
        tracker.tracks[2] = second
        tracker.process_modes[2] = True
        tracker._next_id = 3
    combined, actual_owners, evidence = merge(
        value, tracker, observations, models, owners, **overrides)
    assert combined == observations
    assert actual_owners == owners
    assert not evidence


def test_three_way_near_duplicate_is_ambiguous_and_no_pair_is_suppressed():
    value, tracker, observations, models = fixture()
    yaw = models[0]['native_heading_rad']
    left = np.array((-math.sin(yaw), math.cos(yaw)))
    third, third_model = _shift(observations[1], models[1], .005 * left)
    observations.append(third)
    models.append(third_model)
    combined, owners, evidence = merge(value, tracker, observations, models)
    assert combined == observations and owners == [None, None, None]
    assert not evidence


def test_two_disjoint_duplicate_pairs_claiming_same_owner_are_all_fail_closed():
    value, tracker, observations, models = fixture()
    yaw = models[0]['native_heading_rad']
    forward = np.array((math.cos(yaw), math.sin(yaw)))
    second_pair = [_shift(observation, model, .3 * forward)
                   for observation, model in zip(observations, models)]
    observations.extend(row[0] for row in second_pair)
    models.extend(row[1] for row in second_pair)
    combined, owners, evidence = merge(value, tracker, observations, models)
    assert combined == observations and owners == [None] * 4
    assert not evidence


def test_geometry_match_with_gate_failure_or_current_unconditioned_prior_is_rejected():
    value, tracker, observations, models = fixture()
    yaw = models[0]['native_heading_rad']
    left = np.array((-math.sin(yaw), math.cos(yaw)))
    tracker.tracks[1].state[:2] += 3. * left
    combined, owners, evidence = merge(value, tracker, observations, models)
    assert combined == observations and owners == [None, None] and not evidence


@pytest.mark.parametrize('competitor_kind', (
    'previous_unconditioned', 'immature', 'static', 'missed_point_nine_s'))
def test_every_surviving_hungarian_association_competitor_blocks_merge(
        competitor_kind):
    value, tracker, observations, models = fixture()
    competitor = copy.deepcopy(tracker.tracks[1])
    competitor.identifier = 2
    if competitor_kind == 'previous_unconditioned':
        tracker.process_modes[2] = False
    elif competitor_kind == 'immature':
        competitor.frames = 1
    elif competitor_kind == 'static':
        competitor.motion_velocity[:] = 0.
        competitor.motion_sigma = .01
    elif competitor_kind == 'missed_point_nine_s':
        competitor.observed_ns = value['source_ns'] - 900_000_000
    tracker.tracks[2] = competitor
    combined, owners, evidence = merge(value, tracker, observations, models)
    assert combined == observations and owners == [None, None] and not evidence


def test_association_pass_point_fail_competitor_blocks_before_extra_point_gate():
    value, tracker, observations, models = fixture()
    competitor = _association_pass_point_fail_competitor(
        value, tracker, observations)
    tracker.tracks[2] = competitor
    tracker.process_modes[2] = False
    combined, owners, evidence = merge(value, tracker, observations, models)
    assert combined == observations and owners == [None, None] and not evidence


def test_surviving_competitor_prediction_failure_fails_closed(monkeypatch):
    value, tracker, observations, models = fixture()
    competitor = copy.deepcopy(tracker.tracks[1])
    competitor.identifier = 2
    tracker.tracks[2] = competitor
    original = tracker.predict_track

    def predict(track, stamp):
        if track.identifier == 2:
            raise ValueError('synthetic surviving-track prediction failure')
        return original(track, stamp)

    monkeypatch.setattr(tracker, 'predict_track', predict)
    combined, owners, evidence = merge(value, tracker, observations, models)
    assert combined == observations and owners == [None, None] and not evidence


def test_owner_gate_to_third_nonduplicate_observation_blocks_global_assignment():
    value, tracker, observations, models = fixture()
    predicted = tracker.predict_track(
        tracker.tracks[1], value['source_ns'])[0]
    third = Observation(tuple(predicted[:2]), (), tuple(predicted[:2]),
                        4.93, 2.12)
    expanded = observations + [third]
    combined, owners, evidence = merge(value, tracker, expanded, models)
    assert combined == expanded and owners == [None, None, None]
    assert not evidence


@pytest.mark.parametrize('defect', (
    'raw_center', 'observed_span', 'raw_solids', 'base_reason',
    'interval_bounds', 'point_center', 'interval_center'))
def test_detector_model_and_partial_observation_contract_defects_fail_closed(
        defect):
    value, tracker, observations, models = fixture()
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
    combined, owners, evidence = merge(value, tracker, observations, models)
    assert combined == observations and owners == [None, None] and not evidence

    value, tracker, observations, models = fixture()
    tracker.heading_provider = lambda center: value['process_heading_rad'] + math.pi / 2
    state = tracker.predict_track(tracker.tracks[1], value['source_ns'])
    assert not state[2]
    combined, owners, evidence = merge(value, tracker, observations, models)
    assert combined == observations and owners == [None, None] and not evidence


def test_primary_selection_follows_association_gate_not_point_update_rank(monkeypatch):
    from edgenode_dynamic_overtake import duplicate_partial_surface as module
    value, tracker, observations, models = fixture()
    def conflicting_ranks(*args, **kwargs):
        return dict(unique_mature_moving_owner=1,
            original_association_gate_costs=[1., 2.],
            original_association_gate_limits=[9.21, 9.21],
            original_association_gate_dimensions=[2, 2],
            original_point_gate_costs=[3., 1.],
            original_point_gate_limits=[6.635, 6.635],
            original_point_gate_dimensions=[1, 1])
    monkeypatch.setattr(module, '_original_gate_proof', conflicting_ranks)
    combined, owners, evidence = merge(value, tracker, observations, models)
    assert len(combined) == 1 and owners == [None]
    assert combined[0].center_xy == observations[0].center_xy
    assert evidence[0]['primary_selected_by_minimum_original_association_gate_cost']


def test_scene_memory_gets_one_vehicle_all_eight_raw_solids_and_no_static_ghost():
    from edgenode_dynamic_overtake.geometry_ops import inflate
    from edgenode_dynamic_overtake.scene_memory import SceneMemory
    from edgenode_planning.lane_geometry import PolylineIndex
    value, tracker, observations, models = fixture()
    combined, owners, _ = merge(value, tracker, observations, models)
    assert len(combined) == 1 and owners == [None]
    raw = [list(map(list, piece)) for piece in combined[0].footprints]
    provider = dict(source_stamp_ns=value['source_ns'],
        tracker_session_id='r8-source',
        observation_scene=dict(source_ns=value['source_ns'],
                               points=[point for piece in raw for point in piece]),
        tracks=[dict(id=1, observed_ns=value['source_ns'],
                     state_source_ns=value['source_ns'],
                     source_footprints_raw=raw, missed=False, motion='MOVING')])
    memory = SceneMemory(lambda: provider)
    index = PolylineIndex([(205., 1650., 0.), (205., 1500., 0.)])
    pose = (205., 1616., -math.pi / 2)
    station = index.project(pose[:2])
    memory.update(raw, index, station, 10., .4, pose=pose,
                  stamp=value['source_ns'], now=value['source_ns'] / 1e9)
    assert len(memory.vehicles) == 1
    assert not memory.static.tracks
    assert memory.debug['tracked_vehicle_solids'] == 1
    assert memory.debug['source_owned_partition']
    actual = memory.vehicles[('r8-source', 1)]['shape']
    expected = unary_union([Polygon(inflate(piece, .4)) for piece in raw])
    assert actual.symmetric_difference(expected).area < 1e-12

    terminal = value['source_ns'] + 100_000_000
    provider.clear()
    provider.update(source_stamp_ns=terminal, tracker_session_id='r8-source',
        observation_scene=dict(source_ns=terminal, points=[]), tracks=[])
    memory.update([], index, station, 10., .4, pose=pose,
                  stamp=terminal, now=terminal / 1e9)
    assert len(memory.vehicles) == 1
    assert ('r8-source', 2) not in memory.vehicles
    assert not memory.static.tracks
    assert memory.geometry.union(actual).symmetric_difference(actual).area < 1e-12


def test_general_joint_surface_width_limit_is_still_point_six(monkeypatch):
    from edgenode_dynamic_overtake import view_tracker
    value, _, observations, _ = fixture()
    yaw = value['models'][0]['native_heading_rad']
    monkeypatch.setattr(view_tracker, 'nearest_native',
        lambda matcher, center: (0., math.degrees(yaw)))
    assert not view_tracker.joint_surface_support(
        observations[0], observations[1], object(), 4.93, 2.12)
