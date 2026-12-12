"""Collision-only shadow contracts, including the sealed R8 Case1 source."""
from copy import deepcopy
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import pytest
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union

from edgenode_dynamic_overtake.collision_shadow import (
    BODY_LENGTH_M, BODY_WIDTH_M, MAIN, ROOF,
    NUMERIC_PADDING_M, _circumscribed_circle,
    assess_collision_shadows, diagnostic_collision_shadow,
    prepare_collision_shadow_pair, project_collision_shadow,
)
from edgenode_dynamic_overtake.reported_time import reported_time_view
from edgenode_dynamic_overtake.traffic import projected_piece
from edgenode_planning.vehicle_geometry import (
    morai_sonata_collision_envelope,
)


DATA = Path(__file__).parent / 'data' / (
    'd100-r8-collision-shadow-lineages.json')


def fixture():
    return json.loads(DATA.read_text())


def samples(rows, kind):
    return [deepcopy(row['samples'][kind]) for row in rows]


def actual_union(row):
    return unary_union([Polygon(piece) for piece in row['raw_union_pieces']])


def exact_lineage(rows, kind):
    result = samples(rows, kind)
    for row in result:
        row['lineage'] = dict(forward_degree=1, reverse_degree=1)
    return result


def kinematic_time(source_ns, rate=1., *, short_rate=None):
    """Minimal valid LONG_WINDOW evidence for isolated shadow tests."""
    from edgenode_dynamic_overtake.kinematic_time import (
        BASIS, LONG_WINDOW, SHARED_ENDPOINTS,
    )
    short_rate = rate if short_rate is None else short_rate
    short_future = .07
    original_long_future = .075
    primary_future = max(.08, original_long_future,
                         short_future*(rate/short_rate)**2)
    common = dict(
        rate_std=.03, legacy_increment_scatter_std=.05,
        phase_time_bound_s=.02,
        observed_rate_change_per_source_s=.02,
        source_timestamps_unchanged=True,
        original_increment_sources_preserved=True,
    )
    short = dict(
        common, basis=BASIS, uncertainty_model=SHARED_ENDPOINTS,
        first_source_ns=source_ns-800_000_000,
        last_source_ns=source_ns, rate=short_rate,
        future_rate_std=short_future,
    )
    original_long = dict(
        common, basis=BASIS, uncertainty_model=SHARED_ENDPOINTS,
        first_source_ns=source_ns-1_600_000_000,
        last_source_ns=source_ns, rate=rate,
        future_rate_std=original_long_future,
    )
    return dict(
        common, basis=BASIS, uncertainty_model=LONG_WINDOW,
        first_source_ns=source_ns-2_200_000_000,
        last_source_ns=source_ns, rate=rate,
        future_rate_std=primary_future,
        original_long_window_forecast_floor=original_long,
        short_window_forecast_floor=short,
    )


def prepare_exact(rows, *, owner_id=1, rate=1.):
    return prepare_collision_shadow_pair(
        owner_id, exact_lineage(rows, MAIN), exact_lineage(rows, ROOF),
        kinematic_time=kinematic_time(rows[-1]['source_ns'], rate))


def test_actual_r8_primary_only_reproduces_seven_partial_raw_failures():
    value = fixture()
    rows = value['sources']
    checks = []
    for index, row in enumerate(rows):
        for nominal in (0., .5, 1., 2., 2.3):
            target = row['source_ns'] + round(nominal*1e9)
            future_index = min(range(index, len(rows)),
                key=lambda item: abs(rows[item]['source_ns']-target))
            future = rows[future_index]
            seconds = (future['source_ns']-row['source_ns'])/1e9
            if abs(seconds-nominal) > .075:
                continue
            envelope = Polygon(projected_piece(
                row['primary_track'], seconds, 0., 1.5))
            raw = actual_union(future)
            checks.append(dict(nominal=nominal,
                covered=envelope.covers(raw),
                outside=float(raw.difference(envelope).area)))
    expected = value['expected']
    assert len(checks) == expected['primary_only_partial_containment_checks']
    assert sum(not row['covered'] for row in checks) \
        == expected['primary_only_partial_containment_failures'] == 7
    assert max(row['outside'] for row in checks) == pytest.approx(
        expected['primary_only_maximum_outside_area_m2'], abs=1e-12)
    assert sum(not row['covered'] and row['nominal'] == 0. for row in checks) == 5
    assert sum(not row['covered'] and row['nominal'] == .5 for row in checks) == 2


def test_actual_r8_lineage_never_becomes_ready_and_carries_no_shadow():
    rows = fixture()['sources']
    dispositions = []
    for index in range(4, len(rows)):
        window = rows[index-4:index+1]
        value = prepare_collision_shadow_pair(
            1, samples(window, MAIN), samples(window, ROOF))
        dispositions.append(value)
        assert not value['ready']
        assert value['shadows'] == ()
        assert value['motion_permission'] is False
    assert dispositions
    assert {row['reason'] for row in dispositions} == {
        'D_COLLISION_SHADOW_LINEAGE_AMBIGUOUS'}


def test_actual_r8_diagnostic_envelopes_include_selected_future_raw_but_do_not_release():
    rows = fixture()['sources']
    checks = 0
    for index in range(4, len(rows)):
        window = rows[index-4:index+1]
        prepared = [diagnostic_collision_shadow(
            1, kind, samples(window, kind)) for kind in (MAIN, ROOF)]
        assert all(not value['ready'] and not value['motion_permission']
                   for value in prepared)
        shadows = [value['shadow'] for value in prepared]
        source = rows[index]['source_ns']
        for future in rows[index:]:
            seconds = (future['source_ns']-source)/1e9
            if seconds > 2.3:
                break
            envelope = unary_union([
                Polygon(project_collision_shadow(shadow, seconds, 0.))
                for shadow in shadows])
            assert envelope.buffer(1e-9).covers(actual_union(future))
            checks += 1
    assert checks > 200


def test_orientation_free_body_contains_every_fixed_body_yaw():
    rows = fixture()['sources'][:5]
    prepared = prepare_exact(rows)
    assert prepared['ready'] and not prepared['motion_permission']
    shadow = prepared['shadows'][0]
    envelope = Polygon(project_collision_shadow(shadow, 0., 0.)).buffer(1e-9)
    center = np.asarray(shadow.center_xy)
    for yaw in np.linspace(-math.pi, math.pi, 73):
        forward = np.array((math.cos(yaw), math.sin(yaw)))
        left = np.array((-forward[1], forward[0]))
        for longitudinal in (-BODY_LENGTH_M/2, BODY_LENGTH_M/2):
            for lateral in (-BODY_WIDTH_M/2, BODY_WIDTH_M/2):
                assert envelope.covers(Point(
                    center+longitudinal*forward+lateral*left))


def test_diagnostic_shadow_can_be_projected_but_never_timed_for_release():
    rows = fixture()['sources'][:5]
    shadows = tuple(diagnostic_collision_shadow(
        1, kind, samples(rows, kind))['shadow'] for kind in (MAIN, ROOF))
    assert not any(shadow.lineage_confirmed for shadow in shadows)
    far, _ = _paths()
    source = rows[-1]['source_ns']
    value = assess_collision_shadows(
        far, (100., 1400., 0.), 5., shadows,
        morai_sonata_collision_envelope(), now_ns=source,
        source_ns=source, horizon_s=2.3, margin_m=.4,
        minimum_speed_kmh=0.)
    assert not value['ready']
    assert value['reason'] == 'D_COLLISION_SHADOW_LINEAGE_AMBIGUOUS'
    assert value['motion_permission'] is False


def _paths():
    far = [(100.+index, 1400.) for index in range(101)]
    conflict = [(207., 1615.-index*.5) for index in range(121)]
    return far, conflict


def test_exact_pair_timed_assess_is_order_invariant_and_role_separated():
    rows = fixture()['sources'][:5]
    prepared = prepare_exact(rows)
    assert prepared['ready']
    shadows = prepared['shadows']
    source = prepared['source_ns']
    body = morai_sonata_collision_envelope()
    far, conflict = _paths()
    options = dict(now_ns=source+100_000_000, source_ns=source,
                   horizon_s=2.3, margin_m=.4,
                   minimum_speed_kmh=0.)
    first = assess_collision_shadows(
        far, (100., 1400., 0.), 5., shadows, body, **options)
    reverse = assess_collision_shadows(
        far, (100., 1400., 0.), 5., tuple(reversed(shadows)), body,
        **options)
    assert first == reverse
    assert first['ready'] and first['checked_steps'] == 24
    assert first['hypothesis_keys'] == [[1, MAIN], [1, ROOF]]
    first = assess_collision_shadows(
        conflict, (207., 1615., -math.pi/2), 5., shadows, body,
        **options)
    reverse = assess_collision_shadows(
        conflict, (207., 1615., -math.pi/2), 5.,
        tuple(reversed(shadows)), body, **options)
    assert first == reverse
    assert not first['ready']
    assert first['reason'] == 'D_COLLISION_SHADOW_PREDICTED_CONFLICT'
    assert first['hypothesis_key'] in ([1, MAIN], [1, ROOF])


@pytest.mark.parametrize('defect,reason', [
    ('gap', 'D_COLLISION_SHADOW_SOURCE_GAP'),
    ('session', 'D_COLLISION_SHADOW_SESSION_CHANGED'),
    ('sequence', 'D_COLLISION_SHADOW_SEQUENCE_INVALID'),
    ('source_pair', 'D_COLLISION_SHADOW_SOURCE_PAIR_INVALID'),
    ('piece', 'D_COLLISION_SHADOW_PIECE_PROVENANCE_INVALID'),
    ('raw_piece', 'D_COLLISION_SHADOW_RAW_SUPPORT_INVALID'),
    ('model', 'D_COLLISION_SHADOW_MODEL_MUTATION'),
    ('nonfinite', 'D_COLLISION_SHADOW_RAW_CENTER_INVALID'),
    ('lineage', 'D_COLLISION_SHADOW_LINEAGE_AMBIGUOUS'),
])
def test_provenance_lineage_and_model_defects_fail_closed(defect, reason):
    rows = fixture()['sources'][:5]
    main = exact_lineage(rows, MAIN)
    roof = exact_lineage(rows, ROOF)
    target = roof[2]
    if defect == 'gap':
        for row in roof[2:]:
            row['planning_source_ns'] += 200_000_000
            row['frame_source_ns'] += 200_000_000
    elif defect == 'session':
        target['frame_session_id'] = 'different'
    elif defect == 'sequence':
        target['frame_seq'] = roof[1]['frame_seq']
    elif defect == 'source_pair':
        target['frame_source_ns'] = target['planning_source_ns']+1_000_001
    elif defect == 'piece':
        target['piece_sha256'][-1] = target['piece_sha256'][0]
    elif defect == 'raw_piece':
        target['raw_collision_pieces'][0][0][0] += .01
    elif defect == 'model':
        target['model_width_m'] += .01
    elif defect == 'nonfinite':
        target['raw_center_xy'][0] = float('nan')
    elif defect == 'lineage':
        target['lineage']['forward_degree'] = 2
    value = prepare_collision_shadow_pair(
        1, main, roof,
        kinematic_time=kinematic_time(rows[-1]['source_ns']))
    assert not value['ready'] and value['shadows'] == ()
    assert value['reason'] == reason


def test_assess_stale_duplicate_key_and_immutable_model_fail_closed():
    rows = fixture()['sources'][:5]
    prepared = prepare_exact(rows)
    shadows = prepared['shadows']
    source = prepared['source_ns']
    body = morai_sonata_collision_envelope()
    far, _ = _paths()
    base = dict(points=far, pose=(100., 1400., 0.), speed_kmh=5.,
                body=body, now_ns=source, source_ns=source,
                horizon_s=2.3, margin_m=.4, minimum_speed_kmh=0.)
    stale = assess_collision_shadows(
        shadows=shadows, **dict(base, now_ns=source+600_000_001))
    assert not stale['ready'] and stale['reason'] == 'D_COLLISION_SHADOW_STALE'
    duplicate = assess_collision_shadows(
        shadows=(shadows[0], shadows[0]), **base)
    assert not duplicate['ready']
    assert duplicate['reason'] == 'D_COLLISION_SHADOW_PAIR_INVALID'
    changed = replace(shadows[0], body_width_m=BODY_WIDTH_M+.01)
    mutation = assess_collision_shadows(
        shadows=(changed, shadows[1]), **base)
    assert not mutation['ready']
    assert mutation['reason'] == 'D_COLLISION_SHADOW_MODEL_MUTATION'


def test_exact_lineage_without_validated_physical_time_stays_fail_closed():
    rows = fixture()['sources'][:5]
    main = exact_lineage(rows, MAIN)
    roof = exact_lineage(rows, ROOF)
    missing = prepare_collision_shadow_pair(1, main, roof)
    assert not missing['ready']
    assert missing['reason'] == 'D_COLLISION_SHADOW_TIME_UNPROVEN'
    invalid = kinematic_time(rows[-1]['source_ns'])
    invalid['short_window_forecast_floor']['future_rate_std'] = .01
    invalid = prepare_collision_shadow_pair(
        1, main, roof, kinematic_time=invalid)
    assert not invalid['ready']
    assert invalid['reason'] == 'D_COLLISION_SHADOW_TIME_UNPROVEN'
    invalid = kinematic_time(rows[-1]['source_ns'])
    invalid['original_long_window_forecast_floor']['last_source_ns'] -= 1
    invalid = prepare_collision_shadow_pair(
        1, main, roof, kinematic_time=invalid)
    assert not invalid['ready']
    assert invalid['reason'] == 'D_COLLISION_SHADOW_TIME_UNPROVEN'


def test_correlated_interval_offsets_use_worst_case_ols_slope_support():
    rows = fixture()['sources'][:5]
    main = exact_lineage(rows, MAIN)
    roof = exact_lineage(rows, ROOF)
    times = np.asarray([(row['planning_source_ns']
                         - main[0]['planning_source_ns'])/1e9
                        for row in main])
    centered = times-times.mean()
    support = .2
    for group in (main, roof):
        for coefficient, row in zip(centered, group):
            raw = np.asarray(row['raw_center_xy'])
            direction = 0. if coefficient == 0. else math.copysign(1., coefficient)
            row['fitted_center_xy'] = (raw-np.array((direction*support, 0.))).tolist()
            row['interval_axes'] = []
            row['observed_position_axes'] = 2
            row['unobserved_position_intervals'] = 0
    prepared = prepare_collision_shadow_pair(
        1, main, roof,
        kinematic_time=kinematic_time(rows[-1]['source_ns']))
    assert prepared['ready']
    shadow = next(value for value in prepared['shadows']
                  if value.hypothesis_kind == MAIN)
    denominator = float(centered@centered)
    expected = float(sum(abs(value)*support for value in centered)/denominator)
    old_independent_shrink = support/math.sqrt(denominator)
    assert expected > old_independent_shrink
    assert shadow.velocity_support_mps == pytest.approx(expected, abs=1e-12)
    raw = np.asarray([row['raw_center_xy'] for row in main])
    fitted = np.asarray([row['fitted_center_xy'] for row in main])
    raw_slope = centered@(raw-raw.mean(axis=0))/denominator
    fitted_slope = centered@(fitted-fitted.mean(axis=0))/denominator
    # The separately possible fitted-center velocity is explicitly enclosed;
    # no independence or sqrt(n) assumption is made for row offsets.
    assert np.linalg.norm(raw_slope-fitted_slope) == pytest.approx(expected)
    assert np.linalg.norm(raw_slope-fitted_slope) \
        <= shadow.velocity_support_mps+1e-12


def test_nonunit_source_clock_rate_is_converted_before_physical_projection():
    rows = fixture()['sources'][:5]
    prepared = prepare_exact(rows, rate=.5)
    assert prepared['ready']
    shadow = prepared['shadows'][0]
    assert np.asarray(shadow.velocity_xy_mps) == pytest.approx(
        np.asarray(shadow.source_velocity_xy_mps)/.5)
    shape = Polygon(project_collision_shadow(shadow, 1., 0.))
    projected_center = np.asarray((shape.centroid.x, shape.centroid.y))
    source_center = np.asarray(shadow.center_xy)
    source_velocity = np.asarray(shadow.source_velocity_xy_mps)
    assert projected_center == pytest.approx(source_center+source_velocity/.5,
                                             abs=1e-10)
    # The formerly implicit rate==1 forecast is materially different.
    assert np.linalg.norm(projected_center-(source_center+source_velocity)) > .01


def _translated_full_position_lineage(rows, kind, velocity_x_mps):
    """Create a valid fast lineage without hidden-center velocity support."""
    result = exact_lineage(rows, kind)
    first_source = result[0]['planning_source_ns']
    for row in result:
        elapsed = (row['planning_source_ns']-first_source)/1e9
        shift = np.array((velocity_x_mps*elapsed, 0.))
        row['raw_center_xy'] = (
            np.asarray(row['raw_center_xy'])+shift).tolist()
        row['fitted_center_xy'] = list(row['raw_center_xy'])
        row['interval_axes'] = []
        row['observed_position_axes'] = 2
        row['unobserved_position_intervals'] = 0
        pieces = [(np.asarray(piece)+shift).tolist()
                  for piece in row['raw_collision_pieces']]
        row['raw_collision_pieces'] = pieces
        row['piece_sha256'] = [hashlib.sha256(json.dumps(
            piece, sort_keys=True, separators=(',', ':'),
            allow_nan=False).encode()).hexdigest() for piece in pieces]
    return result


def _one_sigma_clock_shadow(shadow, seconds, source_age_s):
    """Reproduce the rejected pre-fix clock-only Minkowski multiplier."""
    velocity = np.asarray(shadow.source_velocity_xy_mps)
    primary_rate = shadow.time_models[0][0]
    center = (np.asarray(shadow.center_xy)+source_age_s*velocity
              + seconds*velocity/primary_rate)
    base = (2*shadow.position_sigma_m
            + shadow.maximum_center_support_radius_m+NUMERIC_PADDING_M)
    uncertainty = 0.
    for rate, future_std, phase, drift in shadow.time_models:
        lower_rate = max(.2, rate-2*future_std)
        elapsed = source_age_s+seconds/lower_rate
        velocity_bound = (2*elapsed*shadow.velocity_sigma_mps
                          + elapsed*shadow.velocity_support_mps)
        clock_time = seconds*future_std/rate**2
        if seconds > 0.:
            clock_time += (2*phase
                + .5*drift*(seconds/lower_rate)**2)/rate
        process_coefficient = (source_age_s**2/2
            + source_age_s*seconds/lower_rate+seconds**2/2)
        process = (2*process_coefficient
                   * shadow.acceleration_std_mps2)
        model_center = (np.asarray(shadow.center_xy)
            + source_age_s*velocity+seconds*velocity/rate)
        mean_shift = float(np.linalg.norm(model_center-center))
        uncertainty = max(uncertainty, base+velocity_bound
            + float(np.linalg.norm(velocity))*clock_time
            + process+mean_shift)
    return Polygon(_circumscribed_circle(
        center, shadow.raw_support_radius_m+uncertainty))


def test_two_sigma_clock_phase_and_drift_cover_existing_reported_time_piece():
    """The shadow must contain the established traffic projection at 2 sigma."""
    rows = fixture()['sources'][:5]
    main = _translated_full_position_lineage(rows, MAIN, 10.)
    roof = _translated_full_position_lineage(rows, ROOF, 10.)
    evidence = kinematic_time(rows[-1]['source_ns'], rate=.8,
                              short_rate=.9)
    evidence.update(future_rate_std=.12, phase_time_bound_s=.02,
                    observed_rate_change_per_source_s=.02)
    evidence['short_window_forecast_floor'].update(
        future_rate_std=.09, phase_time_bound_s=.015,
        observed_rate_change_per_source_s=.015)
    assert all(model['rate_std'] > 0.
               and model['future_rate_std'] > 0.
               and model['phase_time_bound_s'] > 0.
               and model['observed_rate_change_per_source_s'] > 0.
               for model in (evidence,
                              evidence['original_long_window_forecast_floor'],
                              evidence['short_window_forecast_floor']))
    prepared = prepare_collision_shadow_pair(
        1, main, roof, kinematic_time=evidence)
    assert prepared['ready'] and prepared['motion_permission'] is False
    shadow = prepared['shadows'][0]
    covariance = np.diag([
        shadow.position_sigma_m**2, shadow.position_sigma_m**2,
        shadow.velocity_sigma_mps**2, shadow.velocity_sigma_mps**2,
    ])
    raw = dict(ready=True, source_stamp_ns=rows[-1]['source_ns'],
        kinematic_time=deepcopy(evidence), tracks=[dict(
            id=1, center_xy=list(shadow.center_xy),
            velocity_xy_mps=list(shadow.source_velocity_xy_mps),
            covariance=covariance.tolist(),
            heading_rad=math.atan2(shadow.source_velocity_xy_mps[1],
                                   shadow.source_velocity_xy_mps[0]),
            vehicle_length_model_m=shadow.body_length_m,
            vehicle_width_model_m=shadow.body_width_m,
            road_motion_conditioned=False,
            observed_ns=rows[-1]['source_ns'], missed=False)])
    converted = reported_time_view(raw)
    assert converted is not None
    seconds, source_age = 2.3, .2
    existing = Polygon(projected_piece(
        converted['tracks'][0], seconds, source_age, 1.5))
    corrected = Polygon(project_collision_shadow(
        shadow, seconds, source_age))
    rejected_one_sigma = _one_sigma_clock_shadow(
        shadow, seconds, source_age)
    assert corrected.buffer(1e-9).covers(existing)
    assert existing.difference(rejected_one_sigma).area > 1e-4
    assert corrected.area > rejected_one_sigma.area


def test_assess_rejects_margin_below_existing_point_four_metre_floor():
    rows = fixture()['sources'][:5]
    prepared = prepare_exact(rows)
    far, _ = _paths()
    source = prepared['source_ns']
    result = assess_collision_shadows(
        far, (100., 1400., 0.), 5., prepared['shadows'],
        morai_sonata_collision_envelope(), now_ns=source,
        source_ns=source, horizon_s=2.3, margin_m=.399,
        minimum_speed_kmh=0.)
    assert not result['ready']
    assert result['reason'] == 'D_COLLISION_SHADOW_ASSESS_INVALID'
