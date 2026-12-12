"""Fail-closed collision-only forecasts for unresolved sensor identities.

The shadows in this module are deliberately not tracking identities and must
never be exposed to lead selection or overtake admission.  They exist only to
audit a native path before publication while a main/roof identity pair is
ambiguous.  No threshold in the motion classifier is changed here.
"""
from dataclasses import dataclass, fields
import hashlib
import json
import math

import numpy as np


MAIN = 'main'
ROOF = 'roof_front'
KINDS = (MAIN, ROOF)
BODY_LENGTH_M = 4.93
BODY_WIDTH_M = 2.12
MEASUREMENT_STD_M = .3
ACCELERATION_STD_MPS2 = 1.5
MINIMUM_SOURCES = 5
MINIMUM_SPAN_NS = 400_000_000
MAXIMUM_GAP_NS = 150_000_000
MAXIMUM_PAIR_SOURCE_DELTA_NS = 1_000_000
MINIMUM_HORIZON_S = 2.3
MINIMUM_MARGIN_M = .4
STEP_S = .1
NUMERIC_PADDING_M = .1
ORIENTATION_SIDES = 32


class CollisionShadowError(ValueError):
    """A contract failure which must retain zero-command identity HOLD."""
    def __init__(self, reason):
        super().__init__(reason)
        self.reason = reason


@dataclass(frozen=True)
class CollisionShadow:
    """Immutable, collision-only role hypothesis; never a public track."""
    owner_id: int
    hypothesis_kind: str
    planning_source_ns: int
    frame_source_ns: int
    frame_session_id: str
    frame_status_seq: int
    frame_seq: int
    sources: tuple
    center_xy: tuple
    source_velocity_xy_mps: tuple
    velocity_xy_mps: tuple
    position_sigma_m: float
    velocity_sigma_mps: float
    velocity_support_mps: float
    maximum_fit_residual_m: float
    maximum_center_support_radius_m: float
    raw_support_radius_m: float
    body_length_m: float
    body_width_m: float
    acceleration_std_mps2: float
    lineage_confirmed: bool
    time_basis: str
    time_models: tuple
    lineage_digest: str
    contract_digest: str

    @property
    def key(self):
        return self.owner_id, self.hypothesis_kind


def _finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _positive_integer(value):
    return type(value) is int and value > 0


def _nonnegative_integer(value):
    return type(value) is int and value >= 0


def _pair(value, reason):
    try:
        result = np.asarray(value, dtype=float)
    except (TypeError, ValueError):
        raise CollisionShadowError(reason)
    if result.shape != (2,) or not np.isfinite(result).all():
        raise CollisionShadowError(reason)
    return result


def _hex_digest(value):
    return (isinstance(value, str) and len(value) == 64
            and all(character in '0123456789abcdef' for character in value))


def _canonical(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'),
                      allow_nan=False).encode()


def _digest(value):
    return hashlib.sha256(_canonical(value)).hexdigest()


def _sample_contract(sample, kind):
    if not isinstance(sample, dict):
        raise CollisionShadowError('D_COLLISION_SHADOW_PROVENANCE_INVALID')
    if sample.get('sensor_kind') != kind:
        raise CollisionShadowError('D_COLLISION_SHADOW_SENSOR_KIND_INVALID')
    integers = ('planning_source_ns', 'frame_source_ns', 'frame_status_seq',
                'frame_seq')
    if any(not _positive_integer(sample.get(name)) for name in integers):
        raise CollisionShadowError('D_COLLISION_SHADOW_PROVENANCE_INVALID')
    if not _nonnegative_integer(sample.get('object_index')):
        raise CollisionShadowError('D_COLLISION_SHADOW_PROVENANCE_INVALID')
    if abs(sample['frame_source_ns']-sample['planning_source_ns']) \
            > MAXIMUM_PAIR_SOURCE_DELTA_NS:
        raise CollisionShadowError('D_COLLISION_SHADOW_SOURCE_PAIR_INVALID')
    if (not isinstance(sample.get('frame_session_id'), str)
            or not sample['frame_session_id']):
        raise CollisionShadowError('D_COLLISION_SHADOW_SESSION_INVALID')
    if not str(sample.get('frame_status_state', '')).startswith('READY_'):
        raise CollisionShadowError('D_COLLISION_SHADOW_SOURCE_NOT_READY')
    if not _hex_digest(sample.get('frame_obstacle_digest')):
        raise CollisionShadowError('D_COLLISION_SHADOW_PROVENANCE_INVALID')
    if sample.get('prejoined') is not False:
        raise CollisionShadowError('D_COLLISION_SHADOW_PREJOINED_SOURCE')
    if (not _finite_number(sample.get('model_length_m'))
            or not _finite_number(sample.get('model_width_m'))
            or abs(sample['model_length_m']-BODY_LENGTH_M) > 1e-12
            or abs(sample['model_width_m']-BODY_WIDTH_M) > 1e-12):
        raise CollisionShadowError('D_COLLISION_SHADOW_MODEL_MUTATION')
    indices = sample.get('footprint_indices')
    pieces = sample.get('piece_sha256')
    if (not isinstance(indices, (list, tuple))
            or not isinstance(pieces, (list, tuple)) or not indices
            or len(indices) != len(pieces)
            or len(set(indices)) != len(indices)
            or len(set(pieces)) != len(pieces)
            or any(type(index) is not int or index < 0 for index in indices)
            or any(not _hex_digest(piece) for piece in pieces)):
        raise CollisionShadowError('D_COLLISION_SHADOW_PIECE_PROVENANCE_INVALID')
    raw = _pair(sample.get('raw_center_xy'),
                'D_COLLISION_SHADOW_RAW_CENTER_INVALID')
    fitted = _pair(sample.get('fitted_center_xy'),
                   'D_COLLISION_SHADOW_FITTED_CENTER_INVALID')
    intervals = sample.get('interval_axes')
    observed_axes = sample.get('observed_position_axes')
    unobserved_intervals = sample.get('unobserved_position_intervals')
    if (not isinstance(intervals, (list, tuple))
            or (intervals and (observed_axes, unobserved_intervals) != (1, 1))
            or (not intervals and
                (observed_axes, unobserved_intervals) != (2, 0))):
        raise CollisionShadowError('D_COLLISION_SHADOW_INTERVAL_INVALID')
    interval_radius = 0.
    normalized_intervals = []
    for row in intervals:
        if not isinstance(row, dict):
            raise CollisionShadowError('D_COLLISION_SHADOW_INTERVAL_INVALID')
        axis = _pair(row.get('axis'), 'D_COLLISION_SHADOW_INTERVAL_INVALID')
        norm = float(np.linalg.norm(axis))
        low, high = row.get('low'), row.get('high')
        if (abs(norm-1.) > 1e-6 or not _finite_number(low)
                or not _finite_number(high) or not low < high):
            raise CollisionShadowError('D_COLLISION_SHADOW_INTERVAL_INVALID')
        projection = float(fitted @ axis)
        interval_radius = max(interval_radius, abs(low-projection),
                              abs(high-projection))
        normalized_intervals.append((tuple(axis), float(low), float(high)))
    raw_pieces = sample.get('raw_collision_pieces')
    if (not isinstance(raw_pieces, (list, tuple))
            or len(raw_pieces) != len(pieces)):
        raise CollisionShadowError('D_COLLISION_SHADOW_RAW_SUPPORT_INVALID')
    normalized_pieces = []
    for piece, expected in zip(raw_pieces, pieces):
        try:
            points = np.asarray(piece, dtype=float)
        except (TypeError, ValueError):
            raise CollisionShadowError('D_COLLISION_SHADOW_RAW_SUPPORT_INVALID')
        if (points.shape != (8, 2) or not np.isfinite(points).all()
                or _digest(points.tolist()) != expected):
            raise CollisionShadowError('D_COLLISION_SHADOW_RAW_SUPPORT_INVALID')
        normalized_pieces.append(points)
    points = np.concatenate(normalized_pieces)
    if not np.isfinite(points).all():
        raise CollisionShadowError('D_COLLISION_SHADOW_RAW_SUPPORT_INVALID')
    support_radius = (float(np.linalg.norm(raw-fitted)) + interval_radius)
    raw_radius = float(np.max(np.linalg.norm(points-raw, axis=1)))
    lineage = sample.get('lineage')
    if not isinstance(lineage, dict):
        raise CollisionShadowError('D_COLLISION_SHADOW_LINEAGE_UNPROVEN')
    return dict(
        planning_source_ns=sample['planning_source_ns'],
        frame_source_ns=sample['frame_source_ns'],
        frame_session_id=sample['frame_session_id'],
        frame_status_seq=sample['frame_status_seq'],
        frame_seq=sample['frame_seq'],
        object_index=sample['object_index'],
        frame_obstacle_digest=sample['frame_obstacle_digest'],
        footprint_indices=tuple(indices), piece_sha256=tuple(pieces),
        raw_center=raw, fitted_center=fitted,
        intervals=tuple(normalized_intervals),
        support_radius=support_radius, raw_radius=raw_radius,
        lineage_forward_degree=lineage.get('forward_degree'),
        lineage_reverse_degree=lineage.get('reverse_degree'),
    )


def _validated_lineage(samples, kind, *, require_lineage):
    if not isinstance(samples, (list, tuple)) or len(samples) < MINIMUM_SOURCES:
        raise CollisionShadowError('D_COLLISION_SHADOW_WARMUP')
    rows = [_sample_contract(sample, kind) for sample in samples]
    sources = [row['planning_source_ns'] for row in rows]
    if any(second <= first for first, second in zip(sources, sources[1:])):
        raise CollisionShadowError('D_COLLISION_SHADOW_SOURCE_ORDER_INVALID')
    gaps = [second-first for first, second in zip(sources, sources[1:])]
    if max(gaps) > MAXIMUM_GAP_NS or sources[-1]-sources[0] < MINIMUM_SPAN_NS:
        raise CollisionShadowError('D_COLLISION_SHADOW_SOURCE_GAP')
    if len({row['frame_session_id'] for row in rows}) != 1:
        raise CollisionShadowError('D_COLLISION_SHADOW_SESSION_CHANGED')
    if (any(second['frame_status_seq'] <= first['frame_status_seq']
            or second['frame_seq'] <= first['frame_seq']
            for first, second in zip(rows, rows[1:]))):
        raise CollisionShadowError('D_COLLISION_SHADOW_SEQUENCE_INVALID')
    if len({row['frame_obstacle_digest'] for row in rows}) != len(rows):
        raise CollisionShadowError('D_COLLISION_SHADOW_PROVENANCE_REUSED')
    if require_lineage and any(
            row['lineage_forward_degree'] != 1
            or row['lineage_reverse_degree'] != 1 for row in rows[1:]):
        raise CollisionShadowError('D_COLLISION_SHADOW_LINEAGE_AMBIGUOUS')
    return rows


def _validated_time_models(evidence, source_ns):
    from .kinematic_time import (
        BASIS,LONG_WINDOW,SHARED_ENDPOINTS,LONG_PRECISION_MIN_NS,
        LONG_PRECISION_MAX_NS,ORIGINAL_LONG_FORECAST_MIN_NS,
        ORIGINAL_LONG_FORECAST_MAX_NS,SHORT_FORECAST_MIN_NS,
        SHORT_FORECAST_MAX_NS)
    if (not isinstance(evidence, dict) or evidence.get('basis') != BASIS
            or evidence.get('uncertainty_model') != LONG_WINDOW
            or evidence.get('last_source_ns') != source_ns
            or evidence.get('source_timestamps_unchanged') is not True
            or evidence.get('original_increment_sources_preserved') is not True):
        raise CollisionShadowError('D_COLLISION_SHADOW_TIME_UNPROVEN')
    first = evidence.get('first_source_ns')
    if (type(first) is not int
            or not LONG_PRECISION_MIN_NS <= source_ns-first <=
                LONG_PRECISION_MAX_NS):
        raise CollisionShadowError('D_COLLISION_SHADOW_TIME_UNPROVEN')

    def model(row, *, floor):
        required = ('rate', 'rate_std', 'future_rate_std',
                    'legacy_increment_scatter_std', 'phase_time_bound_s',
                    'observed_rate_change_per_source_s')
        if (not isinstance(row, dict)
                or any(not _finite_number(row.get(key)) or row[key] < 0.
                       for key in required)
                or not .2 <= row['rate'] <= 2.
                or (not floor and row['rate_std'] > .15)
                or row['future_rate_std'] < max(
                    row['rate_std'], row['legacy_increment_scatter_std'])
                or row.get('original_increment_sources_preserved') is not True
                or row.get('source_timestamps_unchanged') is not True):
            raise CollisionShadowError('D_COLLISION_SHADOW_TIME_UNPROVEN')
        if floor and (row.get('basis') != BASIS
                      or row.get('uncertainty_model') != SHARED_ENDPOINTS
                      or row.get('last_source_ns') != source_ns):
            raise CollisionShadowError('D_COLLISION_SHADOW_TIME_UNPROVEN')
        return (float(row['rate']), float(row['future_rate_std']),
                float(row['phase_time_bound_s']),
                float(row['observed_rate_change_per_source_s']))

    primary = model(evidence, floor=False)
    floors=[]
    for name,minimum,maximum in (
            ('original_long_window_forecast_floor',
             ORIGINAL_LONG_FORECAST_MIN_NS,ORIGINAL_LONG_FORECAST_MAX_NS),
            ('short_window_forecast_floor',
             SHORT_FORECAST_MIN_NS,SHORT_FORECAST_MAX_NS)):
        row=evidence.get(name)
        first=row.get('first_source_ns') if isinstance(row,dict) else None
        if (type(first) is not int or
                not minimum<=source_ns-first<=maximum):
            raise CollisionShadowError('D_COLLISION_SHADOW_TIME_UNPROVEN')
        value=model(row,floor=True)
        if primary[1]<value[1]*(primary[0]/value[0])**2:
            raise CollisionShadowError('D_COLLISION_SHADOW_TIME_UNPROVEN')
        floors.append(value)
    return (primary,*floors)


def _fit_shadow(owner_id, kind, samples, *, require_lineage,
                time_models=(), time_basis='SOURCE_CLOCK_DIAGNOSTIC_ONLY'):
    if not _positive_integer(owner_id) or kind not in KINDS:
        raise CollisionShadowError('D_COLLISION_SHADOW_IDENTITY_INVALID')
    rows = _validated_lineage(samples, kind, require_lineage=require_lineage)
    sources = np.asarray([row['planning_source_ns'] for row in rows],
                         dtype=np.int64)
    times = (sources-sources[0]).astype(float) / 1e9
    centered_time = times-times.mean()
    denominator = float(centered_time @ centered_time)
    if not math.isfinite(denominator) or denominator <= 0.:
        raise CollisionShadowError('D_COLLISION_SHADOW_VELOCITY_UNPROVEN')
    centers = np.asarray([row['raw_center'] for row in rows])
    centered_position = centers-centers.mean(axis=0)
    velocity = centered_time @ centered_position / denominator
    intercept = centers.mean(axis=0)-times.mean()*velocity
    residuals = centers-(intercept+times[:, None]*velocity)
    maximum_residual = float(np.max(np.linalg.norm(residuals, axis=1)))
    maximum_support = max(row['support_radius'] for row in rows)
    # Measurement/residual scatter keeps its existing two-sigma treatment.
    # Hidden center intervals are bounded generators, not independent random
    # rows: retain their adversarial OLS slope support as a Minkowski term.
    variance = MEASUREMENT_STD_M**2 + maximum_residual**2
    position_sigma = math.sqrt(variance)
    velocity_sigma = math.sqrt(variance/denominator)
    velocity_support = sum(abs(float(value))*row['support_radius']
                           for value, row in zip(centered_time, rows)) \
        / denominator
    body_radius = .5*math.hypot(BODY_LENGTH_M, BODY_WIDTH_M)
    raw_support_radius = max(body_radius, rows[-1]['raw_radius'])
    lineage_value = [{
        key: (value.tolist() if isinstance(value, np.ndarray) else value)
        for key, value in row.items() if key not in ('raw_center', 'fitted_center')
    } | {'raw_center': row['raw_center'].tolist(),
         'fitted_center': row['fitted_center'].tolist()} for row in rows]
    lineage_digest = _digest(lineage_value)
    values = dict(
        owner_id=owner_id, hypothesis_kind=kind,
        planning_source_ns=rows[-1]['planning_source_ns'],
        frame_source_ns=rows[-1]['frame_source_ns'],
        frame_session_id=rows[-1]['frame_session_id'],
        frame_status_seq=rows[-1]['frame_status_seq'],
        frame_seq=rows[-1]['frame_seq'],
        sources=tuple(int(value) for value in sources),
        center_xy=tuple(float(value) for value in centers[-1]),
        source_velocity_xy_mps=tuple(float(value) for value in velocity),
        velocity_xy_mps=tuple(float(value) for value in (
            velocity/(time_models[0][0] if time_models else 1.))),
        position_sigma_m=position_sigma,
        velocity_sigma_mps=velocity_sigma,
        velocity_support_mps=velocity_support,
        maximum_fit_residual_m=maximum_residual,
        maximum_center_support_radius_m=maximum_support,
        raw_support_radius_m=raw_support_radius,
        body_length_m=BODY_LENGTH_M, body_width_m=BODY_WIDTH_M,
        acceleration_std_mps2=ACCELERATION_STD_MPS2,
        lineage_confirmed=require_lineage,
        time_basis=time_basis,
        time_models=tuple(tuple(float(item) for item in row)
                          for row in time_models),
        lineage_digest=lineage_digest,
    )
    values['contract_digest'] = _digest(values)
    return CollisionShadow(**values)


def prepare_collision_shadow_pair(owner_id, main_samples, roof_samples, *,
                                  kinematic_time=None):
    """Return two ready shadows or a zero-motion fail-closed disposition."""
    try:
        main_rows = _validated_lineage(main_samples, MAIN,
                                       require_lineage=True)
        roof_rows = _validated_lineage(roof_samples, ROOF,
                                       require_lineage=True)
        if len(main_rows) != len(roof_rows):
            raise CollisionShadowError('D_COLLISION_SHADOW_PAIR_MISMATCH')
        for main, roof in zip(main_rows, roof_rows):
            if (main['planning_source_ns'] != roof['planning_source_ns']
                    or main['frame_seq'] != roof['frame_seq']
                    or abs(main['frame_source_ns']-roof['frame_source_ns'])
                        > MAXIMUM_PAIR_SOURCE_DELTA_NS
                    or set(main['piece_sha256']) & set(roof['piece_sha256'])):
                raise CollisionShadowError('D_COLLISION_SHADOW_PAIR_MISMATCH')
        if main_rows[-1]['frame_session_id'] == roof_rows[-1]['frame_session_id']:
            raise CollisionShadowError('D_COLLISION_SHADOW_SENSOR_SESSION_ALIAS')
        time_models = _validated_time_models(
            kinematic_time, main_rows[-1]['planning_source_ns'])
        from .kinematic_time import BASIS as TIME_BASIS
        shadows = (_fit_shadow(owner_id, MAIN, main_samples,
                               require_lineage=True, time_models=time_models,
                               time_basis=TIME_BASIS),
                   _fit_shadow(owner_id, ROOF, roof_samples,
                               require_lineage=True, time_models=time_models,
                               time_basis=TIME_BASIS))
        shadows = tuple(sorted(shadows, key=lambda shadow: shadow.key))
        return dict(ready=True, reason='D_COLLISION_SHADOW_PAIR_READY',
                    source_ns=shadows[0].planning_source_ns,
                    shadows=shadows, motion_permission=False,
                    collision_only=True)
    except CollisionShadowError as error:
        return dict(ready=False, reason=error.reason, source_ns=None,
                    shadows=(), motion_permission=False,
                    collision_only=True)


def diagnostic_collision_shadow(owner_id, kind, samples):
    """Offline envelope audit only; never qualifies a lineage or motion."""
    shadow = _fit_shadow(owner_id, kind, samples, require_lineage=False)
    return dict(shadow=shadow, ready=False, motion_permission=False,
                reason='D_COLLISION_SHADOW_DIAGNOSTIC_ONLY')


def _shadow_contract(shadow):
    values = {field.name: getattr(shadow, field.name) for field in fields(shadow)
              if field.name != 'contract_digest'}
    return _digest(values)


def _validate_shadow(shadow, *, require_lineage=False):
    if not isinstance(shadow, CollisionShadow):
        raise CollisionShadowError('D_COLLISION_SHADOW_INVALID')
    numbers = (shadow.position_sigma_m, shadow.velocity_sigma_mps,
               shadow.velocity_support_mps,
               shadow.maximum_fit_residual_m,
               shadow.maximum_center_support_radius_m,
               shadow.raw_support_radius_m, shadow.body_length_m,
               shadow.body_width_m, shadow.acceleration_std_mps2)
    if (not _positive_integer(shadow.owner_id)
            or shadow.hypothesis_kind not in KINDS
            or not _positive_integer(shadow.planning_source_ns)
            or any(not _finite_number(value) or value < 0. for value in numbers)
            or shadow.body_length_m != BODY_LENGTH_M
            or shadow.body_width_m != BODY_WIDTH_M
            or shadow.acceleration_std_mps2 != ACCELERATION_STD_MPS2
            or type(shadow.lineage_confirmed) is not bool
            or not isinstance(shadow.time_basis, str)
            or (shadow.lineage_confirmed and len(shadow.time_models) != 3)
            or (not shadow.lineage_confirmed and shadow.time_models != ())
            or _pair(shadow.center_xy, 'D_COLLISION_SHADOW_INVALID').shape != (2,)
            or _pair(shadow.source_velocity_xy_mps,
                     'D_COLLISION_SHADOW_INVALID').shape != (2,)
            or _pair(shadow.velocity_xy_mps,
                     'D_COLLISION_SHADOW_INVALID').shape != (2,)
            or shadow.contract_digest != _shadow_contract(shadow)):
        raise CollisionShadowError('D_COLLISION_SHADOW_MODEL_MUTATION')
    if require_lineage and not shadow.lineage_confirmed:
        raise CollisionShadowError('D_COLLISION_SHADOW_LINEAGE_AMBIGUOUS')
    return shadow


def _circumscribed_circle(center, radius):
    # Vertices at radius/cos(pi/n) make every edge tangent to the requested
    # circle, so the finite polygon contains every possible body orientation.
    outer = radius / math.cos(math.pi/ORIENTATION_SIDES)
    return tuple((float(center[0] + outer*math.cos(
                      (2*index+1)*math.pi/ORIENTATION_SIDES)),
                  float(center[1] + outer*math.sin(
                      (2*index+1)*math.pi/ORIENTATION_SIDES)))
                 for index in range(ORIENTATION_SIDES))


def project_collision_shadow(shadow, seconds, source_age_s):
    """Project one full-body collision hypothesis with an isotropic floor."""
    shadow = _validate_shadow(shadow)
    if (not _finite_number(seconds) or not _finite_number(source_age_s)
            or not 0. <= seconds <= 10. or not 0. <= source_age_s <= .6):
        raise CollisionShadowError('D_COLLISION_SHADOW_TIME_INVALID')
    source_velocity = np.asarray(shadow.source_velocity_xy_mps)
    if shadow.lineage_confirmed:
        models = shadow.time_models
    else:
        # Diagnostic projection is explicitly source-clock only and is sealed
        # out of assess_collision_shadows by the lineage_confirmed check.
        models = ((1., 0., 0., 0.),)
    primary_rate = models[0][0]
    center = (np.asarray(shadow.center_xy) + source_age_s*source_velocity
              + seconds*source_velocity/primary_rate)
    base_position = (2*shadow.position_sigma_m
                     + shadow.maximum_center_support_radius_m
                     + NUMERIC_PADDING_M)
    uncertainty = 0.
    for rate, future_std, phase, drift in models:
        lower_rate = max(.2, rate-2*future_std)
        elapsed_bound = source_age_s+seconds/lower_rate
        # Position and OLS velocity support may be fully correlated.  Adding
        # their radii is the required Minkowski upper bound; no sqrt(n) gain.
        velocity = (2*elapsed_bound*shadow.velocity_sigma_mps
                    + elapsed_bound*shadow.velocity_support_mps)
        # projected_moments carries this clock coefficient as a one-sigma
        # covariance generator and projected_piece expands it at two sigma.
        # Collision shadows use a scalar Minkowski generator instead, so the
        # same two-sigma factor has to be applied explicitly to rate, phase
        # and drift together.
        clock_time_one_sigma = seconds*future_std/rate**2
        if seconds > 0.:
            clock_time_one_sigma += (2*phase
                + .5*drift*(seconds/lower_rate)**2)/rate
        clock_time = 2*clock_time_one_sigma
        clock = float(np.linalg.norm(source_velocity))*clock_time
        process_coefficient = (source_age_s**2/2
            + source_age_s*seconds/lower_rate + seconds**2/2)
        process = 2*process_coefficient*shadow.acceleration_std_mps2
        model_center = (np.asarray(shadow.center_xy)
            + source_age_s*source_velocity + seconds*source_velocity/rate)
        mean_shift = float(np.linalg.norm(model_center-center))
        uncertainty = max(uncertainty, base_position+velocity+clock
                          +process+mean_shift)
    radius = shadow.raw_support_radius_m + uncertainty
    return _circumscribed_circle(center, radius)


def assess_collision_shadows(points, pose, speed_kmh, shadows, body, *,
                             now_ns, source_ns, horizon_s=MINIMUM_HORIZON_S,
                             margin_m=MINIMUM_MARGIN_M,
                             minimum_speed_kmh=None):
    """Timed native-path audit with role-separated, order-invariant sweeps."""
    from .fixed_path_work import polyline_index
    from .traffic import convex_hull, polygon_distance, swept_body
    from edgenode_planning.lane_geometry import sample
    try:
        if (type(now_ns) is not int or type(source_ns) is not int
                or not _finite_number(speed_kmh)
                or not _finite_number(horizon_s)
                or not _finite_number(margin_m)
                or margin_m < MINIMUM_MARGIN_M):
            raise CollisionShadowError('D_COLLISION_SHADOW_ASSESS_INVALID')
        ordered = tuple(sorted((_validate_shadow(shadow, require_lineage=True)
                                for shadow in shadows),
                               key=lambda shadow: shadow.key))
        if (len(ordered) != 2 or {shadow.hypothesis_kind for shadow in ordered}
                != set(KINDS) or len({shadow.key for shadow in ordered}) != 2
                or len({shadow.owner_id for shadow in ordered}) != 1
                or any(shadow.planning_source_ns != source_ns
                       for shadow in ordered)):
            raise CollisionShadowError('D_COLLISION_SHADOW_PAIR_INVALID')
        age = (now_ns-source_ns) / 1e9
        if not -.05 <= age <= .6:
            raise CollisionShadowError('D_COLLISION_SHADOW_STALE')
        age = max(0., age)
        index = polyline_index(points)
        station = max(0., index.project(pose[:2]))
        speed = speed_kmh / 3.6
        lower = speed if minimum_speed_kmh is None else minimum_speed_kmh / 3.6
        if not 0. <= lower <= speed:
            raise CollisionShadowError('D_COLLISION_SHADOW_SPEED_INVALID')
        horizon_s = max(MINIMUM_HORIZON_S, horizon_s,
                        .3+speed/(2*4.)+.6)
        if index.lengths[-1]-station < speed*horizon_s+1.:
            raise CollisionShadowError('D_COLLISION_SHADOW_SHORT_PATH')
        previous = {}
        minimum = math.inf
        last_t = 0.
        steps = 0
        for value in np.arange(0., horizon_s+.05, STEP_S):
            t = float(value)
            lo = station+lower*last_t
            hi = station+speed*t
            stations = [lo]
            stations.extend(s for s in index.lengths if lo < s < hi)
            stations.append(hi)
            first, tangent = sample(points, lo, index.lengths)
            prior = (pose if last_t == 0. else
                     (*first[:2], math.atan2(tangent[1], tangent[0])))
            ego_pieces = []
            for progress in stations:
                point, tangent = sample(points, progress, index.lengths)
                current = (*point[:2], math.atan2(tangent[1], tangent[0]))
                ego_pieces.extend(swept_body(body, prior, current))
                prior = current
            ego = convex_hull(ego_pieces)
            for shadow in ordered:
                shape = project_collision_shadow(shadow, t, age)
                before = previous.get(shadow.key, shape)
                swept = convex_hull(list(before)+list(shape))
                gap = polygon_distance(ego, swept)
                minimum = min(minimum, gap)
                if gap <= margin_m:
                    return dict(ready=False,
                        reason='D_COLLISION_SHADOW_PREDICTED_CONFLICT',
                        hypothesis_key=list(shadow.key), time_s=t,
                        gap_m=gap, horizon_s=horizon_s,
                        source_age_s=age, checked_steps=steps+1,
                        motion_permission=False)
                previous[shadow.key] = shape
            steps += 1
            last_t = t
        return dict(ready=True, reason='D_COLLISION_SHADOW_TIMED_WINDOW_CLEAR',
                    minimum_gap_m=(None if not math.isfinite(minimum) else minimum),
                    horizon_s=horizon_s, source_age_s=age,
                    checked_steps=steps,
                    hypothesis_keys=[list(shadow.key) for shadow in ordered],
                    ego_speed_envelope_kmh=[lower*3.6, speed*3.6],
                    motion_permission=False)
    except (CollisionShadowError, ValueError, TypeError, KeyError,
            np.linalg.LinAlgError) as error:
        reason = (error.reason if isinstance(error, CollisionShadowError)
                  else 'D_COLLISION_SHADOW_INVALID')
        return dict(ready=False, reason=reason, motion_permission=False)
