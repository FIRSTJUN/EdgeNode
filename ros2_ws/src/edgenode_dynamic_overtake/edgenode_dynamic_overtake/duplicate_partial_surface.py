"""Fail-closed collapse of one source's duplicate partial body surfaces.

This is deliberately narrower than ``joint_surface_support``.  It covers the
R8 source case where two unowned, one-point/one-interval fits describe almost
the same raw body.  The already selected primary measurement is retained once;
the secondary contributes collision geometry only, so it cannot make the KF
more confident.
"""
from dataclasses import replace
import math

import numpy as np
from shapely.affinity import translate
from shapely.geometry import Polygon
from shapely.ops import unary_union

from .component_provenance import (
    AMBIGUITY_BASIS, AMBIGUITY_KIND, HOLD_ONLY_BASIS, HOLD_ONLY_KIND,
    hold_only_cross_sensor_pair, hold_only_next_state,
    unconditioned_cross_sensor_pair)


BASIS = 'UNIQUE_STRONGLY_OVERLAPPING_UNOWNED_PARTIAL_SURFACE_V1'
CURVED_CROSS_SENSOR_BASIS = (
    'UNIQUE_TEMPORALLY_OVERLAPPING_CURVED_CROSS_SENSOR_SURFACE_V1')
COMPLEMENTARY_CROSS_SENSOR_BASIS = (
    'UNIQUE_TEMPORALLY_CONTAINED_COMPLEMENTARY_CROSS_SENSOR_SURFACE_V1')
TURNING_BASIS = AMBIGUITY_KIND

# The ordinary one-body allowance remains +0.60 m.  The width value below is
# only a closed upper bound for this duplicate-raw-support proof (the preserved
# R8 source is +0.632739675 m); it is not a general passenger-body allowance.
# Both individual fits must already have been accepted by vehicle_observation,
# and their union may not expand the larger native envelope even numerically.
_MAX_DUPLICATE_RAW_LENGTH_OVER_PRIOR_M = .60
_MAX_DUPLICATE_RAW_WIDTH_OVER_PRIOR_M = .65
_MAX_RAW_CENTER_DELTA_M = .15
_MAX_FITTED_CENTER_DELTA_M = .05
_MAX_NATIVE_BOUND_DELTA_M = .10
_MIN_SMALLER_OVERLAP_RATIO = .85
_MIN_UNION_OVERLAP_RATIO = .60
_MAX_HAUSDORFF_M = .50
_MAX_HEADING_DELTA_RAD = .01
_NUMERIC_M = 1e-9
_TURNING_MIN_SMALLER_OVERLAP_RATIO = .99
_TURNING_MIN_TEMPORAL_SMALLER_OVERLAP_RATIO = .90
_TURNING_MAX_RAW_CENTER_DELTA_M = .15
_TURNING_MAX_FITTED_CENTER_DELTA_M = .05
_TURNING_MAX_NATIVE_BOUND_DELTA_M = .10
_TURNING_MAX_ENVELOPE_EXPANSION_M = 1e-9
_CURVED_MAX_HEADING_DELTA_RAD = .05
_CURVED_MAX_RAW_CENTER_DELTA_M = .35
_CURVED_MAX_FITTED_CENTER_DELTA_M = .25
_CURVED_MIN_SMALLER_OVERLAP_RATIO = .90
_CURVED_MIN_UNION_OVERLAP_RATIO = .65
_CURVED_MAX_HAUSDORFF_M = .75
_CURVED_MIN_TEMPORAL_SMALLER_OVERLAP_RATIO = .90
_COMPLEMENTARY_MIN_CURRENT_COVERAGE_RATIO = .80


def _finite_number(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


def _matching_model(observation, models, raw_support_owner=None):
    candidates = [model for model in models
        if model.get('reason') == 'D_EGO_VIEW_CONSISTENT_PASSENGER_FACE_PRIOR'
        and tuple(model.get('fitted_center_xy') or ()) == tuple(observation.center_xy)
        and tuple(model.get('raw_center_xy') or ()) == tuple(observation.surface_center_xy)
        and model.get('observed_position_axes') == 1
        and model.get('unobserved_position_intervals') == 1
        and model.get('base_reason') == 'PASSENGER_RECTANGLE_VISIBLE_FACE_MODEL'
        and model.get('raw_collision_solids_unchanged') is True
        and model.get('raw_support_owner') == raw_support_owner]
    return candidates[0] if len(candidates) == 1 else None


def _partial_axes(observation):
    points = np.asarray(getattr(observation, 'point_axes', ()), dtype=float)
    intervals = getattr(observation, 'interval_axes', ())
    if points.shape != (1, 2) or len(intervals) != 1:
        return None
    interval_axis, low, high = intervals[0]
    interval_axis = np.asarray(interval_axis, dtype=float)
    if (interval_axis.shape != (2,) or not np.isfinite(points).all()
            or not np.isfinite(interval_axis).all()
            or not _finite_number(low) or not _finite_number(high)
            or low > high
            or not np.allclose(points @ points.T, np.ones((1, 1)),
                               atol=1e-12, rtol=0.)
            or not math.isclose(float(interval_axis @ interval_axis), 1.,
                                abs_tol=1e-12, rel_tol=0.)
            or not math.isclose(float(points[0] @ interval_axis), 0.,
                                abs_tol=1e-12, rel_tol=0.)):
        return None
    return points[0], interval_axis


def _raw_union(observation):
    pieces = []
    vertices = []
    for piece in observation.footprints:
        value = np.asarray(piece, dtype=float)
        if (value.ndim != 2 or value.shape[1] != 2 or len(value) < 3
                or not np.isfinite(value).all()):
            return None, None
        shape = Polygon(value)
        if shape.is_empty or not shape.is_valid or shape.area <= 0.:
            return None, None
        pieces.append(shape)
        vertices.append(value)
    if not pieces:
        return None, None
    combined = unary_union(pieces)
    if combined.is_empty or not combined.is_valid or combined.area <= 0.:
        return None, None
    return combined, np.concatenate(vertices)


def _model_geometry(observation, model, vertices, length, width):
    link = model.get('native_link')
    yaw = model.get('native_heading_rad')
    raw_center = np.asarray(model.get('raw_center_xy', ()), dtype=float)
    fitted_center = np.asarray(model.get('fitted_center_xy', ()), dtype=float)
    if (not isinstance(link, str) or not link or not _finite_number(yaw)
            or raw_center.shape != (2,) or fitted_center.shape != (2,)
            or not np.isfinite(raw_center).all() or not np.isfinite(fitted_center).all()
            or tuple(raw_center) != tuple(observation.surface_center_xy)
            or tuple(fitted_center) != tuple(observation.center_xy)
            or model.get('length_prior_m') != length
            or model.get('width_prior_m') != width
            or model.get('base_reason') != 'PASSENGER_RECTANGLE_VISIBLE_FACE_MODEL'
            or model.get('raw_collision_solids_unchanged') is not True):
        return None
    axes = _partial_axes(observation)
    if axes is None:
        return None
    point, interval = axes
    forward = np.array((math.cos(yaw), math.sin(yaw)))
    left = np.array((-forward[1], forward[0]))
    if (not np.allclose(interval, forward, atol=1e-12, rtol=0.)
            or not np.allclose(point, left, atol=1e-12, rtol=0.)
            or observation.model_length_m != length
            or not _finite_number(observation.model_width_m)
            or observation.model_width_m <= 0.
            or not math.isclose(observation.model_width_m,
                                float(np.ptp(vertices @ left)),
                                abs_tol=_NUMERIC_M, rel_tol=0.)):
        return None
    constraints = model.get('view_constraints')
    if (not isinstance(constraints, list) or len(constraints) != 2
            or constraints[0].get('axis') != 'longitudinal'
            or constraints[0].get('kind') != 'VISIBLE_SUPPORT_INTERVAL'
            or constraints[1].get('axis') != 'lateral'
            or constraints[1].get('kind') != 'FULL_SPAN_MIDPOINT'):
        return None
    bounds = []
    for axis, constraint in zip((forward, left), constraints):
        values = vertices @ axis
        actual = np.array((float(values.min()), float(values.max())))
        reported = np.asarray(constraint.get('observed_bounds', ()), dtype=float)
        if (reported.shape != (2,) or not np.isfinite(reported).all()
                or not np.allclose(reported, actual, atol=_NUMERIC_M, rtol=0.)):
            return None
        bounds.append(actual)
    observed_span = np.asarray(model.get('observed_span_m', ()), dtype=float)
    actual_span = np.array([high - low for low, high in bounds])
    if (observed_span.shape != (2,) or not np.isfinite(observed_span).all()
            or not np.allclose(observed_span, actual_span,
                               atol=_NUMERIC_M, rtol=0.)):
        return None
    # Revalidate the observation against the detector's own raw-face
    # contract.  A caller must not be able to retain a valid model while
    # widening or moving only the fitted PartialVehicleObservation.
    interval_axis, interval_low, interval_high = observation.interval_axes[0]
    longitudinal_low, longitudinal_high = bounds[0]
    lateral_low, lateral_high = bounds[1]
    expected_interval = (longitudinal_high - length / 2,
                         longitudinal_low + length / 2)
    fitted_longitudinal = float(fitted_center @ forward)
    fitted_lateral = float(fitted_center @ left)
    if (not np.allclose(np.asarray(interval_axis, dtype=float), forward,
                        atol=1e-12, rtol=0.)
            or not math.isclose(interval_low, expected_interval[0],
                                abs_tol=_NUMERIC_M, rel_tol=0.)
            or not math.isclose(interval_high, expected_interval[1],
                                abs_tol=_NUMERIC_M, rel_tol=0.)
            or not math.isclose(fitted_lateral,
                                (lateral_low + lateral_high) / 2,
                                abs_tol=_NUMERIC_M, rel_tol=0.)
            or fitted_longitudinal < interval_low - _NUMERIC_M
            or fitted_longitudinal > interval_high + _NUMERIC_M):
        return None
    return dict(link=link, yaw=yaw, raw_center=raw_center,
                fitted_center=fitted_center, axes=(forward, left), bounds=bounds)


def _proof(first, second, first_model, second_model, length, width):
    first_shape, first_vertices = _raw_union(first)
    second_shape, second_vertices = _raw_union(second)
    if first_shape is None or second_shape is None:
        return None
    first_geometry = _model_geometry(first, first_model, first_vertices, length, width)
    second_geometry = _model_geometry(second, second_model, second_vertices, length, width)
    if first_geometry is None or second_geometry is None:
        return None
    if first_geometry['link'] != second_geometry['link']:
        return None
    heading_delta = abs(math.atan2(
        math.sin(second_geometry['yaw'] - first_geometry['yaw']),
        math.cos(second_geometry['yaw'] - first_geometry['yaw'])))
    if heading_delta > _MAX_HEADING_DELTA_RAD:
        return None
    first_axes = _partial_axes(first)
    second_axes = _partial_axes(second)
    axis_deltas = [abs(math.atan2(a[0] * b[1] - a[1] * b[0], a @ b))
                   for a, b in zip(first_axes, second_axes)]
    if any(delta > _MAX_HEADING_DELTA_RAD for delta in axis_deltas):
        return None
    raw_center_delta = float(np.linalg.norm(
        first_geometry['raw_center'] - second_geometry['raw_center']))
    fitted_center_delta = float(np.linalg.norm(
        first_geometry['fitted_center'] - second_geometry['fitted_center']))
    if (raw_center_delta > _MAX_RAW_CENTER_DELTA_M
            or fitted_center_delta > _MAX_FITTED_CENTER_DELTA_M):
        return None
    signed_heading_delta = math.atan2(
        math.sin(second_geometry['yaw'] - first_geometry['yaw']),
        math.cos(second_geometry['yaw'] - first_geometry['yaw']))
    common_yaw = first_geometry['yaw'] + signed_heading_delta / 2
    common_forward = np.array((math.cos(common_yaw), math.sin(common_yaw)))
    common_left = np.array((-common_forward[1], common_forward[0]))
    common_axes = (common_forward, common_left)
    first_bounds = [np.array((float((first_vertices @ axis).min()),
                              float((first_vertices @ axis).max())))
                    for axis in common_axes]
    second_bounds = [np.array((float((second_vertices @ axis).min()),
                               float((second_vertices @ axis).max())))
                     for axis in common_axes]
    bound_deltas = [float(np.max(np.abs(a - b)))
                    for a, b in zip(first_bounds, second_bounds)]
    if max(bound_deltas) > _MAX_NATIVE_BOUND_DELTA_M:
        return None
    first_contains = all(a[0] <= b[0] + _NUMERIC_M
                         and a[1] >= b[1] - _NUMERIC_M
                         for a, b in zip(first_bounds, second_bounds))
    second_contains = all(b[0] <= a[0] + _NUMERIC_M
                          and b[1] >= a[1] - _NUMERIC_M
                          for a, b in zip(first_bounds, second_bounds))
    if not (first_contains or second_contains):
        return None
    intersection_area = float(first_shape.intersection(second_shape).area)
    if intersection_area <= 0.:
        return None
    smaller_overlap = intersection_area / min(first_shape.area, second_shape.area)
    union_overlap = intersection_area / first_shape.union(second_shape).area
    hausdorff = float(first_shape.hausdorff_distance(second_shape))
    if (smaller_overlap < _MIN_SMALLER_OVERLAP_RATIO
            or union_overlap < _MIN_UNION_OVERLAP_RATIO
            or hausdorff > _MAX_HAUSDORFF_M):
        return None
    axes = common_axes
    first_spans = np.array([np.ptp(first_vertices @ axis) for axis in axes])
    second_spans = np.array([np.ptp(second_vertices @ axis) for axis in axes])
    combined_vertices = np.concatenate((first_vertices, second_vertices))
    combined_spans = np.array([np.ptp(combined_vertices @ axis) for axis in axes])
    larger_spans = np.maximum(first_spans, second_spans)
    if (np.any(combined_spans > larger_spans + _NUMERIC_M)
            or combined_spans[0] > length + _MAX_DUPLICATE_RAW_LENGTH_OVER_PRIOR_M
            or combined_spans[1] > width + _MAX_DUPLICATE_RAW_WIDTH_OVER_PRIOR_M):
        return None
    return dict(
        kind=BASIS,
        native_link=first_geometry['link'],
        native_heading_delta_rad=heading_delta,
        maximum_native_heading_delta_rad=_MAX_HEADING_DELTA_RAD,
        point_and_interval_axis_deltas_rad=axis_deltas,
        common_native_heading_rad=common_yaw,
        common_native_projection_used_for_pair_bounds_and_spans=True,
        raw_center_delta_m=raw_center_delta,
        maximum_raw_center_delta_m=_MAX_RAW_CENTER_DELTA_M,
        fitted_center_delta_m=fitted_center_delta,
        maximum_fitted_center_delta_m=_MAX_FITTED_CENTER_DELTA_M,
        native_bound_maximum_deltas_m=bound_deltas,
        maximum_native_bound_delta_m=_MAX_NATIVE_BOUND_DELTA_M,
        one_native_envelope_contains_the_other=True,
        raw_intersection_area_m2=intersection_area,
        smaller_raw_overlap_ratio=smaller_overlap,
        minimum_smaller_raw_overlap_ratio=_MIN_SMALLER_OVERLAP_RATIO,
        union_raw_overlap_ratio=union_overlap,
        minimum_union_raw_overlap_ratio=_MIN_UNION_OVERLAP_RATIO,
        raw_hausdorff_distance_m=hausdorff,
        maximum_raw_hausdorff_distance_m=_MAX_HAUSDORFF_M,
        first_native_spans_m=first_spans.tolist(),
        second_native_spans_m=second_spans.tolist(),
        combined_native_spans_m=combined_spans.tolist(),
        combined_envelope_expansion_m=(combined_spans - larger_spans).tolist(),
        maximum_duplicate_raw_length_span_m=(
            length + _MAX_DUPLICATE_RAW_LENGTH_OVER_PRIOR_M),
        maximum_duplicate_raw_width_span_m=(
            width + _MAX_DUPLICATE_RAW_WIDTH_OVER_PRIOR_M),
        ordinary_joint_surface_width_allowance_unchanged_m=width + .60,
        secondary_fitted_center_excluded_from_kf=True,
        measurement_updates=1,
        all_raw_collision_parts_preserved=True)


def _minimum_rotated_spans(shape):
    rectangle = shape.minimum_rotated_rectangle
    if rectangle.is_empty or rectangle.geom_type != 'Polygon':
        return None
    points = list(rectangle.exterior.coords)[:4]
    if len(points) != 4:
        return None
    sides = [float(np.linalg.norm(np.asarray(points[(index + 1) % 4])
                                  - np.asarray(points[index])))
             for index in range(4)]
    if not all(math.isfinite(value) and value > 0. for value in sides):
        return None
    return min(sides), max(sides)


def _curved_cross_sensor_geometry_proof(first, second, first_model,
        second_model, first_sidecar, second_sidecar, stamp, length, width):
    """Prove one body when local map headings differ along a curved link.

    Unlike the ordinary common-heading proof, this fallback never widens a
    native-axis envelope.  It requires exact independent main/roof component
    provenance and caps the orientation-free raw union by the unchanged
    passenger prior.  Temporal ownership is proved separately before use.
    """
    first_shape, first_vertices = _raw_union(first)
    second_shape, second_vertices = _raw_union(second)
    if first_shape is None or second_shape is None:
        return None
    first_geometry = _model_geometry(
        first, first_model, first_vertices, length, width)
    second_geometry = _model_geometry(
        second, second_model, second_vertices, length, width)
    if (first_geometry is None or second_geometry is None
            or first_geometry['link'] != second_geometry['link']):
        return None
    signed_heading_delta = math.atan2(
        math.sin(second_geometry['yaw'] - first_geometry['yaw']),
        math.cos(second_geometry['yaw'] - first_geometry['yaw']))
    heading_delta = abs(signed_heading_delta)
    first_axes = _partial_axes(first)
    second_axes = _partial_axes(second)
    axis_deltas = [abs(math.atan2(a[0] * b[1] - a[1] * b[0], a @ b))
                   for a, b in zip(first_axes, second_axes)]
    raw_center_delta = float(np.linalg.norm(
        first_geometry['raw_center'] - second_geometry['raw_center']))
    fitted_center_delta = float(np.linalg.norm(
        first_geometry['fitted_center'] - second_geometry['fitted_center']))
    if (heading_delta > _CURVED_MAX_HEADING_DELTA_RAD
            or any(delta > _CURVED_MAX_HEADING_DELTA_RAD
                   for delta in axis_deltas)
            or raw_center_delta > _CURVED_MAX_RAW_CENTER_DELTA_M
            or fitted_center_delta > _CURVED_MAX_FITTED_CENTER_DELTA_M):
        return None
    intersection_area = float(first_shape.intersection(second_shape).area)
    if not math.isfinite(intersection_area) or intersection_area <= 0.:
        return None
    union_shape = first_shape.union(second_shape)
    smaller_overlap = intersection_area / min(first_shape.area,
                                               second_shape.area)
    union_overlap = intersection_area / union_shape.area
    hausdorff = float(first_shape.hausdorff_distance(second_shape))
    body_spans = _minimum_rotated_spans(union_shape)
    if (smaller_overlap < _CURVED_MIN_SMALLER_OVERLAP_RATIO
            or union_overlap < _CURVED_MIN_UNION_OVERLAP_RATIO
            or hausdorff > _CURVED_MAX_HAUSDORFF_M
            or body_spans is None
            or body_spans[0] > width + _NUMERIC_M
            or body_spans[1] > length + _NUMERIC_M):
        return None
    provenance = hold_only_cross_sensor_pair(
        first, second, first_sidecar, second_sidecar, stamp)
    if provenance is None:
        return None
    provenance = dict(provenance)
    provenance.update(
        physical_pair_basis=CURVED_CROSS_SENSOR_BASIS,
        reused_hold_validator_only_for_exact_component_integrity=True,
        hold_only_pair_normalization=False)
    first_spans = _minimum_rotated_spans(first_shape)
    second_spans = _minimum_rotated_spans(second_shape)
    return dict(
        kind=CURVED_CROSS_SENSOR_BASIS,
        native_link=first_geometry['link'],
        native_heading_delta_rad=heading_delta,
        maximum_native_heading_delta_rad=_CURVED_MAX_HEADING_DELTA_RAD,
        point_and_interval_axis_deltas_rad=axis_deltas,
        raw_center_delta_m=raw_center_delta,
        maximum_raw_center_delta_m=_CURVED_MAX_RAW_CENTER_DELTA_M,
        fitted_center_delta_m=fitted_center_delta,
        maximum_fitted_center_delta_m=_CURVED_MAX_FITTED_CENTER_DELTA_M,
        raw_intersection_area_m2=intersection_area,
        smaller_raw_overlap_ratio=smaller_overlap,
        minimum_smaller_raw_overlap_ratio=
            _CURVED_MIN_SMALLER_OVERLAP_RATIO,
        union_raw_overlap_ratio=union_overlap,
        minimum_union_raw_overlap_ratio=_CURVED_MIN_UNION_OVERLAP_RATIO,
        raw_hausdorff_distance_m=hausdorff,
        maximum_raw_hausdorff_distance_m=_CURVED_MAX_HAUSDORFF_M,
        raw_union_minimum_rotated_spans_m=list(body_spans),
        maximum_raw_union_minimum_rotated_spans_m=[width, length],
        first_orientation_free_spans_m=list(first_spans),
        second_orientation_free_spans_m=list(second_spans),
        combined_native_spans_m=[body_spans[1], body_spans[0]],
        combined_envelope_expansion_m=[0., 0.],
        orientation_free_physical_body_cap_is_geometric_permission=True,
        exact_cross_sensor_provenance=provenance,
        identity_ambiguous_stop_required=False,
        secondary_fitted_center_excluded_from_kf=True,
        measurement_updates=1,
        all_raw_collision_parts_preserved=True)


def _curved_temporal_owner_proof(first, second, tracks, stamp,
                                 filter_model, gate):
    """Require both raw surfaces to renew the same predicted prior body."""
    identifier = gate.get('unique_mature_moving_owner')
    track = tracks.get(identifier)
    if (track is None or track.observed_ns != filter_model.source_ns
            or not 0 < stamp - track.observed_ns <= 600_000_000):
        return None
    prior_shape, _ = _raw_union(track.observation)
    first_shape, _ = _raw_union(first)
    second_shape, _ = _raw_union(second)
    if prior_shape is None or first_shape is None or second_shape is None:
        return None
    prior_spans = _minimum_rotated_spans(prior_shape)
    if prior_spans is None:
        return None
    try:
        predicted_state, _, conditioned = filter_model.predict_track(
            track, stamp)
    except (TypeError, ValueError, np.linalg.LinAlgError):
        return None
    if conditioned is not True:
        return None
    shift = np.asarray(predicted_state[:2]) - np.asarray(track.state[:2])
    predicted_prior = translate(
        prior_shape, xoff=float(shift[0]), yoff=float(shift[1]))
    temporal = []
    for shape in (first_shape, second_shape):
        intersection = float(predicted_prior.intersection(shape).area)
        if not math.isfinite(intersection) or intersection <= 0.:
            return None
        ratio = intersection / min(predicted_prior.area, shape.area)
        if ratio < _CURVED_MIN_TEMPORAL_SMALLER_OVERLAP_RATIO:
            return None
        temporal.append(dict(
            intersection_area_m2=intersection,
            smaller_overlap_ratio=ratio,
            union_overlap_ratio=(
                intersection / predicted_prior.union(shape).area),
            hausdorff_distance_m=float(
                predicted_prior.hausdorff_distance(shape))))
    return dict(
        temporal_prior_owner=identifier,
        temporal_prior_source_ns=track.observed_ns,
        temporal_prior_age_s=(stamp - track.observed_ns) / 1e9,
        temporal_prior_prediction_shift_xy_m=shift.tolist(),
        temporal_prior_orientation_free_spans_m=list(prior_spans),
        temporal_overlap=temporal,
        minimum_temporal_smaller_overlap_ratio=
            _CURVED_MIN_TEMPORAL_SMALLER_OVERLAP_RATIO,
        both_cross_sensor_surfaces_renew_same_predicted_prior=True)


def _complementary_cross_sensor_geometry_proof(first, second, first_model,
        second_model, first_sidecar, second_sidecar, stamp, length, width):
    """Prove two disjoint visible pieces still fit exactly one physical body.

    During a close pass the main and roof-front views can expose opposite
    ends of the same vehicle with no raw polygon overlap. Pairwise overlap
    cannot prove identity in that view. This fallback therefore grants
    nothing from proximity: the exact cross-sensor components, their complete
    orientation-free union and the unchanged passenger-body cap must all pass.
    Temporal containment in one mature predicted owner is checked separately.
    """
    first_shape, first_vertices = _raw_union(first)
    second_shape, second_vertices = _raw_union(second)
    if first_shape is None or second_shape is None:
        return None
    first_geometry = _model_geometry(
        first, first_model, first_vertices, length, width)
    second_geometry = _model_geometry(
        second, second_model, second_vertices, length, width)
    if (first_geometry is None or second_geometry is None
            or first_geometry['link'] != second_geometry['link']):
        return None
    signed_heading_delta = math.atan2(
        math.sin(second_geometry['yaw'] - first_geometry['yaw']),
        math.cos(second_geometry['yaw'] - first_geometry['yaw']))
    heading_delta = abs(signed_heading_delta)
    first_axes = _partial_axes(first)
    second_axes = _partial_axes(second)
    axis_deltas = [abs(math.atan2(a[0] * b[1] - a[1] * b[0], a @ b))
                   for a, b in zip(first_axes, second_axes)]
    if (heading_delta > _CURVED_MAX_HEADING_DELTA_RAD
            or any(delta > _CURVED_MAX_HEADING_DELTA_RAD
                   for delta in axis_deltas)):
        return None
    union_shape = first_shape.union(second_shape)
    if union_shape.is_empty or not union_shape.is_valid:
        return None
    body_spans = _minimum_rotated_spans(union_shape)
    if (body_spans is None or body_spans[0] > width + _NUMERIC_M
            or body_spans[1] > length + _NUMERIC_M):
        return None
    provenance = hold_only_cross_sensor_pair(
        first, second, first_sidecar, second_sidecar, stamp)
    if provenance is None:
        return None
    provenance = dict(provenance)
    provenance.update(
        physical_pair_basis=COMPLEMENTARY_CROSS_SENSOR_BASIS,
        reused_hold_validator_only_for_exact_component_integrity=True,
        hold_only_pair_normalization=False)
    intersection_area = float(first_shape.intersection(second_shape).area)
    if not math.isfinite(intersection_area) or intersection_area < 0.:
        return None
    first_spans = _minimum_rotated_spans(first_shape)
    second_spans = _minimum_rotated_spans(second_shape)
    if first_spans is None or second_spans is None:
        return None
    return dict(
        kind=COMPLEMENTARY_CROSS_SENSOR_BASIS,
        native_link=first_geometry['link'],
        native_heading_delta_rad=heading_delta,
        maximum_native_heading_delta_rad=_CURVED_MAX_HEADING_DELTA_RAD,
        point_and_interval_axis_deltas_rad=axis_deltas,
        raw_intersection_area_m2=intersection_area,
        raw_union_area_m2=float(union_shape.area),
        raw_union_minimum_rotated_spans_m=list(body_spans),
        maximum_raw_union_minimum_rotated_spans_m=[width, length],
        first_orientation_free_spans_m=list(first_spans),
        second_orientation_free_spans_m=list(second_spans),
        combined_native_spans_m=[body_spans[1], body_spans[0]],
        combined_envelope_expansion_m=[0., 0.],
        orientation_free_physical_body_cap_is_geometric_permission=True,
        pairwise_overlap_is_not_required_or_used_as_identity_permission=True,
        exact_cross_sensor_provenance=provenance,
        identity_ambiguous_stop_required=False,
        secondary_fitted_center_excluded_from_kf=True,
        measurement_updates=1,
        all_raw_collision_parts_preserved=True)


def _complementary_temporal_owner_proof(first, second, tracks, stamp,
        filter_model, gate, length, width):
    """Require every current piece to remain inside one predicted raw body."""
    identifier = gate.get('unique_mature_moving_owner')
    track = tracks.get(identifier)
    if (track is None or track.observed_ns != filter_model.source_ns
            or not 0 < stamp - track.observed_ns <= 600_000_000):
        return None
    prior_shape, _ = _raw_union(track.observation)
    first_shape, _ = _raw_union(first)
    second_shape, _ = _raw_union(second)
    if prior_shape is None or first_shape is None or second_shape is None:
        return None
    prior_spans = _minimum_rotated_spans(prior_shape)
    if (prior_spans is None or prior_spans[0] > width + _NUMERIC_M
            or prior_spans[1] > length + _NUMERIC_M):
        return None
    try:
        predicted_state, _, conditioned = filter_model.predict_track(
            track, stamp)
    except (TypeError, ValueError, np.linalg.LinAlgError):
        return None
    if conditioned is not True:
        return None
    shift = np.asarray(predicted_state[:2]) - np.asarray(track.state[:2])
    predicted_prior = translate(
        prior_shape, xoff=float(shift[0]), yoff=float(shift[1]))
    current_union = first_shape.union(second_shape)
    if current_union.is_empty or not current_union.is_valid:
        return None
    temporal = []
    for shape in (first_shape, second_shape):
        intersection = float(predicted_prior.intersection(shape).area)
        if (not math.isfinite(intersection) or intersection <= 0.
                or not math.isfinite(shape.area) or shape.area <= 0.):
            return None
        coverage = intersection / shape.area
        if coverage < _COMPLEMENTARY_MIN_CURRENT_COVERAGE_RATIO:
            return None
        temporal.append(dict(
            intersection_area_m2=intersection,
            current_surface_coverage_ratio=coverage,
            union_overlap_ratio=(
                intersection / predicted_prior.union(shape).area),
            hausdorff_distance_m=float(
                predicted_prior.hausdorff_distance(shape))))
    union_intersection = float(predicted_prior.intersection(current_union).area)
    union_coverage = union_intersection / current_union.area
    if (not math.isfinite(union_coverage)
            or union_coverage < _COMPLEMENTARY_MIN_CURRENT_COVERAGE_RATIO):
        return None
    return dict(
        temporal_prior_owner=identifier,
        temporal_prior_source_ns=track.observed_ns,
        temporal_prior_age_s=(stamp - track.observed_ns) / 1e9,
        temporal_prior_prediction_shift_xy_m=shift.tolist(),
        temporal_prior_orientation_free_spans_m=list(prior_spans),
        temporal_prior_within_unchanged_physical_body_cap=True,
        temporal_current_surface_coverage=temporal,
        current_union_temporal_intersection_area_m2=union_intersection,
        current_union_temporal_coverage_ratio=union_coverage,
        minimum_current_surface_and_union_coverage_ratio=
            _COMPLEMENTARY_MIN_CURRENT_COVERAGE_RATIO,
        both_cross_sensor_surfaces_contained_by_same_predicted_prior=True)


def _hold_only_geometry_proof(first, second, first_model, second_model,
                              first_sidecar, second_sidecar, stamp,
                              length, width, previous_state):
    """Normalize one physical raw body only while a same-source STOP is held."""
    first_shape, first_vertices = _raw_union(first)
    second_shape, second_vertices = _raw_union(second)
    if first_shape is None or second_shape is None:
        return None
    first_geometry = _model_geometry(first, first_model, first_vertices,
                                     length, width)
    second_geometry = _model_geometry(second, second_model, second_vertices,
                                      length, width)
    if (first_geometry is None or second_geometry is None
            or first_geometry['link'] != second_geometry['link']):
        return None
    signed_heading_delta = math.atan2(
        math.sin(second_geometry['yaw'] - first_geometry['yaw']),
        math.cos(second_geometry['yaw'] - first_geometry['yaw']))
    heading_delta = abs(signed_heading_delta)
    if heading_delta > _MAX_HEADING_DELTA_RAD:
        return None
    first_axes = _partial_axes(first)
    second_axes = _partial_axes(second)
    axis_deltas = [abs(math.atan2(a[0] * b[1] - a[1] * b[0], a @ b))
                   for a, b in zip(first_axes, second_axes)]
    if any(delta > _MAX_HEADING_DELTA_RAD for delta in axis_deltas):
        return None
    intersection_area = float(first_shape.intersection(second_shape).area)
    if not math.isfinite(intersection_area) or intersection_area <= 0.:
        return None
    union_shape = first_shape.union(second_shape)
    body_spans = _minimum_rotated_spans(union_shape)
    if (body_spans is None or body_spans[0] > width + _NUMERIC_M
            or body_spans[1] > length + _NUMERIC_M):
        return None
    provenance = hold_only_cross_sensor_pair(
        first, second, first_sidecar, second_sidecar, stamp, previous_state)
    if provenance is None:
        return None
    common_yaw = first_geometry['yaw'] + signed_heading_delta / 2
    common_axes = (
        np.array((math.cos(common_yaw), math.sin(common_yaw))),
        np.array((-math.sin(common_yaw), math.cos(common_yaw))))
    first_spans = np.array([np.ptp(first_vertices @ axis)
                            for axis in common_axes])
    second_spans = np.array([np.ptp(second_vertices @ axis)
                             for axis in common_axes])
    combined_vertices = np.concatenate((first_vertices, second_vertices))
    combined_spans = np.array([np.ptp(combined_vertices @ axis)
                               for axis in common_axes])
    smaller_overlap = intersection_area / min(first_shape.area,
                                               second_shape.area)
    union_overlap = intersection_area / union_shape.area
    return dict(
        kind=HOLD_ONLY_KIND,
        ambiguity_basis=HOLD_ONLY_BASIS,
        source_ns=stamp,
        identity_ambiguous_stop_required=True,
        identity_ambiguity_is_not_motion_permission=True,
        hold_only_pair_normalization=True,
        identity_not_resolved=True,
        motion_permission=False,
        native_link=first_geometry['link'],
        native_heading_delta_rad=heading_delta,
        maximum_native_heading_delta_rad=_MAX_HEADING_DELTA_RAD,
        point_and_interval_axis_deltas_rad=axis_deltas,
        common_native_heading_rad=common_yaw,
        common_native_projection_used_for_model_nonshrink_only=True,
        raw_intersection_area_m2=intersection_area,
        positive_raw_overlap_required=True,
        smaller_raw_overlap_ratio=smaller_overlap,
        union_raw_overlap_ratio=union_overlap,
        raw_hausdorff_distance_m=float(
            first_shape.hausdorff_distance(second_shape)),
        raw_union_minimum_rotated_spans_m=list(body_spans),
        maximum_raw_union_minimum_rotated_spans_m=[width, length],
        orientation_free_physical_body_cap_is_only_geometric_permission=True,
        first_native_spans_m=first_spans.tolist(),
        second_native_spans_m=second_spans.tolist(),
        combined_native_spans_m=combined_spans.tolist(),
        exact_cross_sensor_provenance=provenance,
        secondary_fitted_center_excluded_from_kf=True,
        measurement_updates=1,
        all_raw_collision_parts_preserved=True)


def _turning_geometry_proof(first, second, first_model, second_model,
                            first_sidecar, second_sidecar, stamp,
                            length, width):
    first_shape, first_vertices = _raw_union(first)
    second_shape, second_vertices = _raw_union(second)
    if first_shape is None or second_shape is None:
        return None
    first_geometry = _model_geometry(first, first_model, first_vertices,
                                     length, width)
    second_geometry = _model_geometry(second, second_model, second_vertices,
                                      length, width)
    if (first_geometry is None or second_geometry is None
            or first_geometry['link'] != second_geometry['link']):
        return None
    signed_heading_delta = math.atan2(
        math.sin(second_geometry['yaw'] - first_geometry['yaw']),
        math.cos(second_geometry['yaw'] - first_geometry['yaw']))
    heading_delta = abs(signed_heading_delta)
    if heading_delta > _MAX_HEADING_DELTA_RAD:
        return None
    first_axes = _partial_axes(first)
    second_axes = _partial_axes(second)
    axis_deltas = [abs(math.atan2(a[0] * b[1] - a[1] * b[0], a @ b))
                   for a, b in zip(first_axes, second_axes)]
    if any(delta > _MAX_HEADING_DELTA_RAD for delta in axis_deltas):
        return None
    raw_center_delta = float(np.linalg.norm(
        first_geometry['raw_center'] - second_geometry['raw_center']))
    fitted_center_delta = float(np.linalg.norm(
        first_geometry['fitted_center'] - second_geometry['fitted_center']))
    if (raw_center_delta > _TURNING_MAX_RAW_CENTER_DELTA_M
            or fitted_center_delta > _TURNING_MAX_FITTED_CENTER_DELTA_M):
        return None
    common_yaw = first_geometry['yaw'] + signed_heading_delta / 2
    common_axes = (
        np.array((math.cos(common_yaw), math.sin(common_yaw))),
        np.array((-math.sin(common_yaw), math.cos(common_yaw))))
    first_bounds = [np.array((float((first_vertices @ axis).min()),
                              float((first_vertices @ axis).max())))
                    for axis in common_axes]
    second_bounds = [np.array((float((second_vertices @ axis).min()),
                               float((second_vertices @ axis).max())))
                     for axis in common_axes]
    bound_deltas = [float(np.max(np.abs(a - b)))
                    for a, b in zip(first_bounds, second_bounds)]
    if max(bound_deltas) > _TURNING_MAX_NATIVE_BOUND_DELTA_M:
        return None
    intersection_area = float(first_shape.intersection(second_shape).area)
    if intersection_area <= 0.:
        return None
    smaller_overlap = intersection_area / min(first_shape.area, second_shape.area)
    if smaller_overlap < _TURNING_MIN_SMALLER_OVERLAP_RATIO:
        return None
    union_shape = first_shape.union(second_shape)
    union_overlap = intersection_area / union_shape.area
    hausdorff = float(first_shape.hausdorff_distance(second_shape))
    body_spans = _minimum_rotated_spans(union_shape)
    if (body_spans is None or body_spans[0] > width + _NUMERIC_M
            or body_spans[1] > length + _NUMERIC_M):
        return None
    first_spans = np.array([np.ptp(first_vertices @ axis)
                            for axis in common_axes])
    second_spans = np.array([np.ptp(second_vertices @ axis)
                             for axis in common_axes])
    combined_vertices = np.concatenate((first_vertices, second_vertices))
    combined_spans = np.array([np.ptp(combined_vertices @ axis)
                               for axis in common_axes])
    expansion = combined_spans - np.maximum(first_spans, second_spans)
    if np.any(expansion > _TURNING_MAX_ENVELOPE_EXPANSION_M):
        return None
    provenance = unconditioned_cross_sensor_pair(
        first, second, first_sidecar, second_sidecar, stamp)
    if provenance is None:
        return None
    return dict(
        kind=TURNING_BASIS,
        ambiguity_basis=AMBIGUITY_BASIS,
        source_ns=stamp,
        identity_ambiguous_stop_required=True,
        identity_ambiguity_is_not_motion_permission=True,
        native_link=first_geometry['link'],
        native_heading_delta_rad=heading_delta,
        maximum_native_heading_delta_rad=_MAX_HEADING_DELTA_RAD,
        point_and_interval_axis_deltas_rad=axis_deltas,
        common_native_heading_rad=common_yaw,
        common_native_projection_used_for_pair_bounds_and_spans=True,
        raw_center_delta_m=raw_center_delta,
        maximum_raw_center_delta_m=_TURNING_MAX_RAW_CENTER_DELTA_M,
        fitted_center_delta_m=fitted_center_delta,
        maximum_fitted_center_delta_m=_TURNING_MAX_FITTED_CENTER_DELTA_M,
        native_bound_maximum_deltas_m=bound_deltas,
        maximum_native_bound_delta_m=_TURNING_MAX_NATIVE_BOUND_DELTA_M,
        raw_intersection_area_m2=intersection_area,
        smaller_raw_overlap_ratio=smaller_overlap,
        minimum_smaller_raw_overlap_ratio=
            _TURNING_MIN_SMALLER_OVERLAP_RATIO,
        union_raw_overlap_ratio=union_overlap,
        union_overlap_is_diagnostic_not_permission=True,
        raw_hausdorff_distance_m=hausdorff,
        hausdorff_is_diagnostic_not_permission=True,
        raw_union_minimum_rotated_spans_m=list(body_spans),
        maximum_raw_union_minimum_rotated_spans_m=[width, length],
        first_native_spans_m=first_spans.tolist(),
        second_native_spans_m=second_spans.tolist(),
        combined_native_spans_m=combined_spans.tolist(),
        combined_envelope_expansion_m=expansion.tolist(),
        maximum_combined_envelope_expansion_m=
            _TURNING_MAX_ENVELOPE_EXPANSION_M,
        exact_cross_sensor_provenance=provenance,
        secondary_fitted_center_excluded_from_kf=True,
        measurement_updates=1,
        all_raw_collision_parts_preserved=True)


def _production_association_audit(observations, pair_indices, tracks, stamp,
                                  filter_model):
    """Dry-run the exact pre-update association gates without mutation.

    Owner eligibility is deliberately *not* applied here.  Production puts
    every track surviving ``max_missed_ns`` into the Hungarian matrix,
    including immature, STATIC/UNKNOWN and currently unconditioned tracks.
    Any such row gating either duplicate column is an identity competitor.
    """
    from .road_kinematics import measurement
    if (not isinstance(observations, (list, tuple))
            or len(pair_indices) != 2
            or pair_indices[0] == pair_indices[1]
            or any(type(index) is not int or not 0 <= index < len(observations)
                   for index in pair_indices)
            or type(getattr(filter_model, 'max_missed_ns', None)) is not int
            or filter_model.max_missed_ns <= 0):
        return None
    gated = [[] for _ in observations]
    details = {}
    predictions = {}
    surviving = []
    for identifier, track in tracks.items():
        if (type(identifier) is not int or track.identifier != identifier
                or type(getattr(track, 'observed_ns', None)) is not int):
            return None
        age_ns = stamp - track.observed_ns
        if age_ns < 0:
            return None
        if age_ns > filter_model.max_missed_ns:
            continue
        surviving.append(identifier)
        try:
            state, covariance, conditioned = filter_model.predict_track(
                track, stamp)
        except (TypeError, ValueError, np.linalg.LinAlgError):
            return None
        state = np.asarray(state, dtype=float)
        covariance = np.asarray(covariance, dtype=float)
        if (state.shape != (4,) or covariance.shape != (4, 4)
                or not np.isfinite(state).all()
                or not np.isfinite(covariance).all()):
            return None
        predictions[identifier] = (state, covariance, bool(conditioned))
        rows = []
        for index, observation in enumerate(observations):
            try:
                H, z = measurement(observation, state)
                H = np.asarray(H, dtype=float)
                z = np.asarray(z, dtype=float)
            except (TypeError, ValueError):
                return None
            if (H.shape != (len(z), 4) or not np.isfinite(H).all()
                    or not np.isfinite(z).all()):
                return None
            if len(z):
                association_limit = 6.635 if len(z) == 1 else 9.21
                innovation = (H @ covariance @ H.T
                              + np.eye(len(z)) * filter_model.measurement_var)
                residual = z - H @ state
                try:
                    association_cost = float(
                        residual @ np.linalg.inv(innovation) @ residual)
                except np.linalg.LinAlgError:
                    return None
            else:
                # This is the exact zero-dimensional production fallback.
                center = np.asarray(observation.center_xy, dtype=float)
                if center.shape != (2,) or not np.isfinite(center).all():
                    return None
                association_limit = 1e9
                association_cost = float(np.linalg.norm(center - state[:2]) * .01)
            if not math.isfinite(association_cost):
                return None
            # Production skips the sentinel itself (``cost >= 1e9``), while
            # its statistical gates include their finite boundary.
            passed = (association_cost < association_limit if len(z) == 0
                      else association_cost <= association_limit)
            if passed:
                gated[index].append(identifier)
            rows.append(dict(
                association_cost=association_cost,
                association_limit=association_limit,
                association_dimensions=len(z),
                passed=passed))
        details[identifier] = rows
    first_index, second_index = pair_indices
    if (len(gated[first_index]) != 1
            or gated[first_index] != gated[second_index]):
        return None
    identifier = gated[first_index][0]
    # The selected owner row must not be pulled to another observation.  With
    # this and the unique pair columns, the production Hungarian assignment
    # chooses exactly the lower-cost member of the pair.
    if any(identifier in candidates for index, candidates in enumerate(gated)
           if index not in pair_indices):
        return None
    return dict(
        identifier=identifier,
        rows=[details[identifier][first_index],
              details[identifier][second_index]],
        prediction=predictions[identifier],
        surviving_track_count=len(surviving),
        pair_column_candidates=[gated[first_index], gated[second_index]],
        owner_row_external_candidates=0)


def _additional_point_gate_rows(first, second, state, covariance,
                                filter_model):
    """Apply the point-update gate as an extra safety check, not Hungarian."""
    from .road_kinematics import point_measurement
    rows = []
    for observation in (first, second):
        try:
            point_H, point_z = point_measurement(observation, state)
            point_H = np.asarray(point_H, dtype=float)
            point_z = np.asarray(point_z, dtype=float)
        except (TypeError, ValueError):
            return None
        if (point_H.shape != (1, 4) or point_z.shape != (1,)
                or not np.isfinite(point_H).all()
                or not np.isfinite(point_z).all()):
            return None
        innovation = (point_H @ covariance @ point_H.T
                      + np.eye(1) * filter_model.measurement_var)
        residual = point_z - point_H @ state
        try:
            cost = float(residual @ np.linalg.inv(innovation) @ residual)
        except np.linalg.LinAlgError:
            return None
        if not math.isfinite(cost) or cost > 6.635:
            return None
        rows.append(dict(point_cost=cost, point_limit=6.635,
                         point_dimensions=1))
    return rows


def _original_gate_proof(first, second, observations, pair_indices, tracks,
                         stamp, process_modes, filter_source_ns, filter_model):
    """Require one eligible owner and an unambiguous production assignment."""
    if (type(stamp) is not int or stamp <= 0
            or type(filter_source_ns) is not int or filter_source_ns <= 0
            or filter_source_ns >= stamp
            or getattr(filter_model, 'source_ns', None) != filter_source_ns
            or getattr(filter_model, 'tracks', None) is not tracks):
        return None
    audit = _production_association_audit(
        observations, pair_indices, tracks, stamp, filter_model)
    if audit is None:
        return None
    identifier = audit['identifier']
    track = tracks[identifier]
    state, covariance, conditioned = audit['prediction']
    point_rows = _additional_point_gate_rows(
        first, second, state, covariance, filter_model)
    if (not 0 <= stamp - track.observed_ns <= 600_000_000
            or track.frames < 5 or track.motion != 'MOVING'
            or process_modes.get(identifier) is not True
            or conditioned is not True or point_rows is None):
        return None
    rows = audit['rows']
    return dict(
        unique_mature_moving_owner=identifier,
        owner_freshness_s=(stamp - track.observed_ns) / 1e9,
        owner_frames=track.frames,
        owner_motion=track.motion,
        previous_and_current_process_conditioned=True,
        original_association_gate_costs=[row['association_cost'] for row in rows],
        original_association_gate_limits=[row['association_limit'] for row in rows],
        original_association_gate_dimensions=[row['association_dimensions'] for row in rows],
        original_point_gate_costs=[row['point_cost'] for row in point_rows],
        original_point_gate_limits=[row['point_limit'] for row in point_rows],
        original_point_gate_dimensions=[row['point_dimensions'] for row in point_rows],
        original_point_gate_is_additional_not_hungarian=True,
        original_kf_gates_passed=True,
        all_surviving_tracks_association_audited=True,
        surviving_track_count=audit['surviving_track_count'],
        pair_columns_have_one_identical_candidate=True,
        owner_row_has_no_pair_external_gate=True,
        other_surviving_association_gate_candidates=0,
        other_mature_association_gate_candidates=0)


def _hold_only_gate_proof(first, second, observations, pair_indices, tracks,
                          stamp, process_modes, filter_source_ns, filter_model,
                          previous_state):
    """Prove representation equivalence without granting any motion mode."""
    if (type(stamp) is not int or stamp <= 0
            or type(filter_source_ns) is not int or filter_source_ns <= 0
            or not 0 < stamp - filter_source_ns <= 150_000_000
            or getattr(filter_model, 'source_ns', None) != filter_source_ns
            or getattr(filter_model, 'tracks', None) is not tracks):
        return None
    audit = _production_association_audit(
        observations, pair_indices, tracks, stamp, filter_model)
    if audit is None:
        return None
    identifier = audit['identifier']
    track = tracks[identifier]
    state, covariance, conditioned = audit['prediction']
    point_rows = _additional_point_gate_rows(
        first, second, state, covariance, filter_model)
    previous_mode = process_modes.get(identifier)
    if (not 0 <= stamp - track.observed_ns <= 600_000_000
            or track.observed_ns != filter_source_ns
            or track.frames < 5 or track.motion != 'MOVING'
            or type(previous_mode) is not bool
            or point_rows is None):
        return None
    if previous_state is not None:
        if (previous_state.get('previous_source_ns') != filter_source_ns
                or previous_state.get('owner_identifier') != identifier):
            return None
    elif previous_mode is not True or conditioned is not True:
        # A new normalization may start only from the already trusted road-
        # conditioned owner.  Later HOLD-only sources may remain
        # unconditioned, but can never use that as motion permission.
        return None
    rows = audit['rows']
    return dict(
        unique_mature_moving_owner=identifier,
        owner_freshness_s=(stamp - track.observed_ns) / 1e9,
        owner_frames=track.frames,
        owner_motion=track.motion,
        previous_process_conditioned=previous_mode,
        current_prediction_conditioned=bool(conditioned),
        road_conditioning_not_promoted_or_used_as_motion_permission=True,
        current_prediction_state=state.tolist(),
        current_prediction_covariance=covariance.tolist(),
        current_prediction_covariance_used_without_modification=True,
        original_association_gate_costs=[row['association_cost'] for row in rows],
        original_association_gate_limits=[row['association_limit'] for row in rows],
        original_association_gate_dimensions=[row['association_dimensions'] for row in rows],
        original_point_gate_costs=[row['point_cost'] for row in point_rows],
        original_point_gate_limits=[row['point_limit'] for row in point_rows],
        original_point_gate_dimensions=[row['point_dimensions'] for row in point_rows],
        original_point_gate_is_additional_not_hungarian=True,
        original_kf_gates_passed=True,
        all_surviving_tracks_association_audited=True,
        surviving_track_count=audit['surviving_track_count'],
        pair_columns_have_one_identical_candidate=True,
        owner_row_has_no_pair_external_gate=True,
        full_production_hungarian_global_equivalence_proven=True,
        other_surviving_association_gate_candidates=0,
        other_mature_association_gate_candidates=0)


def _unconditioned_turning_gate_proof(first, second, observations,
        pair_indices, tracks, stamp, process_modes, filter_source_ns,
        filter_model):
    """Require one previous-conditioned owner becoming unconditioned now."""
    if (type(stamp) is not int or stamp <= 0
            or type(filter_source_ns) is not int or filter_source_ns <= 0
            or filter_source_ns >= stamp
            or getattr(filter_model, 'source_ns', None) != filter_source_ns
            or getattr(filter_model, 'tracks', None) is not tracks):
        return None
    audit = _production_association_audit(
        observations, pair_indices, tracks, stamp, filter_model)
    if audit is None:
        return None
    identifier = audit['identifier']
    track = tracks[identifier]
    rows = audit['rows']
    state, covariance, conditioned = audit['prediction']
    point_rows = _additional_point_gate_rows(
        first, second, state, covariance, filter_model)
    if (not 0 <= stamp - track.observed_ns <= 600_000_000
            or track.frames < 5 or track.motion != 'MOVING'
            or process_modes.get(identifier) is not True
            or conditioned is not False
            or track.observed_ns != filter_source_ns
            or point_rows is None):
        return None
    prior_shape, _ = _raw_union(track.observation)
    first_shape, _ = _raw_union(first)
    second_shape, _ = _raw_union(second)
    if prior_shape is None or first_shape is None or second_shape is None:
        return None
    dt = (stamp - track.observed_ns) / 1e9
    predicted_prior = translate(prior_shape,
        xoff=dt * float(track.state[2]),
        yoff=dt * float(track.state[3]))
    temporal = []
    for shape in (first_shape, second_shape):
        intersection = float(predicted_prior.intersection(shape).area)
        if intersection <= 0.:
            return None
        ratio = intersection / min(predicted_prior.area, shape.area)
        if ratio < _TURNING_MIN_TEMPORAL_SMALLER_OVERLAP_RATIO:
            return None
        temporal.append(dict(
            intersection_area_m2=intersection,
            smaller_overlap_ratio=ratio,
            union_overlap_ratio=intersection / predicted_prior.union(shape).area,
            hausdorff_distance_m=float(predicted_prior.hausdorff_distance(shape))))
    return dict(
        unique_mature_moving_owner=identifier,
        owner_freshness_s=(stamp - track.observed_ns) / 1e9,
        owner_frames=track.frames,
        owner_motion=track.motion,
        previous_process_conditioned=True,
        current_prediction_conditioned=False,
        previous_conditioned_to_current_unconditioned_one_source_transition=True,
        current_prediction_state=state.tolist(),
        current_prediction_covariance=covariance.tolist(),
        current_prediction_covariance_used_without_modification=True,
        temporal_prior_cv_age_s=dt,
        temporal_prior_cv_shift_xy_m=(dt * track.state[2:]).tolist(),
        temporal_overlap=temporal,
        minimum_temporal_smaller_overlap_ratio=
            _TURNING_MIN_TEMPORAL_SMALLER_OVERLAP_RATIO,
        original_association_gate_costs=[row['association_cost'] for row in rows],
        original_association_gate_limits=[row['association_limit'] for row in rows],
        original_association_gate_dimensions=[row['association_dimensions'] for row in rows],
        original_point_gate_costs=[row['point_cost'] for row in point_rows],
        original_point_gate_limits=[row['point_limit'] for row in point_rows],
        original_point_gate_dimensions=[row['point_dimensions'] for row in point_rows],
        original_point_gate_is_additional_not_hungarian=True,
        original_kf_gates_passed=True,
        all_surviving_tracks_association_audited=True,
        surviving_track_count=audit['surviving_track_count'],
        pair_columns_have_one_identical_candidate=True,
        owner_row_has_no_pair_external_gate=True,
        other_surviving_association_gate_candidates=0,
        other_mature_association_gate_candidates=0)


def merge_unowned_duplicate_partials(observations, owners, models, tracks,
        stamp, process_modes, filter_source_ns, filter_model, length, width,
        *, source_provenance=None, identity_hold_enabled=False,
        hold_only_state=None, return_hold_only_state=False):
    """Merge only isolated, mutually unique duplicate partial observations."""
    if len(observations) != len(owners):
        raise ValueError('owner metadata must match source observations')
    if (source_provenance is not None
            and len(source_provenance) != len(observations)):
        raise ValueError('component provenance must match source observations')
    if type(identity_hold_enabled) is not bool:
        raise ValueError('identity hold capability must be an exact boolean')
    if type(return_hold_only_state) is not bool:
        raise ValueError('hold-only state return capability must be boolean')
    if hold_only_state is not None and not isinstance(hold_only_state, dict):
        raise ValueError('hold-only continuity state must be a dictionary')
    if (not _finite_number(length) or not _finite_number(width)
            or length <= 0. or width <= 0.):
        raise ValueError('positive finite vehicle priors required')
    candidates = []
    for i, first in enumerate(observations):
        allowed_owner=(None if hold_only_state is None
                       else hold_only_state.get('owner_identifier'))
        if owners[i] not in ((None,) if hold_only_state is None
                             else (None, allowed_owner)):
            continue
        for j in range(i + 1, len(observations)):
            if (owners[j] != owners[i]
                    or owners[j] not in ((None,) if hold_only_state is None
                                         else (None, allowed_owner))):
                continue
            first_model = _matching_model(first, models, owners[i])
            second_model = _matching_model(observations[j], models, owners[j])
            if first_model is None or second_model is None:
                continue
            if (hold_only_state is not None and owners[i] is not None
                    and len(observations) != 2):
                # Once bounded ownership appears, any third traffic
                # hypothesis makes the pair-level identity normalization
                # globally ambiguous regardless of its owner metadata.
                continue
            proof = None
            gate = None
            if hold_only_state is None:
                proof = _proof(first, observations[j], first_model,
                               second_model, length, width)
                gate = (_original_gate_proof(
                    first, observations[j], observations, (i, j), tracks,
                    stamp, process_modes, filter_source_ns, filter_model)
                    if proof is not None else None)
            if (gate is None and proof is None and hold_only_state is None
                    and identity_hold_enabled is True
                    and source_provenance is not None
                    and len(observations) == 2):
                proof = _curved_cross_sensor_geometry_proof(
                    first, observations[j], first_model, second_model,
                    source_provenance[i], source_provenance[j], stamp,
                    length, width)
                gate = (_original_gate_proof(
                    first, observations[j], observations, (i, j), tracks,
                    stamp, process_modes, filter_source_ns, filter_model)
                    if proof is not None else None)
                temporal = (_curved_temporal_owner_proof(
                    first, observations[j], tracks, stamp, filter_model, gate)
                    if gate is not None else None)
                if temporal is None:
                    proof = None
                    gate = None
                else:
                    proof.update(temporal)
            if (gate is None and proof is None and hold_only_state is None
                    and identity_hold_enabled is True
                    and source_provenance is not None
                    and len(observations) == 2):
                proof = _complementary_cross_sensor_geometry_proof(
                    first, observations[j], first_model, second_model,
                    source_provenance[i], source_provenance[j], stamp,
                    length, width)
                gate = (_original_gate_proof(
                    first, observations[j], observations, (i, j), tracks,
                    stamp, process_modes, filter_source_ns, filter_model)
                    if proof is not None else None)
                temporal = (_complementary_temporal_owner_proof(
                    first, observations[j], tracks, stamp, filter_model,
                    gate, length, width) if gate is not None else None)
                if temporal is None:
                    proof = None
                    gate = None
                else:
                    proof.update(temporal)
            if (gate is None and identity_hold_enabled is True
                    and source_provenance is not None
                    and len(observations) == 2):
                # A live HOLD-only sequence never falls back to an ordinary
                # suppression.  Every source must renew the same-source STOP
                # evidence or preserve both hypotheses for terminal handling.
                proof = _hold_only_geometry_proof(
                    first, observations[j], first_model, second_model,
                    source_provenance[i], source_provenance[j], stamp,
                    length, width, hold_only_state)
                gate = (_hold_only_gate_proof(
                    first, observations[j], observations, (i, j), tracks,
                    stamp, process_modes, filter_source_ns, filter_model,
                    hold_only_state)
                    if proof is not None else None)
            if (gate is None and hold_only_state is None
                    and identity_hold_enabled is True
                    and source_provenance is not None):
                proof = _turning_geometry_proof(
                    first, observations[j], first_model, second_model,
                    source_provenance[i], source_provenance[j], stamp,
                    length, width)
                gate = (_unconditioned_turning_gate_proof(
                    first, observations[j], observations, (i, j), tracks,
                    stamp, process_modes, filter_source_ns, filter_model)
                    if proof is not None else None)
            if gate is not None:
                proof.update(gate)
                # Match production Hungarian semantics: its association
                # system, not the later point-only KF update, selects which
                # observation becomes the single retained measurement.
                if (gate['original_association_gate_costs'][0]
                        <= gate['original_association_gate_costs'][1]):
                    primary, secondary = i, j
                else:
                    primary, secondary = j, i
                    for name in ('original_association_gate_costs',
                                 'original_association_gate_limits',
                                 'original_association_gate_dimensions',
                                 'original_point_gate_costs',
                                 'original_point_gate_limits',
                                 'original_point_gate_dimensions'):
                        proof[name] = list(reversed(proof[name]))
                proof['primary_selected_by_minimum_original_association_gate_cost'] = True
                candidates.append((primary, secondary, proof))
    degree = {i: 0 for i in range(len(observations))}
    for i, j, _ in candidates:
        degree[i] += 1
        degree[j] += 1
    # One source may authorize at most one such suppression.  Two disjoint
    # pairs claiming the same mature body are still an ambiguous multi-body
    # scene and all hypotheses must survive.
    accepted = ([(i, j, proof) for i, j, proof in candidates
                 if degree[i] == 1 and degree[j] == 1]
                if len(candidates) == 1 else [])
    merged = {j: i for i, j, _ in accepted}
    replacements = {i: replace(observations[i],
        footprints=observations[i].footprints + observations[j].footprints,
        model_length_m=max(observations[i].model_length_m,
                           proof['combined_native_spans_m'][0]),
        model_width_m=max(observations[i].model_width_m,
                          proof['combined_native_spans_m'][1]))
        for i, j, proof in accepted}
    result = [replacements.get(i, observation)
              for i, observation in enumerate(observations) if i not in merged]
    # The prior proves duplicate suppression only.  Do not inject ownership:
    # a competing observation must still be able to win Hungarian assignment
    # and leave this joint hypothesis as an independent conservative birth.
    identities = [owner for i, owner in enumerate(owners) if i not in merged]
    evidence = []
    next_hold_only_state = None
    for i, j, proof in accepted:
        proof.update(primary_source_observation_index=i,
                     secondary_source_observation_index=j,
                     owner_metadata_remains_unowned=(owners[i] is None),
                     original_owner_metadata_preserved=True,
                     preserved_source_owner=owners[i],
                     unique_candidate_degree=[degree[i], degree[j]],
                     primary_measurement_center_unchanged=True,
                     primary_measurement_axes_unchanged=True,
                     covariance_and_state_not_mutated_by_merge=True,
                     covariance_update_count=1,
                     merged_model_dimensions_never_shrink_raw_native_spans=True,
                     merged_model_dimensions_never_shrink_common_spans=True,
                     merged_model_length_m=replacements[i].model_length_m,
                     merged_model_width_m=replacements[i].model_width_m,
                     primary_footprint_count=len(observations[i].footprints),
                     secondary_footprint_count=len(observations[j].footprints),
                     merged_footprint_count=len(replacements[i].footprints))
        if proof.get('kind') == HOLD_ONLY_KIND:
            continuation = hold_only_state is not None
            start_source_ns = (hold_only_state['start_source_ns']
                               if continuation else stamp)
            proof.update(
                hold_only_pair_normalization_start=not continuation,
                hold_only_pair_normalization_continuation=continuation,
                continuation_start_source_ns=start_source_ns,
                previous_hold_source_ns=(
                    None if not continuation
                    else hold_only_state['previous_source_ns']),
                no_owner_alias_created=True,
                no_road_conditioning_promotion=True,
                no_motion_permission_created=True)
            next_hold_only_state = hold_only_next_state(
                proof['exact_cross_sensor_provenance'], start_source_ns,
                proof['unique_mature_moving_owner'])
            if next_hold_only_state is None:
                raise RuntimeError('validated HOLD-only proof lost continuity state')
        evidence.append(proof)
    if return_hold_only_state:
        return result, identities, evidence, next_hold_only_state
    return result, identities, evidence
