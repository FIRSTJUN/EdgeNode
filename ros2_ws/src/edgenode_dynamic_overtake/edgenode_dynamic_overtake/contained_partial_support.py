"""Reject an interior face hypothesis using larger same-source raw support.

Keep the original width measurement and its unobserved length interval once.
The discarded face interpretation lies strictly inside that support hull;
all its raw collision pieces survive. A unique fresh prior is metadata only:
the unchanged KF statistical gate still decides the actual measurement update.
"""
from dataclasses import replace
import math
import numpy as np
from shapely.geometry import Polygon
from shapely.ops import unary_union


def _model(observed, models):
    surface = getattr(observed, 'surface_center_xy', None)
    if surface is None:
        return None
    matches = [m for m in models if
        m.get('reason') == 'D_EGO_VIEW_CONSISTENT_PASSENGER_FACE_PRIOR'
        and tuple(m.get('fitted_center_xy') or ()) == tuple(observed.center_xy)
        and tuple(m.get('raw_center_xy') or ()) == tuple(surface)
        and m.get('observed_position_axes') == 1
        and m.get('unobserved_position_intervals') == 1
        and not m.get('stationary_hypothesis')
        and m.get('length_prior_m') == observed.model_length_m
        and m.get('width_prior_m') == observed.model_width_m]
    return matches[0] if len(matches) == 1 else None


def _support(observed):
    vertices = np.asarray([v for part in observed.footprints for v in part])
    if vertices.ndim != 2 or vertices.shape[1] != 2 or not np.isfinite(vertices).all():
        return None
    pieces = [Polygon(part) for part in observed.footprints]
    if not pieces or any(p.is_empty or not p.is_valid or p.area <= 0. for p in pieces):
        return None
    return vertices, unary_union(pieces)


def merge_contained_partial_support(observations, owners, models, tracks, stamp, process_modes):
    if len(observations) != len(owners):
        raise ValueError('Source ownership metadata length mismatch')
    matched = {}; proofs = {}
    for i, part in enumerate(observations):
        owner = owners[i]; prior = tracks.get(owner)
        if (prior is None or not 0 <= stamp-prior.observed_ns <= 600_000_000
                or prior.frames < 5 or prior.motion != 'MOVING'
                or not process_modes.get(owner)
                or len(getattr(part, 'point_axes', ())) != 1
                or len(getattr(part, 'interval_axes', ())) != 1):
            continue
        model = _model(part, models)
        if (model is None or model.get('raw_support_owner') != owner
                or not isinstance(model.get('native_link'), str) or not model['native_link']):
            continue
        yaw = model.get('native_heading_rad')
        if type(yaw) not in (float, int) or not math.isfinite(yaw):
            continue
        axes = np.array(((math.cos(yaw), math.sin(yaw)), (-math.sin(yaw), math.cos(yaw))))
        if (not np.array_equal(part.point_axes[0], axes[0])
                or not np.array_equal(part.interval_axes[0][0], axes[1])):
            continue
        constraints = model.get('view_constraints', [])
        if (len(constraints) != 2 or constraints[0].get('axis') != 'longitudinal'
                or constraints[0].get('kind') not in ('HIGH_VISIBLE_FACE', 'LOW_VISIBLE_FACE')
                or constraints[1].get('axis') != 'lateral'
                or constraints[1].get('kind') != 'VISIBLE_SUPPORT_INTERVAL'):
            continue
        support = _support(part)
        if support is None:
            continue
        vertices, shape = support
        along = vertices @ axes[0]
        # Patch length alone cannot prove an exterior face. The later exact
        # hull containment and strict support-end checks establish that this
        # face interpretation lies inside larger same-source evidence. Keep
        # the measured axis/hidden interval and original KF gate unchanged.
        candidates = []
        for j, measured in enumerate(observations):
            if (i == j or owners[j] not in (None, owner)
                    or len(getattr(measured, 'point_axes', ())) != 1
                    or len(getattr(measured, 'interval_axes', ())) != 1
                    or measured.model_length_m != part.model_length_m
                    or measured.model_width_m != part.model_width_m
                    or not np.array_equal(measured.point_axes[0], axes[1])
                    or not np.array_equal(measured.interval_axes[0][0], axes[0])):
                continue
            outer = _model(measured, models)
            if (outer is None or outer.get('native_link') != model.get('native_link')
                    or outer.get('native_heading_rad') != yaw):
                continue
            constraints = outer.get('view_constraints', [])
            if (len(constraints) != 2 or constraints[0].get('axis') != 'longitudinal'
                    or constraints[0].get('kind') != 'VISIBLE_SUPPORT_INTERVAL'
                    or constraints[1].get('axis') != 'lateral'
                    or constraints[1].get('kind') != 'FULL_SPAN_MIDPOINT'):
                continue
            if math.dist(part.surface_center_xy, measured.surface_center_xy) > .75:
                continue
            axis, low, high = part.interval_axes[0]
            if not low <= float(np.asarray(measured.center_xy) @ axis) <= high:
                continue
            other = _support(measured)
            if other is None:
                continue
            raw, raw_shape = other
            long = raw @ axes[0]; across = raw @ axes[1]
            # Strictly larger observed support disproves the small patch's
            # exterior-face interpretation. No buffer or prior expansion.
            if (not float(long.min()) < float(along.min()) <= float(along.max()) < float(long.max())
                    or float(np.ptp(long)) > measured.model_length_m
                    or float(np.ptp(across)) > measured.model_width_m
                    or not raw_shape.convex_hull.covers(shape)):
                continue
            candidates.append(j)
        if len(candidates) == 1:
            matched[i] = candidates[0]
            proofs[i] = dict(kind='OWNED_INTERIOR_FACE_INSIDE_PARTIAL_RAW_SUPPORT_HULL',
                owner=owner,source_ns=stamp,prior_expansion_m=0.,raw_hull_buffer_m=0.,
                measured_position_axes=1,unobserved_position_intervals=1,
                original_primary_measurement_and_interval_unchanged=True,
                hidden_axis_midpoint_used_as_measurement=False,
                all_raw_collision_parts_preserved=True,original_statistical_gate_still_required=True)
    ambiguous = {j for j in matched.values() if
        len({owners[i] for i, target in matched.items() if target == j}) != 1}
    matched = {i:j for i,j in matched.items() if j not in ambiguous and j not in matched}
    result = list(observations); identities = list(owners); evidence = []
    for i,j in matched.items():
        result[j] = replace(result[j],footprints=result[j].footprints+observations[i].footprints)
        identities[j] = owners[i]; evidence.append(proofs[i])
    return ([o for i,o in enumerate(result) if i not in matched],
            [v for i,v in enumerate(identities) if i not in matched],evidence)
