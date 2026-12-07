"""Fixed Quintic entry, adjacent-lane pass and return geometry."""

import math

from edgenode_planning.lane_geometry import PolylineIndex, arc, curvature_at, sample
from edgenode_planning.lattice_path import center_suffix, transition

from .approach import matched_approach_prefix
from .return_safety import nominal_return_reserve


APPROACH_M = 8.0


class ManeuverInfeasible(ValueError):
    def __init__(self, reason, **context):
        super().__init__(reason)
        self.context = context


def transition_length(pair, pose, speed_kmh):
    origin = max(0.0, min(
        pair.original_index.lengths[-1],
        pair.original_index.project(pose[:2])))
    point = sample(pair.original, origin)[0]
    native = getattr(pair, 'native_adjacent', pair.adjacent)
    native_index = PolylineIndex(native)
    original = sample(
        native,
        max(0.0, min(native_index.lengths[-1], native_index.project(point))))[0]
    shifted = sample(
        pair.adjacent,
        max(0.0, min(
            pair.adjacent_index.lengths[-1],
            pair.adjacent_index.project(point))))[0]
    width = math.dist(point[:2], original[:2])
    distance = math.dist(point[:2], shifted[:2])
    return max(26.0, 4.7 * speed_kmh / 3.6) * max(
        1.0, distance / max(0.1, width))


def _assemble(pair, pose, curvature, plan, return_station):
    length = plan['transition_m']
    origin = plan['origin_s']
    entry_station = plan['entry_end_s']
    end = return_station + length
    tail_m = plan['native_handoff_tail_m']
    if end + tail_m > pair.length:
        raise ManeuverInfeasible(
            'D_RETURN_SPACE_UNPROVEN', required_finish_s=end + tail_m,
            available_finish_s=pair.length)
    approach = matched_approach_prefix(
        pair.original, pose, curvature, origin, plan['approach_m'])
    future, tangent = sample(pair.original, origin + plan['approach_m'])
    adjacent_entry = max(0.0, min(
        pair.adjacent_index.lengths[-1],
        pair.adjacent_index.project(
            sample(pair.original, entry_station)[0])))
    entry = transition(
        future[:2], math.atan2(tangent[1], tangent[0]),
        curvature_at(pair.original, origin + plan['approach_m']),
        pair.adjacent, adjacent_entry, length)
    adjacent_return = max(0.0, min(
        pair.adjacent_index.lengths[-1],
        pair.adjacent_index.project(
            sample(pair.original, return_station)[0])))
    pass_path = center_suffix(
        pair.adjacent, adjacent_entry, adjacent_return)
    point, tangent = sample(pair.adjacent, adjacent_return)
    back = transition(
        point[:2], math.atan2(tangent[1], tangent[0]),
        curvature_at(pair.adjacent, adjacent_return),
        pair.original, end, length)
    tail = center_suffix(pair.original, end, end + tail_m)
    points = (
        approach + entry[1:] + pass_path[1:] + back[1:] + tail[1:])
    return dict(
        plan,
        points=tuple(points),
        approach=tuple(approach),
        entry=tuple(entry),
        pass_path=tuple(pass_path),
        back=tuple(back),
        tail=tuple(tail),
        return_start_s=return_station,
        return_end_s=end,
    )


def maneuver(
    pair, pose, curvature, speed_kmh, lead, body, *, return_gap_m=8.0,
    minimum_handoff_tail_m=0.0, initial_speed_kmh=None,
    entry_speed_kmh=None, approach_m=APPROACH_M,
):
    if not math.isfinite(approach_m) or not 4.0 <= approach_m <= APPROACH_M:
        raise ValueError('D_INVALID_APPROACH_GEOMETRY')
    velocity = speed_kmh / 3.6
    origin = max(0.0, min(
        pair.original_index.lengths[-1],
        pair.original_index.project(pose[:2])))
    lead_station = pair.original_index.project(lead['center_xy'])
    row = sample(pair.original, origin)
    lead_speed = sum(
        component * tangent
        for component, tangent in zip(lead['velocity_xy_mps'], row[1]))
    lead_speed += min(0.3, lead.get('motion_sigma_mps') or 0.0)
    if lead_speed < 0.3 or velocity - lead_speed < 1.0:
        raise ValueError('D_NO_POSITIVE_PASSING_SPEED')
    length = transition_length(pair, pose, speed_kmh)
    entry_station = origin + approach_m + length
    if entry_station >= pair.length:
        raise ManeuverInfeasible(
            'D_ENTRY_SPACE_UNPROVEN', origin_s=origin,
            required_entry_s=entry_station, available_finish_s=pair.length)
    return_reserve = nominal_return_reserve(lead, row[1], lead_speed)
    separation = (
        return_gap_m + body.rear_overhang_m
        + float(lead['vehicle_length_model_m']) / 2.0
        + 1.0 + return_reserve)
    initial = (
        velocity if initial_speed_kmh is None
        else max(0.0, min(velocity, initial_speed_kmh / 3.6)))
    acceleration_time_penalty_s = (
        (velocity - initial) ** 2 / (2.0 * 0.8 * velocity))
    entry_velocity = (
        velocity if entry_speed_kmh is None else entry_speed_kmh / 3.6)
    if not math.isfinite(entry_velocity) or not 0.0 < entry_velocity <= velocity:
        raise ValueError('D_INVALID_ENTRY_SPEED_RESERVATION')
    entry_time_penalty_s = (
        (approach_m + length) * (1.0 / entry_velocity - 1.0 / velocity))
    duration = (
        lead_station - origin + separation
        + lead_speed * (acceleration_time_penalty_s + entry_time_penalty_s)
    ) / (velocity - lead_speed)
    return_station = max(
        origin + velocity * duration,
        entry_station + velocity * 2.0)
    tail_m = max(
        body.wheelbase_m + body.front_overhang_m + 3.0,
        velocity * max(2.0, 0.3 + velocity / (2.0 * 4.0) + 0.6) + 3.0,
        minimum_handoff_tail_m)
    base = {
        'origin_s': origin,
        'approach_m': approach_m,
        'approach_end_s': origin + approach_m,
        'entry_end_s': entry_station,
        'transition_m': length,
        'native_handoff_tail_m': tail_m,
        'nominal_return_start_s': return_station,
        'expected_passing_time_s': (
            duration + acceleration_time_penalty_s + entry_time_penalty_s),
        'entry_time_penalty_s': entry_time_penalty_s,
        'nominal_entry_speed_kmh': entry_velocity * 3.6,
        'acceleration_time_penalty_s': acceleration_time_penalty_s,
        'reserved_initial_speed_kmh': initial * 3.6,
        'lead_forward_mps': lead_speed,
        'required_return_gap_m': return_gap_m,
        'return_time_uncertainty_reserve_m': return_reserve,
    }
    return _assemble(pair, pose, curvature, base, return_station)


def extend_return(pair, pose, curvature, plan, additional_distance_m):
    if (
        not math.isfinite(additional_distance_m)
        or additional_distance_m <= 0.0
    ):
        raise ValueError('D_INVALID_RETURN_EXTENSION')
    return _assemble(
        pair, pose, curvature, plan,
        plan['return_start_s'] + additional_distance_m)
