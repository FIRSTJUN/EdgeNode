import math

from shapely.geometry import Polygon

from edgenode_planning.lane_geometry import PolylineIndex
from edgenode_static_avoidance.path_shifter import ShiftProfile, quintic_blend
from edgenode_static_avoidance.planner import StaticAvoidancePathGenerator
from edgenode_static_avoidance.reference_path import ReferenceLanePair, reference_slice


class StraightLanePair:
    def __init__(self, side='left', length=220.0, separation=4.0):
        self.side = side
        self.length = length
        sign = 1.0 if side == 'left' else -1.0
        self.original = [[0.0, 0.0, 0.0], [length, 0.0, 0.0]]
        self.adjacent = [[0.0, sign * separation, 0.0], [length, sign * separation, 0.0]]
        self.original_index = PolylineIndex(self.original)
        self.adjacent_index = PolylineIndex(self.adjacent)
        self.separation = sign * separation
        self.ids = (('original', 'adjacent'),)

    def at(self, station):
        if not 0.0 <= station <= self.length:
            return None
        return {
            'original': ([station, 0.0, 0.0], (1.0, 0.0)),
            'adjacent': ([station, self.separation, 0.0], (1.0, 0.0)),
            'separation': self.separation,
        }


def box(x0, x1, y0, y1):
    return Polygon([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])


def road():
    return box(-10.0, 230.0, -6.0, 6.0)


def test_quintic_shift_has_fixed_endpoints():
    assert quintic_blend(0.0) == 0.0
    assert quintic_blend(1.0) == 1.0
    profile = ShiftProfile(20.0, 50.0, 80.0, 110.0)
    assert profile.fraction(20.0) == 0.0
    assert profile.fraction(50.0) == 1.0
    assert profile.fraction(80.0) == 1.0
    assert profile.fraction(110.0) == 0.0


def test_off_path_object_does_not_activate_avoidance():
    generator = StaticAvoidancePathGenerator()
    plan = generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
        [box(75.0, 82.0, 4.5, 5.5)], road(), 60.0)
    assert plan is None


def test_generates_one_continuous_entry_pass_return_path():
    generator = StaticAvoidancePathGenerator()
    obstacle = box(78.0, 84.0, -1.0, 1.0)
    plan = generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
        [obstacle], road(), 60.0)
    assert plan is not None
    assert plan.side == 'left'
    assert 20.0 <= plan.target_speed_kmh <= 60.0
    assert plan.profile.entry_start_m >= 5.0
    assert plan.profile.entry_end_m < 78.0
    assert plan.profile.return_start_m > 84.0
    assert max(point[1] for point in plan.points) == 4.0
    assert abs(plan.points[0][1]) < 1e-9
    assert abs(plan.points[-1][1]) < 1e-9
    assert max(math.dist(a[:2], b[:2]) for a, b in zip(plan.points, plan.points[1:])) < 0.6


def test_adjacent_lane_occupancy_rejects_candidate_without_zero_speed_plan():
    generator = StaticAvoidancePathGenerator()
    plan = generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
        [box(78.0, 84.0, -1.0, 1.0), box(72.0, 95.0, 3.0, 5.0)],
        road(), 60.0)
    assert plan is None


def test_chooses_clear_side_and_never_emits_stop_target():
    generator = StaticAvoidancePathGenerator()
    plan = generator.plan(
        {'left': StraightLanePair('left'), 'right': StraightLanePair('right')},
        0.0, 60.0,
        [box(78.0, 84.0, -1.0, 1.0), box(70.0, 100.0, 2.8, 5.2)],
        road(), 60.0)
    assert plan is not None
    assert plan.side == 'right'
    assert plan.target_speed_kmh >= 20.0


def test_full_body_must_fit_inside_drivable_area():
    generator = StaticAvoidancePathGenerator()
    plan = generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
        [box(78.0, 84.0, -1.0, 1.0)],
        box(-10.0, 230.0, -5.0, 5.0), 60.0)
    assert plan is None


def test_retained_plan_speed_and_latest_obstacle_validation_are_progress_based():
    generator = StaticAvoidancePathGenerator()
    original = box(78.0, 84.0, -1.0, 1.0)
    plan = generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0, [original], road(), 60.0)
    assert plan is not None
    assert generator.target_speed(plan, plan.profile.entry_start_m - 20.0, 60.0) > 20.0
    assert generator.target_speed(plan, plan.profile.entry_start_m, 60.0) == 20.0
    assert generator.remaining_path_clear(plan, 0.0, [original])
    assert not generator.remaining_path_clear(
        plan, 0.0, [original, box(85.0, 90.0, 3.0, 5.0)])
    assert generator.remaining_path_clear(
        plan, plan.profile.return_end_m + 2.0,
        [box(0.0, 4.0, 3.0, 5.0)])


def test_live_phase_a_reference_is_paired_to_mgeo_adjacent_geometry():
    native = StraightLanePair('left', length=220.0, separation=4.0)
    phase_a = [[float(x), 0.1, 0.0] for x in range(221)]
    sliced = reference_slice(phase_a, 20.0, 180.0, 0.5)
    pair = ReferenceLanePair(sliced, native)
    row = pair.at(30.0)
    assert pair.length >= 150.0
    assert row is not None
    assert row['original'][0][1] == 0.1
    assert math.isclose(row['separation'], 3.9, abs_tol=1e-6)


def test_forbidden_map_boundary_rejects_otherwise_clear_candidate():
    generator = StaticAvoidancePathGenerator()
    obstacle = box(78.0, 84.0, -1.0, 1.0)

    def forbidden(solid):
        return 'FORBIDDEN' if max(point[1] for point in solid) > 2.0 else ''

    assert generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
        [obstacle], road(), 60.0, boundary_reason=forbidden) is None
