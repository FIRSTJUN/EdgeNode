import math

from shapely.geometry import Polygon

from edgenode_planning.lane_geometry import PolylineIndex
from edgenode_static_avoidance.path_shifter import ShiftProfile, quintic_blend
from edgenode_static_avoidance.planner import StaticAvoidancePathGenerator


class StraightLanePair:
    def __init__(self, side='left', length=220.0, separation=4.0):
        self.side = side
        self.length = length
        sign = 1.0 if side == 'left' else -1.0
        self.original = [[0.0, 0.0, 0.0], [length, 0.0, 0.0]]
        self.adjacent = [[0.0, sign * separation, 0.0], [length, sign * separation, 0.0]]
        self.original_index = PolylineIndex(self.original)
        self.separation = sign * separation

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
