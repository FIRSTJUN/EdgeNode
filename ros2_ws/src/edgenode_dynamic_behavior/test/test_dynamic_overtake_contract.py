import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import yaml

from edgenode_dynamic_behavior.planner import DynamicOvertakePlanner
from edgenode_dynamic_behavior.node import DynamicBehaviorNode
from edgenode_dynamic_behavior.planner import TrafficTrack
import numpy as np


ROOT = Path('/workspace')


def test_projection_index_tracks_the_current_route():
    node = object.__new__(DynamicBehaviorNode)
    node.reference = ((0., 0.), (10., 0.))
    index = node._reference_index()
    assert node._reference_index() is index
    assert index.project((3., 1.)) == 3.
    node.reference = ((0., 0.), (0., 10.))
    assert node._reference_index().project((3., 1.)) == 1.


def test_brief_face_change_cannot_start_passing_but_steady_motion_can():
    from edgenode_static_avoidance.dynamic_static_selection import MovingEvidence
    evidence = MovingEvidence()

    def frame(index, motion, y):
        stamp = 1_000_000_000 + index * 100_000_000
        return evidence.update(dict(source_stamp_ns=stamp, tracks=[dict(
            id=1, usable=True, motion=motion, observed_ns=stamp, missed=False,
            center_xy=[202., y], lane={'link_heading': -90.},
            observed_surface_center_xy=[202., y + 2.])]))

    for i in range(4):
        assert not frame(i, 'MOVING', 1576.32 - .14*i)
    assert not frame(4, 'UNKNOWN', 1576.03)
    for i in range(5, 11):
        assert not frame(i, 'MOVING', 1500. - .2*i)
    assert frame(11, 'MOVING', 1497.8) == {1}
    assert not frame(12, 'STATIC', 1497.8)
    node = object.__new__(DynamicBehaviorNode)
    node.nominal_kmh = 60.
    assert node._overtake_speed() == 30.
    node.nominal_kmh = 22.
    assert node._overtake_speed() == 22.


def test_fitted_motion_over_fixed_lidar_surface_does_not_start_follow():
    from edgenode_static_avoidance.dynamic_static_selection import MovingEvidence
    evidence = MovingEvidence()
    for i in range(12):
        stamp = 1_000_000_000 + i * 100_000_000
        row = dict(id=1, usable=True, motion='MOVING', observed_ns=stamp,
                   missed=False, center_xy=[140.4, 1516. + .13*i],
                   observed_surface_center_xy=[140.4, 1515. + .04*(i%2)],
                   lane={'link_heading': 90.})
        assert not evidence.update(dict(source_stamp_ns=stamp, tracks=[row]))
    assert evidence.fixed_surface == {1}
    assert not evidence.update(dict(source_stamp_ns=stamp+1, tracks=[]))
    assert not evidence.fixed_surface


def test_follow_cannot_start_lane_change_without_manager_grant():
    node = object.__new__(DynamicBehaviorNode)
    node.actual_selected = 'phase_a_normal'
    node.static_approach = False
    node.state = 'FOLLOW'
    node._inputs_ready = lambda: True
    node._relations = lambda: ()
    target = {'track': SimpleNamespace(motion='MOVING'), 'forward_speed': 2.1}
    node._target = lambda relations: target
    node._publish_follow = Mock()
    node.planner = Mock()
    node._plan()
    node._publish_follow.assert_called_once_with(target)
    node.planner.pairs.assert_not_called()
    assert node.state == 'FOLLOW'
    node._selection(SimpleNamespace(data=(
        '{"selected_module":"phase_a_normal","static_approach":true}')))
    node._inputs_ready = Mock(return_value=False)
    node._plan()
    node._inputs_ready.assert_not_called()
    assert node.state == 'MONITOR'


def test_reacquire_split_moving_track_without_replacing_other_traffic():
    node = object.__new__(DynamicBehaviorNode)
    node.state = 'PASS'
    node.target_id = 3
    node.tracking = {'source_stamp_ns': 2_000_000_000}
    def row(identifier, stamp, station, lateral):
        return dict(track=SimpleNamespace(identifier=identifier,
                    observed_ns=stamp, motion='MOVING'),
                    station=station, lateral=lateral, forward_speed=2.1)
    old = row(3, 1_500_000_000, 22., .1)
    current = row(5, 2_000_000_000, 21., .2)
    other = row(6, 2_000_000_000, 21., 3.4)
    ambiguous = row(7, 2_000_000_000, 21., -.2)
    assert node._target([old, current, ambiguous]) is old
    assert node._target([old, current, other]) is current
    assert node.target_id == 5


def test_split_surfaces_retain_all_solids_and_never_merge_another_lane():
    from edgenode_dynamic_behavior.planner import associate_vehicle_surfaces
    def make(i, x, y, motion):
        shape = ((x-.6, y), (x+.6, y), (x, y+.1))
        return TrafficTrack(i, np.array([x, y]), np.array([0., -2.]),
                            np.eye(4), (shape,), motion, 'lane', 100, 1., 100)
    lead = make(6, 202.23, 1478.38, 'MOVING')
    split = make(9, 202.39, 1477.34, 'UNKNOWN')
    other = make(10, 206.2, 1477.35, 'UNKNOWN')
    stationary = make(11, 202.23, 1476.42, 'STATIC')
    inputs = (lead, split, other, stationary)
    output = associate_vehicle_surfaces(inputs, 6, (0., -1.), 100)
    assert [t.identifier for t in output] == [10, 11, 6]
    assert output[-1].footprints == lead.footprints + split.footprints
    assert associate_vehicle_surfaces(inputs, 6, (0., -1.), 700_000_101) is inputs


def config():
    return yaml.safe_load((
        ROOT / 'ros2_ws/src/edgenode_dynamic_behavior/config/'
        'dynamic_behavior.yaml').read_text())['dynamic_behavior_node'][
            'ros__parameters']


def test_saved_scenario_section_has_left_candidate_and_no_static_target_rule():
    planner = DynamicOvertakePlanner(config())
    route = planner.route
    points = route['points']
    progress = 1640.0
    current_link = 'A219BS010314'
    pairs = planner.pairs(points, progress, current_link)
    assert pairs
    assert all(pair.side == 'left' and pair.length >= 120.0 for pair in pairs)

    stations = [0.0]
    for first, second in zip(points, points[1:]):
        stations.append(stations[-1] + math.dist(first[:2], second[:2]))
    nearest = min(
        range(len(points)), key=lambda index: abs(stations[index] - progress))
    pose_point = points[nearest]
    next_point = points[min(nearest + 1, len(points) - 1)]
    pose = (pose_point[0], pose_point[1], math.atan2(
        next_point[1] - pose_point[1], next_point[0] - pose_point[0]))
    candidates = planner.candidates(
        pairs, pose, 'OUT', (32.0, 44.0), 30.0, (),
        1_000_000_000, 1_000_000_000, 0.0)
    assert candidates
    assert candidates[0].side == 'left'
    assert len(candidates[0].points) >= 12
    best = planner.candidates(
        pairs, pose, 'OUT', (32.0, 44.0), 30.0, (),
        1_000_000_000, 1_000_000_000, 0.0, best_only=True)
    assert best == candidates[:1]

    # Measured pose when the original pass path ran out of preview.
    passing = (206.51, 1503.86, math.radians(-88.48))
    short = planner.lane_path(pairs[0], passing, 'adjacent', 5.0)
    assert not planner.geometry(short, passing, 40.0)[0]
    assert planner.last_geometry_reason == 'LATERAL_ACCEL'
    extended = planner.lane_path(
        pairs[0], passing, 'adjacent', 40.0 / 3.6 * planner.prediction_s)
    assert planner.geometry(extended, passing, 40.0)[0]
    assert planner.traffic(
        extended, passing, 40.0, (), 1_000_000_000, 1_000_000_000)[0]

    # At this pass exit the next bend is owned by normal planning.
    # The entire return and the straight run-out must fit before it.
    late = (206.71, 1430.02, -1.56544)
    returning = planner.path(pairs[0], late, 'IN', 32.)
    assert planner.geometry(returning, late, 30.)[0]
    assert planner.traffic(
        returning, late, 30., (), 1_000_000_000, 1_000_000_000)[0]

    static = TrafficTrack(
        23, np.asarray((202.0, 1500.0)), np.zeros(2), np.eye(4),
        (((200.0, 1499.0), (204.0, 1499.0), (204.0, 1501.0)),),
        'STATIC', current_link, 1_000_000_000, 1.0)
    harness = object.__new__(DynamicBehaviorNode)
    harness.target_id = None
    harness.target_last = None
    harness.state = 'MONITOR'
    harness.detection_horizon = 55.0
    assert DynamicBehaviorNode._target(harness, [{
        'track': static, 'delta': 20.0, 'gap': 14.0,
        'lateral': 0.0, 'forward_speed': 0.0,
    }]) is None
