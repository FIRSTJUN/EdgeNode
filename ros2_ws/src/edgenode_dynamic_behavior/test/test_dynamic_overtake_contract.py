import math
from pathlib import Path

import yaml

from edgenode_dynamic_behavior.planner import DynamicOvertakePlanner
from edgenode_dynamic_behavior.node import DynamicBehaviorNode
from edgenode_dynamic_behavior.planner import TrafficTrack
import numpy as np


ROOT = Path('/workspace')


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
