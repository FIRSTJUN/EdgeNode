"""Behavioral kinematic experiments, never ROS publishers."""
import importlib.util
import math
from pathlib import Path

spec = importlib.util.spec_from_file_location(
    'offline_kcity_tracking', Path(__file__).with_name('offline_kcity_tracking.py'))
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_straight_and_left_right_route_converges_with_declared_polarity():
    points = [[x, 0.0, 0.0] for x in range(21)]
    points += [[20 + 10 * math.cos(a), 10 + 10 * math.sin(a), 0.0]
               for a in [-math.pi / 2 + i * math.pi / 40 for i in range(1, 21)]]
    points += [[30.0, y, 0.0] for y in range(11, 31)]
    points += [[40 + 10 * math.cos(a), 30 + 10 * math.sin(a), 0.0]
               for a in [math.pi - i * math.pi / 40 for i in range(1, 21)]]
    points += [[x, 40.0, 0.0] for x in range(41, 61)]
    result = module.simulate(points, 0.955, 0.0, -1.0, -1.0, seconds=100)
    assert result['reason'] == 'near_route_end', result
    assert result['max_error_m'] < 1.0, result
    assert result['last_error_m'] < 0.1, result
    assert result['left_turn_steps'] > 0 and result['right_turn_steps'] > 0


def test_wrong_polarity_is_stopped_before_two_metre_tracking_limit_is_exceeded_far():
    result = module.simulate([[0, 0, 0], [100, 0, 0]], 0.955, 0.0, -1.0, 1.0)
    assert result['reason'] == 'tracking_safety_stop', result
    assert result['seconds'] < 5
    assert result['max_error_m'] < 2.1


def test_reversed_yaw_and_large_initial_offset_never_move():
    for offset, yaw in ((0.955, 180.0), (4.127, 0.0)):
        result = module.simulate([[0, 0, 0], [100, 0, 0]], offset, yaw, -1.0, -1.0)
        assert result['seconds'] == 0.0
        assert result['progress_m'] == 0.0
        assert result['reason'] in ('target_not_forward_or_invalid', 'tracking_safety_stop')
