"""Offline timestamp/velocity interpretation, with no ROS context."""
import importlib.util
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location('analyze_speed_abort',
    Path(__file__).with_name('analyze_speed_abort.py'))
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


def test_body_velocity_magnitude_is_speed_regardless_of_vector_heading():
    assert m.speed_of({'message': {'velocity': {'x': .3, 'y': -.4, 'z': 0.0}}}) == pytest.approx(1.8)
    assert m.speed_of({'message': {'velocity': {'x': float('nan'), 'y': 0, 'z': 0}}}) is None


def test_packet_selection_is_causal_and_receive_age_is_not_source_age():
    old = {'t_s': 3.6783495, 'receive_ros_ns': 1_002_766_647,
           'message': {'header': {'stamp': {'sec': 1, 'nanosec': 0}}}}
    future = {'t_s': 3.6929, 'receive_ros_ns': 1_021_000_000,
              'message': {'header': {'stamp': {'sec': 1, 'nanosec': 20_000_000}}}}
    result = m.packet_stats([old, future], 3.67842415)
    assert result['packet_t_s'] == old['t_s']
    assert result['age_at_abort_s'] == pytest.approx(.00007465)
    assert result['source_to_receive_s'] == pytest.approx(.002766647)
    assert result['source_age_at_abort_s'] == pytest.approx(.002841297)


def test_headerless_float32_cannot_claim_source_timestamp_latency():
    result = m.packet_stats([{'t_s': 1, 'message': {'data': .25}}], 1.01)
    assert result['age_at_abort_s'] == pytest.approx(.01)
    assert result['source_to_receive_s'] is None
    assert result['source_stamp_ns'] is None
