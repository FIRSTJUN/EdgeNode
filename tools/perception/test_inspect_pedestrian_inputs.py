"""Audit summary tests are pure Python and never initialize ROS."""
import importlib.util
from pathlib import Path

spec = importlib.util.spec_from_file_location('pedestrian_input_audit', Path(__file__).with_name('inspect_pedestrian_inputs.py'))
audit = importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)


def event(topic, source, receive):
    return dict(topic=topic, source_stamp_s=source, receive_elapsed_s=receive, frame_id='sensor')


def test_empty_observation_is_missing_not_accuracy_success():
    report = audit.summarize([], ['/lidar/points', '/camera/image/compressed'], 8.)
    assert len(report['missing']) == 2
    assert report['camera_lidar_stamp_proximity']['within_100ms_fraction'] is None
    assert report['real_tracking_accuracy_status'].startswith('NOT_EVALUATED')


def test_synchronization_summary_and_nonmonotonic_stamps():
    events = [event('/lidar/points', 10., 0.), event('/lidar/points', 10., .1),
              event('/camera/image/compressed', 10.02, .05), event('/camera/image/compressed', 11., 1.)]
    report = audit.summarize(events, ['/lidar/points', '/camera/image/compressed'], 2.)
    assert report['topics']['/lidar/points']['nonincreasing_stamps'] == 1
    assert report['camera_lidar_stamp_proximity']['within_100ms_fraction'] == .5
    assert not report['camera_lidar_stamp_proximity']['calibration_verified']


def test_json_nonfinite_values_are_explicitly_unknown():
    assert audit.finite_json(dict(x=float('nan'), values=[float('inf'), 1.])) == dict(x=None, values=[None, 1.])
