"""Pure offline checks of alignment and geometry; no ROS initialized."""
import importlib.util
import math
from pathlib import Path

spec = importlib.util.spec_from_file_location('drive_diagnostics',
    Path(__file__).with_name('drive_diagnostics.py'))
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


def inputs():
    latest = {topic: (0.9, {'data': value}) for topic, value in {
        '/localization/gps_speed': 0.25, '/planning/target_speed': 1.0,
        '/planning/map_match_status': 'MATCHED'}.items()}
    latest.update({
        '/localization/odometry': (0.9, {'header': {'frame_id': 'map'},
            'pose': {'pose': {'position': {'x': 1.0, 'y': 0.5},
                            'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1}}}}),
        '/planning/local_path': (0.9, {'header': {'frame_id': 'map'},
                                      'points': [[0, 0, 0], [10, 0, 0]]}),
        '/Imu': (0.9, {}), '/gps': (0.9, {}),
        '/ctrl_cmd': (0.9, {'accel': 0.0, 'brake': 0.8, 'front_steer': 0.0}),
    })
    return latest


def test_geometry_conversion_and_no_fabricated_direction_at_rest():
    row = m.aligned_row(inputs(), 1.0, {'/control_node': {'speed_source': 'gps'}})
    assert row['path_distance_m'] == 0.5
    assert row['heading_error_deg'] == 0.0
    assert row['gps_speed_kmh'] == 0.9
    assert math.isclose(row['speed_error_kmh'], 0.1)
    assert 'travel_heading_deg' not in row
    assert row['safe_stop_pattern_observed'] == 1


def test_path_safety_source_and_receipt_times_are_independent():
    import json
    latest=inputs()
    safety=dict(status='PATH_CLEAR',clearance_qualified=True,stamp_s=100.,
                valid_until_s=100.5,route_id='synthetic',local_path_hash='synthetic')
    latest['/planning/driving_path_safety']=(.9,{'data':json.dumps(safety)})
    row=m.aligned_row(latest,1.,{},ros_now_s=100.2)
    assert row['driving_path_source_current']
    assert math.isclose(row['driving_path_safety_age_s'],.1)
    assert not m.aligned_row(latest,1.,{},ros_now_s=101.)['driving_path_source_current']
    assert not m.aligned_row(latest,1.,{})['driving_path_source_current']
    latest['/planning/driving_path_safety']=(.9,{'data':'[]'})
    assert m.aligned_row(latest,1.,{},ros_now_s=100.2)['driving_path_status']=='PATH_UNKNOWN'


def test_old_data_keeps_age_and_inferred_stop_not_claim_of_actuation():
    row = m.aligned_row(inputs(), 2.0, {'/control_node': {'speed_source': 'gps'}})
    assert row['odom_age_s'] == 1.1
    assert 'odom_missing_or_stale' in row['inferred_stop_reasons']
    assert row['safe_stop_pattern_observed'] == 0  # old command is not evidence
    assert row['inferred_stop_without_stop_pattern'] == 0  # unknown, not proof of violation


def test_frame_mismatch_does_not_compare_incompatible_coordinates():
    latest = inputs()
    latest['/planning/local_path'][1]['header']['frame_id'] = 'odom'
    row = m.aligned_row(latest, 1.0, {})
    assert row['frames_match'] == 0
    assert 'path_distance_m' not in row


def test_low_speed_bearing_uses_long_window_and_wrapped_yaw_delta():
    previous = {'t_s': 0.9, 'yaw_deg': 179.0, 'x_m': 0.99, 'y_m': 0.5}
    reference = {'t_s': 0, 'x_m': 0.8, 'y_m': 0.5}
    latest = inputs()
    q = latest['/localization/odometry'][1]['pose']['pose']['orientation']
    q.update(z=math.sin(math.radians(-179)/2), w=math.cos(math.radians(-179)/2))
    row = m.aligned_row(latest, 1, {}, previous, reference)
    assert math.isclose(row['yaw_rate_deg_s'], 20.0)
    assert row['travel_heading_deg'] == 0.0
    assert row['bearing_window_s'] == 1


def test_nonfinite_and_zero_quaternion_are_not_valid_measurements():
    assert m.yaw_of({'x': 0, 'y': 0, 'z': 0, 'w': 0}) is None
    assert m.projection([[0, 0, 0], [math.nan, 1, 0]], 0, 0) is None
    assert m.clean({'a': math.nan}) == {'a': 'nan'}


def test_excessive_path_error_is_reported():
    latest = inputs()
    latest['/localization/odometry'][1]['pose']['pose']['position']['y'] = 3
    row = m.aligned_row(latest, 1, {})
    assert row['path_distance_m'] == 3
    assert 'path_error_limit' in row['inferred_stop_reasons']


def test_preparation_fails_on_high_speed_cap_even_with_fresh_matched_data():
    row = m.aligned_row(inputs(), 1, {'/planning_node': {
        'enable_drive': False, 'max_drive_speed_kmh': 50.0}})
    assert row['trial_preparation_checks_pass'] == 0
    row = m.aligned_row(inputs(), 1, {'/planning_node': {
        'enable_drive': False, 'max_drive_speed_kmh': 1.0}})
    assert row['trial_preparation_checks_pass'] == 1


def test_parameter_events_update_only_observed_parameters():
    parameters = {'/planning_node': {'enable_drive': False}}
    m.apply_parameter_event(parameters, {'node': '/planning_node', 'changed_parameters': [
        {'name': 'max_drive_speed_kmh', 'value': {'type': 3, 'double_value': 1.0}}]})
    assert parameters['/planning_node']['max_drive_speed_kmh'] == 1.0
    assert parameters['/planning_node']['enable_drive'] is False


def test_offline_alignment_never_uses_future_samples(tmp_path):
    import json
    directory = tmp_path
    (directory/'metadata.json').write_text(json.dumps({'duration_s': 0.4,
        'parameters_before': {}, 'message_counts': {'/localization/gps_speed': 1}}))
    (directory/'paths.jsonl').write_text('')
    (directory/'messages.jsonl').write_text(json.dumps({'t_s': 0.25,
        'topic': '/localization/gps_speed', 'message': {'data': 1.0}})+'\n')
    original = m.plot
    m.plot = lambda *args: None
    try:
        m.analyze(directory)
    finally:
        m.plot = original
    import csv
    rows = list(csv.DictReader((directory/'aligned.csv').open()))
    assert all(not r['gps_speed_mps'] for r in rows if float(r['t_s']) < 0.25)
    assert next(r for r in rows if float(r['t_s']) > 0.25)['gps_speed_kmh'] == '3.6'


def test_near_global_route_but_trimmed_local_route_ahead_is_distinguished():
    latest = inputs()
    latest['/planning/global_path'] = (0.9, {'header': {'frame_id': 'map'},
        'points': [[0, 0, 0], [100, 0, 0]]})
    latest['/planning/local_path'][1]['points'] = [[20.55, 0.5, 0], [40, 0.5, 0]]
    row = m.aligned_row(latest, 1, {})
    assert row['global_path_distance_m'] == 0.5
    assert row['path_distance_m'] == pytest_approx(19.55)
    assert row['local_start_forward_m'] == pytest_approx(19.55)
    assert row['local_start_left_m'] == 0
    assert 'path_error_limit' in row['inferred_stop_reasons']


def pytest_approx(value):
    import pytest
    return pytest.approx(value)


def test_raw_speed_peak_between_csv_ticks_is_not_lost(tmp_path):
    import json
    (tmp_path/'metadata.json').write_text(json.dumps({'duration_s': 0.4,
        'parameters_before': {}, 'message_counts': {'/ego_vehicle_status': 3}}))
    (tmp_path/'paths.jsonl').write_text('')
    samples = [{'t_s': t, 'topic': '/ego_vehicle_status', 'message': {
        'velocity': {'x': speed/3.6, 'y': 0.0, 'z': 0.0}}}
        for t, speed in [(0.05, 1.0305), (0.12, 1.0451), (0.19, 0.2)]]
    (tmp_path/'messages.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in samples))
    plot = m.plot; m.plot = lambda *args: None
    try:
        m.analyze(tmp_path)
    finally:
        m.plot = plot
    summary = json.loads((tmp_path/'summary.json').read_text())
    assert math.isclose(summary['max_raw_ego_speed_kmh'], 1.0451)
    assert math.isclose(summary['max_ego_speed_kmh'], 1.0451)
    assert math.isclose(summary['max_aligned_ego_speed_kmh'], 1.0305)


def test_preparation_log_distinguishes_existing_requested_and_measured_limits():
    message = m.preparation_message(1.0, .8, 1.0)
    assert 'current_planning_cap_kmh=1.0' in message
    assert 'requested_target_cap_kmh=0.8' in message
    assert 'measured_abort_limit_kmh=1.0' in message
    assert 'after preflight and readback' in message


def test_stop_events_separate_command_speed_and_later_disable():
    assert m.stop_transition('/planning/target_speed', {'data': .8}, {'data': 0.0}) == 'planning_target_became_zero'
    assert m.stop_transition('/ctrl_cmd', {'accel': .1, 'brake': 0, 'front_steer': .2},
        {'accel': 0.0, 'brake': .8, 'front_steer': 0.0}) == 'control_stop_command_observed'
    assert m.stop_transition('/localization/gps_speed', {'data': .1}, {'data': 0.0}) == 'measured_speed_below_0_1_kmh'
    change = {'node': '/planning_node', 'changed_parameters': [
        {'name': 'enable_drive', 'value': {'type': 1, 'bool_value': False}}]}
    assert m.stop_transition('/parameter_events', {'enable_drive': True}, change) == 'enable_drive_became_false_actor_unknown'
    assert m.stop_transition('/parameter_events', {'enable_drive': False}, change) is None


def test_no_physical_stop_event_is_fabricated_for_missing_or_bad_speed():
    assert m.stop_transition('/localization/gps_speed', {'data': .2}, {'data': float('nan')}) is None
    assert m.stop_transition('/ego_vehicle_status', {'velocity': {'x': .1, 'y': 0, 'z': 0}}, {}) is None
    assert m.stop_transition('/localization/gps_speed', None, {'data': 0.0}) is None


def test_corner_profile_alignment_retains_constraint_and_age_without_changing_commands():
    import json
    latest = inputs()
    baseline = m.aligned_row(latest,1.,{})
    latest['/planning/corner_speed_profile'] = (.9,dict(data=json.dumps(dict(
        target_speed_kmh=20.,limiting_source='global',limiting_path_distance_m=45.))))
    row = m.aligned_row(latest,1.,{})
    assert math.isclose(row['corner_profile_age_s'],.1)
    assert row['corner_limiting_source'] == 'global'
    assert row['corner_limiting_path_distance_m'] == 45
    assert row['front_steer'] == baseline['front_steer']
    assert row['target_speed_kmh'] == baseline['target_speed_kmh']
    latest['/planning/corner_speed_profile'] = (.9,dict(data='bad JSON'))
    assert m.aligned_row(latest,1.,{})['corner_profile_invalid'] == 1


def test_reset_recording_compares_gps_only_position_with_ekf_and_preserves_frames():
    latest=inputs()
    latest['/localization/gps_odometry']=(.9,dict(header=dict(frame_id='map'),
        pose=dict(pose=dict(position=dict(x=4.,y=.5)))))
    row=m.aligned_row(latest,1.,{})
    assert row['gps_ekf_distance_m']==3.
    assert math.isclose(row['gps_odom_age_s'],.1)
    latest['/localization/gps_odometry'][1]['header']['frame_id']='other'
    assert 'gps_ekf_distance_m' not in m.aligned_row(latest,1.,{})


def test_passive_observe_cannot_use_runner_and_does_not_weaken_record_preflight():
    import pytest
    m.validate_record_start('observe',True,False)
    m.validate_record_start('observe',None,False)
    with pytest.raises(ValueError):m.validate_record_start('observe',True,True)
    for mode in ('record','run-test'):
        with pytest.raises(ValueError):m.validate_record_start(mode,True,False)
        m.validate_record_start(mode,False,mode=='run-test')
