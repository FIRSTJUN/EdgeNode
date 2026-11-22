"""Offline statistics tests, no ROS or driving."""
import csv
import importlib.util
import json
from pathlib import Path

spec = importlib.util.spec_from_file_location('analyze_steering',Path(__file__).with_name('analyze_steering.py'))
m = importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def test_native_sign_changes_deadband_and_rate_units():
    result = m.steering_metrics([(0.,.2),(.1,-.2),(.2,.001),(.3,.2)])
    assert result['direction_changes'] == 2
    assert result['max_rate_per_s'] == 4
    assert result['peak_to_peak'] == .4


def test_unknown_data_and_gaps_cannot_create_fake_oscillation():
    result = m.steering_metrics([(0.,.2),(.1,float('nan')),(2.,-.2)])
    assert result['direction_changes'] == 0
    assert result['max_rate_per_s'] is None


def test_native_30hz_commands_detect_oscillation_missed_by_aligned_csv(tmp_path):
    rows = [dict(t_s=.0,drive_status='ACTIVE',target_speed_kmh=10,front_steer=.2),
            dict(t_s=.1,drive_status='ACTIVE',target_speed_kmh=10,front_steer=.2)]
    with (tmp_path/'aligned.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    events = [dict(t_s=0.,topic='/planning/drive_status',message=dict(data='ACTIVE')),
              dict(t_s=0.,topic='/planning/target_speed',message=dict(data=10))]
    events += [dict(t_s=i/30,topic='/ctrl_cmd',message=dict(front_steer=v)) for i,v in enumerate((.2,-.2,.2,-.2))]
    (tmp_path/'messages.jsonl').write_text('\n'.join(json.dumps(e) for e in events))
    result,_ = m.summarize(tmp_path)
    assert result['steering_source'] == 'native_ctrl_cmd'
    assert result['steering']['direction_changes'] == 3
    assert result['corner_profile_rows'] == 0
    assert result['first_observed_corner_reduction'] is None


def test_corner_braking_classification_does_not_confuse_low_cap_or_startup_slew():
    row = dict(corner_cruise_speed_kmh=1.,corner_max_drive_speed_kmh=50.,
               corner_global_target_speed_kmh=1.,corner_local_target_speed_kmh=1.,
               corner_target_speed_kmh=.1,corner_recommended_speed_kmh=1.)
    assert not m.corner_reduction(row)
    row.update(corner_cruise_speed_kmh=50.,corner_global_target_speed_kmh=50.,
               corner_local_target_speed_kmh=50.)
    assert not m.corner_reduction(row)
    row['corner_global_target_speed_kmh'] = 30.
    assert m.corner_reduction(row)


def test_phase_separates_true_corner_approach_and_uncapped_exit_without_tuning():
    profile = dict(status='VALID',cruise_speed_kmh=50.,max_drive_speed_kmh=50.,
                   global_target_speed_kmh=8.,local_target_speed_kmh=9.,limiting_path_distance_m=16.)
    assert m.speed_phase(profile) == 'corner_approach'
    profile['limiting_path_distance_m'] = 1.
    assert m.speed_phase(profile) == 'corner'
    profile.update(global_target_speed_kmh=50.,local_target_speed_kmh=50.)
    assert m.speed_phase(profile) == 'not_curvature_limited'
    # A low cruise cap is not classified as a curve.
    profile.update(cruise_speed_kmh=.8,global_target_speed_kmh=.8,local_target_speed_kmh=.8)
    assert m.speed_phase(profile) == 'not_curvature_limited'
    profile['status'] = 'INVALID'
    assert m.speed_phase(profile) == 'unknown'


def test_phase_does_not_infer_curve_from_stale_or_missing_profile():
    row = dict(corner_status='VALID',corner_cruise_speed_kmh=50.,corner_max_drive_speed_kmh=50.,
               corner_global_target_speed_kmh=8.,corner_local_target_speed_kmh=9.,
               corner_limiting_path_distance_m=16.,corner_profile_age_s=.6)
    assert m.row_phase(row) == 'unknown'
    row['corner_profile_age_s'] = .1
    assert m.row_phase(row) == 'corner_approach'
    assert m.speed_phase([]) == 'unknown'


def test_phase_saturation_uses_recorded_command_limit_instead_of_assuming_point7(tmp_path):
    row = dict(t_s=.1,drive_status='ACTIVE',target_speed_kmh=10,front_steer=.3)
    with (tmp_path/'aligned.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(row));writer.writeheader();writer.writerow(row)
    (tmp_path/'metadata.json').write_text(json.dumps(dict(parameters_before={
        '/control_node':dict(max_front_steer_normalized=.3)})))
    events = [dict(t_s=0.,topic='/planning/drive_status',message=dict(data='ACTIVE')),
              dict(t_s=0.,topic='/planning/target_speed',message=dict(data=10)),
              dict(t_s=.1,topic='/ctrl_cmd',message=dict(front_steer=.3))]
    (tmp_path/'messages.jsonl').write_text('\n'.join(json.dumps(e) for e in events))
    result,_ = m.summarize(tmp_path)
    assert result['phases']['unknown']['saturated_command_fraction'] == 1
    assert result['phases']['unknown']['command_limit_normalized'] == .3
