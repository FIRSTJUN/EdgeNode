#!/usr/bin/env python3
"""Extract immutable MORAI demo assets from the recorded successful runs."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import yaml


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/edgenode_planning'))

from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.lane_geometry import sample


B_EVIDENCE = ROOT / 'docs/validation/s4_b_evidence.json'
E_EVIDENCE = ROOT / 'docs/validation/s4_e_evidence.json'
D_SUMMARIES = (
    ROOT / 'local_data/s4_d_fixed_sensor_20261120/d100_shared_endpoint_motion_20261123_r31/verification_20261124/failure_cause_continuation_20261124/bounded_past_pose_r20_20261124/case1_r18_light_20261128_r11/summary.json',
    ROOT / 'local_data/s4_d_fixed_sensor_20261120/d100_shared_endpoint_motion_20261123_r31/verification_20261124/failure_cause_continuation_20261124/bounded_past_pose_r20_20261124/case2_r18_light_20261128_r6/summary.json',
    ROOT / 'local_data/s4_d_fixed_sensor_20261120/d100_shared_endpoint_motion_20261123_r31/verification_20261124/failure_cause_continuation_20261124/bounded_past_pose_r20_20261124/case3_r18_light_20261128_r8/summary.json',
)
F_SUMMARIES = (
    ROOT / 'local_data/s4_f_mixed_traffic_20261129/f_dynamic_mixed_r143_source_sigma_return_handoff/summary.json',
    ROOT / 'local_data/s4_f_mixed_traffic_20261129/f_dynamic_mixed_r144_return_handoff_observed/summary.json',
)


def read(path):
    return json.loads(path.read_text())


def digest(path):
    result = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            result.update(chunk)
    return result.hexdigest()


def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, sort_keys=True) + '\n')


def transform(planner, link, station, yaw_offset=0.0, lateral=0.0):
    position, tangent = sample(planner.links_by_id[link]['points'], station)
    position = (
        position[0] - lateral * tangent[1],
        position[1] + lateral * tangent[0],
        position[2],
    )
    return {
        'location': {'x': position[0], 'y': position[1], 'z': position[2] + .35},
        'rotation': {
            'z': math.degrees(math.atan2(tangent[1], tangent[0])) + yaw_offset,
        },
    }


def selected_path(summary_path, output_dir, name):
    summary = read(summary_path)
    values = summary['candidate_and_selected_paths']
    if len(values) != 1:
        raise RuntimeError(f'{summary_path}: exactly one recorded selected path required')
    identifier, value = next(iter(values.items()))
    if value.get('kind') != 'avoidance_selected_path' or len(value.get('points', ())) < 2:
        raise RuntimeError(f'{summary_path}: recorded selected path unavailable')
    relative = Path('paths') / f'{name}.json'
    payload = {
        'schema_version': 1,
        'name': name,
        'source_summary': str(summary_path.relative_to(ROOT)),
        'source_summary_sha256': digest(summary_path),
        'selected_path_id': identifier,
        'kind': value['kind'],
        'recorded_stage': value['stage'],
        'recorded_t_s': value['t'],
        'points': value['points'],
    }
    write(output_dir / relative, payload)
    return str(relative), identifier


def phase_snapshot(row):
    values = row['values']
    ego = values['/ego_vehicle_status']
    debug = values['/planning/avoidance_debug']
    return {
        't_s': row['t'],
        'stage': debug['stage'],
        'reason': debug.get('reason', ''),
        'link': values['/planning/current_link'],
        'x': ego['x'],
        'y': ego['y'],
        'speed_kmh': ego['speed_kmh'],
        'target_speed_kmh': values['/planning/target_speed'],
    }


def import_static_capture(summary_path, samples_path, output_dir, actor_names):
    summary = read(summary_path)
    committed = sorted(
        ((value['t'], identifier, value) for identifier, value in
         summary['candidate_and_selected_paths'].items()
         if value.get('kind') == 'avoidance_selected_path'
         and value.get('stage') == 'AVOID_ENTRY'),
        key=lambda item: item[0],
    )
    if len(committed) != len(actor_names):
        raise RuntimeError(
            f'{summary_path}: {len(actor_names)} committed static paths required; '
            f'found {len(committed)}')

    transitions = []
    previous = None
    with samples_path.open() as stream:
        for line in stream:
            row = json.loads(line)
            stage = row['values']['/planning/avoidance_debug'].get('stage')
            if stage != previous:
                transitions.append(phase_snapshot(row))
                previous = stage
    groups = []
    active = None
    for transition in transitions:
        stage = transition['stage']
        if stage == 'DETECT':
            active = {'deceleration_start': transition}
        elif active is not None and stage == 'AVOID_ENTRY':
            active['avoidance_entry'] = transition
        elif active is not None and stage == 'RETURN':
            active['return_start'] = transition
        elif active is not None and stage == 'NORMAL':
            active['normal_reacceleration'] = transition
            groups.append(active)
            active = None
    if len(groups) != len(actor_names):
        raise RuntimeError(
            f'{samples_path}: {len(actor_names)} complete static phase groups required; '
            f'found {len(groups)}')

    summary_sha = digest(summary_path)
    maneuvers = []
    for name, phases, (_, identifier, value) in zip(actor_names, groups, committed):
        relative = Path('paths') / f'{name}.json'
        payload = {
            'schema_version': 1,
            'name': name,
            'source': 'MORAI_LIVE_V61_FIXED_PLACEMENT',
            'source_summary_sha256': summary_sha,
            'selected_path_id': identifier,
            'kind': value['kind'],
            'recorded_stage': value['stage'],
            'recorded_t_s': value['t'],
            'phase_positions': phases,
            'points': value['points'],
        }
        write(output_dir / relative, payload)
        maneuvers.append({
            'actor_name': name,
            'selected_path_file': str(relative),
            'selected_path_id': identifier,
            'phase_positions': phases,
        })

    record = {
        'schema_version': 1,
        'source_commit': summary['code_sha'],
        'source_summary_sha256': summary_sha,
        'source_samples_sha256': digest(samples_path),
        'runtime_planning_sha256': summary['runtime_implementation_sha256'],
        'runtime_perception_sha256': summary['runtime_perception_implementation_sha256'],
        'trial_spec': summary['trial_spec'],
        'execution_argv_without_rosbag': summary['execution_argv'],
        'success': summary['success'],
        'phases': summary['phases'],
        'peak_speed_kmh': summary['peak_speed_kmh'],
        'max_control_path_error_m': summary['max_control_path_error_m'],
        'autonomous_goal': summary['autonomous_goal'],
        'collision_messages': max(
            snapshot.get('values', {}).get('/collision_data', 0)
            for snapshot in (summary.get('preflight', {}), summary.get('final', {}))),
        'maneuvers': maneuvers,
    }
    relative = Path('source_records/v61_static_run.json')
    write(output_dir / relative, record)
    return record, str(relative)


def compact_b_case(case):
    return {
        key: case[key] for key in (
            'name', 'directory', 'summary_sha256', 'execution_argv', 'audit',
            'entry_commits', 'return_commits', 'natural_rejoins',
            'minimum_actual_actor_clearance_m', 'selected_speed_timeline',
        ) if key in case
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output-dir', type=Path,
                        default=ROOT / 'config/morai_fixed_demo')
    parser.add_argument('--static-summary', type=Path)
    parser.add_argument('--static-samples', type=Path)
    args = parser.parse_args()
    output_dir = args.output_dir.resolve()
    planner = DijkstraPlanner(str(ROOT / 'local_data/kcity_mgeo'))
    route_yaml = read_yaml = yaml.safe_load(
        (ROOT / 'local_data/kcity_routes/kcity_demo_route.yaml').read_text())
    route_start = read_yaml.get('start_link_id') or 'A219BS010380'
    waypoints = read_yaml['waypoint_node_ids']
    route = planner.plan_route(route_start, waypoints)
    global_path = {
        'schema_version': 1,
        'frame_id': 'map',
        'source': 'local_data/kcity_routes/kcity_demo_route.yaml',
        'start_link_id': route_start,
        'waypoint_node_ids': waypoints,
        'link_ids': route['link_ids'],
        'points': route['points'],
    }
    write(output_dir / 'global_path.json', global_path)

    static_specs = (
        ('static_1', 'A219BS010656', 16.0, 9.0, 0.0, .55),
        ('static_2', 'A219BS010404', 53.666, 19.154, -.288, 1.069),
        ('static_3', 'A219BS010632', 42.0, 0.0, 0.0, 1.0),
        ('static_4', 'A219BS010301', 50.0, 0.0, 0.0, 1.0),
    )
    static_actors = []
    for name, link, station, yaw, lateral, scale in static_specs:
        static_actors.append({
            'name': name,
            'model': '2014_Kia_K7',
            'link': link,
            'station_m': station,
            'yaw_offset_deg': yaw,
            'lateral_offset_m': lateral,
            'scale': scale,
            'speed_kmh': 0.0,
            'transform': transform(planner, link, station, yaw, lateral),
        })
    static_record_path = output_dir / 'source_records/v61_static_run.json'
    if bool(args.static_summary) != bool(args.static_samples):
        parser.error('--static-summary and --static-samples must be supplied together')
    if args.static_summary:
        static_record, static_record_relative = import_static_capture(
            args.static_summary.resolve(), args.static_samples.resolve(), output_dir,
            [actor['name'] for actor in static_actors])
    elif static_record_path.exists():
        static_record = read(static_record_path)
        static_record_relative = str(static_record_path.relative_to(output_dir))
    else:
        static_record = None
        static_record_relative = None

    dynamic_cases = []
    for number, path in enumerate(D_SUMMARIES, 1):
        summary = read(path)
        relative, identifier = selected_path(path, output_dir, f'd_case_{number}')
        dynamic_cases.append({
            'name': f'd_case_{number}',
            'source_commit': '3a3711b074049cb3751d82a648c1adb31ae55d26',
            'source_summary': str(path.relative_to(ROOT)),
            'source_summary_sha256': digest(path),
            'execution_argv': summary['execution_argv'],
            'trial_spec': summary['trial_spec'],
            'target': summary['target'],
            'obstacle_target': summary['obstacle_target'],
            'selected_path_file': relative,
            'selected_path_id': identifier,
            'success': summary['success'],
            'phases': summary['phases'],
            'peak_speed_kmh': summary['peak_speed_kmh'],
            'max_control_path_error_m': summary['max_control_path_error_m'],
        })

    mixed_cases = []
    for path in F_SUMMARIES:
        summary = read(path)
        name = path.parent.name
        relative, identifier = selected_path(path, output_dir, name)
        mixed_cases.append({
            'name': name,
            'source_commit': '29a218d524d7684d65c542f37ae9f692c00bb79c',
            'source_summary': str(path.relative_to(ROOT)),
            'source_summary_sha256': digest(path),
            'execution_argv': summary['execution_argv'],
            'trial_spec': summary['trial_spec'],
            'target': summary['target'],
            'obstacle_target': summary['obstacle_target'],
            'additional_obstacles': summary['additional_obstacles'],
            'phase_f_primary_staging_target': summary['phase_f_primary_staging_target'],
            'phase_f_primary_deployment': summary['phase_f_primary_deployment'],
            'selected_path_file': relative,
            'selected_path_id': identifier,
            'success': summary['success'],
            'phases': summary['phases'],
            'phase_f_proof': summary['phase_f_proof'],
            'peak_speed_kmh': summary['peak_speed_kmh'],
            'max_control_path_error_m': summary['max_control_path_error_m'],
        })

    b = read(B_EVIDENCE)
    e = read(E_EVIDENCE)
    manifest = {
        'schema_version': 1,
        'mode': 'FIXED_RECORDED_MORAI_DEMO',
        'baseline': {
            'last_restore_commit': '953b0a1cf2335d2f273bd68365b2c3142cb4ae53',
            'source_commit': 'bfb23a1b592f306f85920bd5f73328e7254774ca',
            'control_preservation_commit': '534dd5f5439be39fde49ee56c0c775452cc14bc3',
            'tree': 'e88fc34b1073ef7d8351de6fb5648fd321420276',
        },
        'speed_policy_kmh': {
            'normal': 60.0,
            'sharp_curve': 30.0,
            'static_avoidance': 20.0,
            'dynamic_overtake': 30.0,
            'rear_traffic_maximum': 60.0,
        },
        'approach_longitudinal_policy': {
            'deceleration_mps2': 2.0,
            'reaction_time_s': 0.6,
            'source': 'config/s4_d/planning_optimized_af.yaml',
        },
        'dynamic_return_required_gap_m': 8.0,
        'ego_start': {
            'link': route_start,
            'station_m': .5,
            'transform': transform(planner, route_start, .5),
        },
        'global_path_file': 'global_path.json',
        'static_full_v61': {
            'source_commit': '29eef7ed2eb04d592521367b9ca90aaa004763b0',
            'source_evidence': 'docs/validation/s4_v61_evidence.json',
            'execution_profile': {
                'command_delay_s': 0.1,
                'control_horizon_m': 20.0,
                'source': 'config/s4_v61/planning_10.yaml@29eef7ed',
            },
            'actors': static_actors,
            'recorded_selected_paths_available': static_record is not None,
            'recorded_run_file': static_record_relative,
            'recorded_speed_kmh': 10.0,
            'demo_target_speed_kmh': 20.0,
            'maneuvers': static_record['maneuvers'] if static_record else [],
        },
        'phase_b_successes': {
            'source_evidence': str(B_EVIDENCE.relative_to(ROOT)),
            'source_evidence_sha256': digest(B_EVIDENCE),
            'cases': [compact_b_case(case) for case in b['cases']],
        },
        'phase_e_successes': {
            'source_commit': '9c71682b8ea16fe228d84df2a5b11cd1f49e8983',
            'source_evidence': str(E_EVIDENCE.relative_to(ROOT)),
            'source_evidence_sha256': digest(E_EVIDENCE),
            'runs': e['runs'],
            'unrecorded_fields': [
                'link', 'npc_model', 'yaw_offset_deg', 'lateral_offset_m',
                'scale', 'selected_path',
            ],
        },
        'phase_d_successes': dynamic_cases,
        'phase_f_successes': mixed_cases,
        'final_combined_demo': {
            'static_actor_names': ['static_1', 'static_2', 'static_3'],
            'dynamic_scenario': mixed_cases[-1]['name'],
            'excluded_static_actor': {
                'name': 'static_4',
                'reason': (
                    'Its A219BS010301:50 placement is 5 m from the recorded Phase F '
                    'additional-NPC staging point A219BS010312:80. It remains in the '
                    'standalone static scenario and is not moved or approximated.'
                ),
            },
            'route_start_link_id': route_start,
            'route_waypoint_node_ids': waypoints,
            'goal_node_id': waypoints[-1],
            'phase_f_deployment_gap_m': 90.0,
        },
        'native_morai_scenario': {
            'sdk_save_supported': False,
            'sdk_available_operation': 'morai_sim_api.scenario.Scenario.LoadMoraiScenario',
            'reproduction_source': 'This manifest plus tools/morai_fixed_demo.py',
        },
    }
    write(output_dir / 'scenario_manifest.json', manifest)
    print(json.dumps({
        'output_dir': str(output_dir),
        'global_path_points': len(global_path['points']),
        'static_actors': len(static_actors),
        'dynamic_paths': len(dynamic_cases),
        'mixed_paths': len(mixed_cases),
    }))


if __name__ == '__main__':
    main()
