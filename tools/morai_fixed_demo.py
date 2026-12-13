#!/usr/bin/env python3
"""Load and run the recorded fixed MORAI demonstration scene.

The loader changes only actors owned by this demonstration (``fixed_demo_``
and the trial runner's ``s4_generalized_``/``s4_additional_`` IDs).  Ego is
positioned and driven by the existing ROS2 trial runner; this tool never uses
Actor.SetTransform to move Ego and never publishes a control command.
"""

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MANIFEST = ROOT / 'config/morai_fixed_demo/scenario_manifest.json'
sys.path[:0] = [str(ROOT / 'tools'), '/tmp', '/tmp/edgenode_morai_grpc']

from edgenode_morai_grpc_client import call


def actor_info(name):
    return {'id': {'value': f'fixed_demo_{name}'},
            'object_type': 'OBJECT_TYPE_VEHICLE'}


def all_states():
    result = call('actor.Actor', 'GetAllActorsState',
                  {'vehicle': True, 'pedestrian': True, 'obstacle': True})
    return result.get('states', [])


def require_success(reply, operation):
    if reply.get('status') != 'STATUS_CODE_SUCCESS':
        raise RuntimeError(f'{operation} failed: {reply}')
    return reply


def destroy_owned():
    removed = []
    for state in all_states():
        identifier = state['actor_info']['id']['value']
        if not identifier.startswith(
                ('fixed_demo_', 's4_generalized_', 's4_additional_')):
            continue
        reply = call('actor.Actor', 'DestroyActor', state['actor_info'])
        require_success(reply, f'destroy {identifier}')
        removed.append(identifier)
    return removed


def selected_static_actors(manifest, profile):
    actors = manifest['static_full_v61']['actors']
    if profile == 'static-full':
        return actors
    if profile == 'combined':
        names = set(manifest['final_combined_demo']['static_actor_names'])
        return [actor for actor in actors if actor['name'] in names]
    raise ValueError(profile)


def prepare(manifest, profile):
    removed = destroy_owned()
    actors = selected_static_actors(manifest, profile)
    existing = [state for state in all_states()
                if state['actor_info']['id']['value'] != 'Ego']
    created = []
    try:
        for specification in actors:
            target = specification['transform']['location']
            for state in existing:
                location = state['transform']['location']
                if math.hypot(location['x'] - target['x'],
                              location['y'] - target['y']) < 8.0:
                    raise RuntimeError(
                        f"{specification['name']} overlaps existing actor "
                        f"{state['actor_info']['id']['value']}")
            info = actor_info(specification['name'])
            reply = call('actor.Actor', 'SpawnVehicle', {
                'spawn_info': {
                    'actor_info': info,
                    'transform': specification['transform'],
                    'model_name': specification['model'],
                    'label': 'fixed recorded MORAI demonstration',
                },
                'velocity': 0.0,
                'pause': True,
            })
            require_success(reply, f"spawn {specification['name']}")
            created.append(info)
            scale = float(specification['scale'])
            require_success(call('actor.Actor', 'SetScale', {
                'actor_info': info,
                'scale': {'x': scale, 'y': scale, 'z': scale},
            }), f"scale {specification['name']}")
            require_success(call('actor.Actor', 'SetVelocity', {
                'actor_info': info, 'velocity': 0.0,
            }), f"stop {specification['name']}")
            # Static demonstration vehicles remain simulator-paused.  Merely
            # setting velocity to zero is insufficient: MORAI NPC AI can
            # otherwise apply throttle and leave the recorded placement.
            state = call('actor.Actor', 'GetActorState', info)
            actual = state['transform']['location']
            error = math.hypot(actual['x'] - target['x'],
                               actual['y'] - target['y'])
            if error > 0.5:
                raise RuntimeError(
                    f"{specification['name']} placement error {error:.3f} m")
            created[-1] = {
                'name': specification['name'],
                'actor_info': info,
                'model': specification['model'],
                'scale': scale,
                'target': specification['transform'],
                'actual': state,
                'position_error_m': error,
            }
            existing.append(state)
    except Exception:
        for item in created:
            info = item.get('actor_info', item)
            try:
                call('actor.Actor', 'DestroyActor', info)
            except Exception:
                pass
        raise
    return {'profile': profile, 'removed_previous_owned_actors': removed,
            'actors': created}


def status(manifest, profile):
    expected = {f"fixed_demo_{actor['name']}": actor
                for actor in selected_static_actors(manifest, profile)}
    values = []
    for state in all_states():
        identifier = state['actor_info']['id']['value']
        if identifier not in expected:
            continue
        target = expected[identifier]['transform']['location']
        actual = state['transform']['location']
        values.append({
            'name': expected[identifier]['name'],
            'actor_info': state['actor_info'],
            'state': state,
            'position_error_m': math.hypot(
                actual['x'] - target['x'], actual['y'] - target['y']),
        })
    return {'profile': profile, 'ready': len(values) == len(expected) and
            all(item['position_error_m'] <= 0.5 for item in values),
            'actors': values, 'expected_count': len(expected)}


def combined_argv(manifest, output):
    selected_name = manifest['final_combined_demo']['dynamic_scenario']
    scenario = next(item for item in manifest['phase_f_successes']
                    if item['name'] == selected_name)
    spec = scenario['trial_spec']
    return [
        sys.executable, '-u', str(ROOT / 'tools/s4_d_morai_overtake_trial.py'),
        '--link', manifest['ego_start']['link'],
        '--start', str(manifest['ego_start']['station_m']),
        '--obstacle', str(spec['obstacle_m']),
        '--obstacle-link', spec['obstacle_link'],
        '--obstacle-yaw-deg', str(spec['obstacle_yaw_deg']),
        '--obstacle-lateral-m', str(spec['obstacle_lateral_m']),
        '--obstacle-scale', str(spec['obstacle_scale']),
        '--npc-model', spec['npc_model'],
        '--actor-motion-kmh', str(spec['actor_motion_kmh']),
        '--phase-f-primary-staging', spec['phase_f_primary_staging'],
        '--phase-f-deployment-gap-m',
        str(manifest['final_combined_demo']['phase_f_deployment_gap_m']),
        '--additional-obstacle', spec['additional_obstacles'][0],
        '--additional-motion-kmh', str(spec['additional_motion_kmh'][0]),
        '--approach-speed-kmh',
        str(manifest['speed_policy_kmh']['normal']),
        '--normal-speed-floor-kmh', str(spec['normal_speed_floor_kmh']),
        '--normal-resume-seconds', str(spec['normal_resume_seconds']),
        '--seconds', '900', '--tracking-only-seconds', '900',
        '--output', str(output), '--tracking-ego-drive',
        '--verify-actual-actuator', '--phase-f-mixed-traffic',
        '--fixed-static-episodes', '--prepare-before-spawn',
        '--autonomous-goal', '--minimal-evidence',
    ]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, default=DEFAULT_MANIFEST)
    subparsers = parser.add_subparsers(dest='command', required=True)
    for name in ('prepare', 'status'):
        command = subparsers.add_parser(name)
        command.add_argument('--profile', choices=('static-full', 'combined'),
                             default='combined')
    subparsers.add_parser('cleanup')
    run = subparsers.add_parser('run-combined')
    run.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    manifest_path = args.manifest.resolve()
    manifest = json.loads(manifest_path.read_text())
    if args.command == 'cleanup':
        print(json.dumps({'removed': destroy_owned()}, indent=2))
        return 0
    if args.command == 'prepare':
        result = prepare(manifest, args.profile)
        print(json.dumps(result, indent=2))
        return 0
    if args.command == 'status':
        result = status(manifest, args.profile)
        print(json.dumps(result, indent=2))
        return 0 if result['ready'] else 1
    output = args.output.resolve()
    if output.exists():
        raise RuntimeError(f'output already exists: {output}')
    scene = prepare(manifest, 'combined')
    argv = combined_argv(manifest, output)
    print(json.dumps({'scene': scene, 'execution_argv': argv}, indent=2),
          flush=True)
    return subprocess.run(argv, cwd=ROOT).returncode


if __name__ == '__main__':
    raise SystemExit(main())
