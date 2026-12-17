#!/usr/bin/env python3
import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CONFIG = json.loads((ROOT / 'scenario.json').read_text())
sys.path.extend(['/tmp/edgenode_morai_grpc', '/tmp'])
from edgenode_morai_grpc_client import call


def actor_info(actor_id, object_type):
    return {'id': {'value': actor_id}, 'object_type': object_type}


def inventory():
    states = call('actor.Actor', 'GetAllActorsState', {
        'vehicle': True, 'pedestrian': True, 'obstacle': True})
    return {state['actor_info']['id']['value']: state
            for state in states.get('states', [])}


def distance_xy(state, spec):
    location = state['transform']['location']
    return math.hypot(location['x'] - spec['x'], location['y'] - spec['y'])


def obstacle_distance_xy(state, spec):
    current = state['transform']['location']
    saved = spec['transform']['location']
    return math.hypot(current['x'] - saved['x'], current['y'] - saved['y'])


def obstacle_distance_xyz(state, spec):
    current = state['transform']['location']
    saved = spec['transform']['location']
    return math.sqrt(sum((float(current.get(key, 0.0)) -
                          float(saved.get(key, 0.0))) ** 2
                         for key in ('x', 'y', 'z')))


def freeze_obstacle(actor_id, transform=None):
    info = actor_info(actor_id, 'OBJECT_TYPE_OBSTACLE')
    replies = {
        'physics_off_pre': call('actor.Actor', 'SetPhysics', {
            'actor_info': info, 'enable': False,
        }),
    }
    if transform is not None:
        replies['transform_restore'] = call('actor.Actor', 'SetTransform', {
            'actor_info': info, 'transform': transform,
        })
    replies['physics_off_post'] = call('actor.Actor', 'SetPhysics', {
        'actor_info': info, 'enable': False,
    })
    replies['pause_best_effort'] = call('actor.Actor', 'SetPause', {
        'actor_info': info, 'enable': True,
    })
    for name, reply in replies.items():
        if name == 'pause_best_effort':
            continue
        if reply.get('status') != 'STATUS_CODE_SUCCESS':
            raise RuntimeError(actor_id + ' ' + name + ' failed: ' + str(reply))
    return replies


# K-CITY: static obstacle verification v1
def _kcity_read_static_target(spec):
    """Reuse only one verified obstacle. Empty or ambiguous inventories are unsafe."""
    raw = call('actor.Actor', 'GetAllActorsState',
               {'vehicle': True, 'pedestrian': True, 'obstacle': True})
    rows = raw.get('states') if isinstance(raw, dict) else None
    if not isinstance(rows, list) or not rows:
        raise RuntimeError('ActorState 목록 없음')
    wanted = str(spec['actor_id'])
    ids = set()
    nearby = []
    for row in rows:
        info = row['actor_info']
        oid = info['id']['value']
        if oid is None or not str(oid) or str(oid) in ids:
            raise RuntimeError('빈 ID 또는 중복 ID: ' + repr(oid))
        ids.add(str(oid))
        dist = obstacle_distance_xy(row, spec)
        if not math.isfinite(dist):
            raise RuntimeError('잘못된 위치: ' + str(oid))
        if dist < 0.50:
            nearby.append((oid, info, dist))
        elif str(oid) == wanted:
            raise RuntimeError(f'요청 ID {oid}가 다른 위치에 있음: {dist:.3f}m')
    if 'Ego' not in ids:
        raise RuntimeError('Ego가 없는 불완전한 장면')
    if not nearby:
        return None
    if len(nearby) != 1:
        raise RuntimeError('위치 중복: ' + repr([(i, round(d, 3)) for i, _, d in nearby]))
    oid, info, dist = nearby[0]
    model = call('actor.Actor', 'GetOptionName', info).get('value')
    distance_3d = obstacle_distance_xyz(next(
        row for row in rows if row['actor_info']['id']['value'] == oid), spec)
    if (info.get('object_type') != 'OBJECT_TYPE_OBSTACLE'
            or model != spec['model_name'] or distance_3d > 0.10):
        raise RuntimeError(f'점유 ID={oid} 종류={info.get("object_type")} '
                           f'모델={model!r} XY오차={dist:.3f}m '
                           f'XYZ오차={distance_3d:.3f}m')
    return oid


def ensure_static_obstacle(spec, states):
    """One request at most. Only state queries may be repeated."""
    import time as _clock
    wanted = spec['actor_id']
    point = spec['transform']['location']
    desc = (f"ID={wanted} 모델={spec['model_name']} "
            f"XY=({point['x']:.4f}, {point['y']:.4f})")
    result = {'status': 'EXISTING_EXACT', 'model_name': spec['model_name']}
    try:
        verified = _kcity_read_static_target(spec)
    except Exception as error:
        existing = states.get(wanted)
        if (existing is None or
                existing['actor_info'].get('object_type') !=
                'OBJECT_TYPE_OBSTACLE' or
                obstacle_distance_xy(existing, spec) > 0.10 or
                call('actor.Actor', 'GetOptionName',
                     existing['actor_info']).get('value') != spec['model_name']):
            raise RuntimeError(f'[배치 전 확인] {desc} / {error}') from error
        result = {
            'status': 'EXISTING_3D_POSITION_RESTORED',
            'restore_replies': freeze_obstacle(
                wanted, spec['transform']),
        }
        verified = _kcity_read_static_target(spec)

    if verified is None:
        if any(str(i) == str(wanted) for i in states):
            raise RuntimeError(f'[{desc}] 직전 목록과 현재 목록의 ID 불일치')
        print('[생성 요청]', desc, flush=True)
        try:
            result = _kcity_original_static_obstacle(spec, states)
        except Exception as error:
            result = {'first_check': str(error)}
        deadline = _clock.monotonic() + 2.0
        while True:
            try:
                verified = _kcity_read_static_target(spec)
                detail = '목표점 반경 0.50m 내 객체가 없음'
            except Exception as error:
                detail = str(error)
            if verified is not None:
                break
            if _clock.monotonic() >= deadline:
                raise RuntimeError(f'[배치 미확인] {desc} / {detail} / '
                                   f'최초 결과={result!r} / 중복 요청하지 않음')
            _clock.sleep(0.1)

    if verified != wanted:
        for other in CONFIG.get('static_obstacles', []):
            if other is not spec and str(other['actor_id']) == str(verified):
                raise RuntimeError(f'다른 고정 물체와 ID 충돌: {verified}')
        # main() rechecks the very same dict after spawning all actors.
        # Only this process sees the resolved ID. Do not edit scenario.json.
        spec['actor_id'] = verified
    if 'physics_off_reply' not in result and 'restore_replies' not in result:
        result['physics_off_reply'] = freeze_obstacle(
            verified, spec['transform'])
    print(f'[배치 확인] {desc} / 실제 ID={verified}', flush=True)
    return dict(result, requested_id=wanted, verified_id=verified)


def _kcity_original_static_obstacle(spec, states):
    actor_id = spec['actor_id']
    if actor_id in states:
        state = states[actor_id]
        if state['actor_info']['object_type'] != 'OBJECT_TYPE_OBSTACLE':
            raise RuntimeError(actor_id + ' is not an obstacle')
        if obstacle_distance_xy(state, spec) > 0.10:
            raise RuntimeError(actor_id + ' exists at another location')
        model = call('actor.Actor', 'GetOptionName', state['actor_info']).get('value')
        if model != spec['model_name']:
            raise RuntimeError(actor_id + ' model mismatch: ' + str(model))
        return {'status': 'EXISTING_EXACT', 'model_name': model}
    target = spec['transform']['location']
    for state in states.values():
        location = state['transform']['location']
        if math.hypot(location['x'] - target['x'],
                      location['y'] - target['y']) < 0.50:
            raise RuntimeError(actor_id + ' target is occupied')
    request = {
        'spawn_info': {
            'actor_info': actor_info(actor_id, 'OBJECT_TYPE_OBSTACLE'),
            'transform': spec['transform'],
            'model_name': spec['model_name'],
            'label': actor_id
        },
        'scale': spec['scale']
    }
    reply = call('actor.Actor', 'SpawnObstacle', request)
    physics_off_reply = freeze_obstacle(actor_id, spec['transform'])
    observed = inventory().get(actor_id)
    if observed is None or obstacle_distance_xy(observed, spec) > 0.10:
        raise RuntimeError('SpawnObstacle failed: ' + str(reply))
    model = call('actor.Actor', 'GetOptionName', observed['actor_info']).get('value')
    if model != spec['model_name']:
        raise RuntimeError(actor_id + ' spawned model mismatch: ' + str(model))
    return {'spawn_reply': reply, 'verified_model_name': model,
            'physics_off_reply': physics_off_reply}


def static_vehicle_transform(spec):
    return {
        'location': {key: spec[key] for key in ('x', 'y', 'z')},
        'rotation': {'z': spec['spawn_yaw_deg']},
    }


def freeze_vehicle(actor_id, spec=None):
    """Make a saved obstacle vehicle kinematic and leave Pause asserted last."""
    info = actor_info(actor_id, 'OBJECT_TYPE_VEHICLE')
    replies = {
        'pause_pre': call('actor.Actor', 'SetPause', {
            'actor_info': info, 'enable': True}),
        'velocity_0': call('actor.Actor', 'SetVelocity', {
            'actor_info': info, 'velocity': 0.0}),
        'speed_limit_0': call('actor.Actor', 'SetVehicleDynamicsSpeedLimit', {
            'actor_info': info,
            'speed_limiter': True,
            'speed_limit': 0.0,
            'reset': False
        }),
        'physics_off': call('actor.Actor', 'SetPhysics', {
            'actor_info': info, 'enable': False})
    }
    # MORAI returns an untyped "Unknown error" when AI is already disabled.
    # It is only a best-effort command; physical hold is proven by the state.
    replies['ai_off_best_effort'] = call('actor.Actor', 'SetAI', {
        'actor_info': info, 'enable': False})
    if spec is not None:
        replies['transform_restore'] = call('actor.Actor', 'SetTransform', {
            'actor_info': info,
            'transform': static_vehicle_transform(spec),
        })
    replies['pause_post'] = call('actor.Actor', 'SetPause', {
        'actor_info': info, 'enable': True})
    for name, reply in replies.items():
        if name == 'ai_off_best_effort':
            continue
        if reply.get('status') != 'STATUS_CODE_SUCCESS':
            raise RuntimeError(actor_id + ' ' + name + ' failed: ' + str(reply))
    return replies


def moving_vehicle_enabled():
    return os.environ.get('KCITY_DISABLE_OVERTAKE_VEHICLE', '0') != '1'


def moving_vehicle_info():
    spec = CONFIG['moving_overtake_vehicle']
    return actor_info(spec['actor_id'], 'OBJECT_TYPE_VEHICLE')


def moving_vehicle_distance_xy(state, point):
    location = state['transform']['location']
    return math.hypot(location['x'] - point['x'], location['y'] - point['y'])


def configure_moving_vehicle_waiting(actor_id):
    """Hold the routed NPC without disabling the AI needed by SetVehicleRoute."""
    info = actor_info(actor_id, 'OBJECT_TYPE_VEHICLE')
    replies = {
        'pause_pre': call('actor.Actor', 'SetPause', {
            'actor_info': info, 'enable': True}),
        'velocity_0': call('actor.Actor', 'SetVelocity', {
            'actor_info': info, 'velocity': 0.0}),
        'speed_limit_0': call('actor.Actor', 'SetVehicleDynamicsSpeedLimit', {
            'actor_info': info, 'speed_limiter': True,
            'speed_limit': 0.0, 'reset': False}),
        'physics_off': call('actor.Actor', 'SetPhysics', {
            'actor_info': info, 'enable': False}),
        'pause_post': call('actor.Actor', 'SetPause', {
            'actor_info': info, 'enable': True}),
    }
    for name, reply in replies.items():
        if reply.get('status') != 'STATUS_CODE_SUCCESS':
            raise RuntimeError(actor_id + ' ' + name + ' failed: ' + str(reply))
    return replies


def configure_moving_vehicle_route(actor_id):
    spec = CONFIG['moving_overtake_vehicle']
    info = actor_info(actor_id, 'OBJECT_TYPE_VEHICLE')
    deadline = time.monotonic() + 1.5
    current_link = None
    waypoint = None
    while True:
        state = call('actor.Actor', 'GetActorState', info)
        current = state.get('vehicle_state', {}).get('current_link_info', {})
        current_link = current.get('id', {}).get('value')
        waypoint = current.get('waypoint_idx')
        if current_link == spec['start_link_id'] and \
                isinstance(waypoint, int) and waypoint >= 0:
            break
        if time.monotonic() >= deadline:
            break
        time.sleep(0.05)
    route_links = spec['route_link_ids']
    if (current_link != spec['start_link_id'] or
            not isinstance(waypoint, int) or waypoint < 0 or
            not route_links or route_links[0] != current_link or
            route_links[-1] != spec['end_link_id']):
        raise RuntimeError(
            'moving vehicle route start mismatch: link=' + str(current_link) +
            ' waypoint=' + str(waypoint))
    map_links = json.loads((ROOT.parents[1] / 'kcity_mgeo' / 'link_set.json').read_text())
    final_link = next(link for link in map_links if link['idx'] == route_links[-1])
    final_waypoint = len(final_link['points']) - 1
    # A terminal waypoint of zero ends the native route at the lane seam,
    # before the scenario's independently controlled stopping position.
    request = {
        'actor_info': info,
        'decision_range': 10.0,
        'links': [
            {'id': {'value': link_id},
             'waypoint_idx': (final_waypoint if index == len(route_links) - 1
                              else waypoint if index == 0 else 0)}
            for index, link_id in enumerate(route_links)
        ],
    }
    reply = call('actor.Actor', 'SetVehicleRoute', request)
    if reply.get('status') != 'STATUS_CODE_SUCCESS':
        raise RuntimeError(actor_id + ' route setup failed: ' + str(reply))
    return {'reply': reply, 'current_link': current_link,
            'waypoint_idx': waypoint, 'route_link_ids': route_links}


def ensure_moving_vehicle(states, configure_existing=True):
    """Place the scenario-owned K7 at its saved start, paused for a new run."""
    spec = CONFIG['moving_overtake_vehicle']
    actor_id = spec['actor_id']
    start = spec['start']
    existing = states.get(actor_id)
    if existing is not None:
        if existing['actor_info']['object_type'] != 'OBJECT_TYPE_VEHICLE':
            raise RuntimeError(actor_id + ' is not a vehicle')
        model = call('actor.Actor', 'GetOptionName',
                     existing['actor_info']).get('value')
        if model != spec['model_name']:
            raise RuntimeError(actor_id + ' model mismatch: ' + str(model))
        link = existing.get('vehicle_state', {}).get('current_link_info', {})
        at_start = moving_vehicle_distance_xy(existing, start) <= 0.10
        if (at_start and link.get('id', {}).get('value') == spec['start_link_id']
                and isinstance(link.get('waypoint_idx'), int)):
            result = {'status': 'EXISTING_AT_START'}
            if configure_existing:
                result.update({
                    'status': 'EXISTING_AT_START_REFROZEN',
                    'waiting_replies': configure_moving_vehicle_waiting(actor_id),
                    'route_reply': configure_moving_vehicle_route(actor_id),
                })
            return result
        ego = states.get('Ego')
        if ego is not None:
            ego_location = ego['transform']['location']
            if min(math.hypot(ego_location['x'] - start['x'],
                              ego_location['y'] - start['y']),
                   moving_vehicle_distance_xy(ego, spec['end'])) < 120.0:
                raise RuntimeError(
                    actor_id + ' reset refused while Ego is near the segment')
        for state in states.values():
            if state['actor_info']['id']['value'] in (actor_id, 'Ego'):
                continue
            if moving_vehicle_distance_xy(state, start) < spec['start_clearance_m']:
                raise RuntimeError(actor_id + ' start is occupied')
        # SetTransform leaves the native AI attached to its final link.
        # Recreate only the verified, stopped scenario K7, far from Ego.
        if (ego is None or moving_vehicle_distance_xy(ego, existing['transform']['location']) < 120.
                or math.hypot(*(existing.get('velocity', {}).get(k, 0.)
                               for k in ('x', 'y', 'z'))) > .10):
            raise RuntimeError(actor_id + ' reset requires an isolated stopped vehicle')
        remove_disabled_moving_vehicle(states)
        states = inventory()
        if actor_id in states:
            raise RuntimeError(actor_id + ' removal not confirmed')
    for state in states.values():
        if moving_vehicle_distance_xy(state, start) < spec['start_clearance_m']:
            raise RuntimeError(actor_id + ' start is occupied')
    request = {
        'spawn_info': {
            'actor_info': moving_vehicle_info(),
            'transform': {
                'location': {key: start[key] for key in ('x', 'y', 'z')},
                'rotation': {'z': start['yaw_deg']},
            },
            'model_name': spec['model_name'],
            'label': actor_id,
        },
        'velocity': 0.0,
        'pause': True,
    }
    reply = call('actor.Actor', 'SpawnVehicle', request)
    if reply.get('status') != 'STATUS_CODE_SUCCESS':
        observed = inventory().get(actor_id)
        if observed is None or moving_vehicle_distance_xy(observed, start) > 0.10:
            raise RuntimeError('moving SpawnVehicle failed: ' + str(reply))
    time.sleep(0.25)
    return {'spawn_reply': reply,
            'waiting_replies': configure_moving_vehicle_waiting(actor_id),
            'route_reply': configure_moving_vehicle_route(actor_id)}


def remove_disabled_moving_vehicle(states):
    spec = CONFIG['moving_overtake_vehicle']
    if spec['actor_id'] not in states:
        return {'status': 'ALREADY_ABSENT'}
    reply = call('actor.Actor', 'DestroyActor', moving_vehicle_info())
    if reply.get('status') != 'STATUS_CODE_SUCCESS':
        raise RuntimeError('disabled moving vehicle removal failed: ' + str(reply))
    return {'status': 'REMOVED_BY_DISABLE_OPTION', 'reply': reply}


def ensure_static_vehicle(spec, states):
    actor_id = spec['actor_id']
    recreate_reason = None
    if actor_id in states:
        state = states[actor_id]
        if state['actor_info']['object_type'] != 'OBJECT_TYPE_VEHICLE':
            raise RuntimeError(actor_id + ' is not a vehicle')
        model = call('actor.Actor', 'GetOptionName',
                     state['actor_info']).get('value')
        if model != spec['model_name']:
            raise RuntimeError(actor_id + ' model mismatch: ' + str(model))
        drift = distance_xy(state, spec)
        if drift > 0.05:
            for other_id, other in states.items():
                if other_id in (actor_id, 'Ego'):
                    continue
                if distance_xy(other, spec) < 5.0:
                    raise RuntimeError(actor_id + ' target is occupied')
            replies = freeze_vehicle(actor_id, spec)
            return {'status': 'EXISTING_DRIFT_RESTORED',
                    'drift_m': drift, 'freeze_replies': replies}
        replies = freeze_vehicle(actor_id, spec)
        return {'status': 'EXISTING_EXACT_REFROZEN',
                'freeze_replies': replies}
    for state in states.values():
        if state['actor_info']['id']['value'] == 'Ego':
            continue
        if distance_xy(state, spec) < 5.0:
            raise RuntimeError(actor_id + ' target is occupied')
    request = {
        'spawn_info': {
            'actor_info': actor_info(actor_id, 'OBJECT_TYPE_VEHICLE'),
            'transform': {
                'location': {k: spec[k] for k in ('x', 'y', 'z')},
                'rotation': {'z': spec['spawn_yaw_deg']}
            },
            'model_name': spec['model_name'],
            'label': actor_id
        },
        'velocity': 0.0,
        'pause': True
    }
    reply = call('actor.Actor', 'SpawnVehicle', request)
    if reply.get('status') != 'STATUS_CODE_SUCCESS':
        observed = inventory().get(actor_id)
        if observed is None or distance_xy(observed, spec) > 0.10:
            raise RuntimeError('SpawnVehicle failed: ' + str(reply))
        reply = {'status': 'OBSERVED_CREATED_AFTER_AMBIGUOUS_REPLY',
                 'original_reply': reply}
    time.sleep(0.25)
    return {'spawn_reply': reply,
            'recreate_reason': recreate_reason,
            'freeze_replies': freeze_vehicle(actor_id, spec)}


def configure_pedestrian(states):
    spec = CONFIG['pedestrian']
    actor_id = spec['actor_id']
    if actor_id not in states:
        request = {
            'spawn_info': {
                'actor_info': actor_info(actor_id, 'OBJECT_TYPE_PEDESTRIAN'),
                'transform': {
                    'location': spec['start'],
                    'rotation': {'z': spec['spawn_yaw_deg']}
                },
                'model_name': spec['model_name'],
                'label': actor_id
            },
            'velocity': 0.0,
            'active_dist': 0.0,
            'move_dist': 0.0,
            'start_action': False
        }
        spawn_reply = call('actor.Actor', 'SpawnPedestrian', request)
        state = inventory().get(actor_id)
        if state is None:
            raise RuntimeError('SpawnPedestrian failed: ' + str(spawn_reply))
    else:
        spawn_reply = None
        state = states[actor_id]
    if state['actor_info']['object_type'] != 'OBJECT_TYPE_PEDESTRIAN':
        raise RuntimeError('actor 4 is not a pedestrian')
    model = call('actor.Actor', 'GetOptionName', state['actor_info']).get('value')
    if model != spec['model_name']:
        raise RuntimeError('pedestrian model mismatch: ' + str(model))
    start = spec['start']
    opposite = spec['opposite']
    location = state['transform']['location']
    length = math.hypot(opposite['x'] - start['x'], opposite['y'] - start['y'])
    along = ((location['x'] - start['x']) * (opposite['x'] - start['x']) +
             (location['y'] - start['y']) * (opposite['y'] - start['y'])) / (length ** 2)
    nearest = {
        'x': start['x'] + min(1.0, max(0.0, along)) * (opposite['x'] - start['x']),
        'y': start['y'] + min(1.0, max(0.0, along)) * (opposite['y'] - start['y'])
    }
    if math.hypot(location['x'] - nearest['x'],
                  location['y'] - nearest['y']) > 1.5:
        raise RuntimeError('pedestrian is outside the saved crosswalk')
    pause = call('actor.Actor', 'SetPause', {
        'actor_info': actor_info(actor_id, 'OBJECT_TYPE_PEDESTRIAN'),
        'enable': True
    })
    if pause.get('status') != 'STATUS_CODE_SUCCESS':
        raise RuntimeError('pedestrian pause failed: ' + str(pause))
    reset = call('actor.Actor', 'SetTransform', {
        'actor_info': actor_info(actor_id, 'OBJECT_TYPE_PEDESTRIAN'),
        'transform': {
            'location': start,
            'rotation': {'z': spec['spawn_yaw_deg']}
        }
    })
    if reset.get('status') != 'STATUS_CODE_SUCCESS':
        raise RuntimeError('pedestrian endpoint reset failed: ' + str(reset))
    return {'status': 'READY_FOR_SAVED_INTERPOLATION_CONTROLLER',
            'spawn_reply': spawn_reply,
            'pause_reply': pause,
            'endpoint_reset_reply': reset}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--only', default='all',
        choices=('all', 'construction', 'static-vehicles',
                 'moving-vehicle', 'pedestrian'))
    component = parser.parse_args().only
    selected = {
        name: component in ('all', name)
        for name in ('construction', 'static-vehicles',
                     'moving-vehicle', 'pedestrian')
    }
    before = inventory()
    if 'Ego' not in before:
        raise RuntimeError('Ego missing; scene not modified')
    replies = {}
    if selected['construction']:
        for spec in CONFIG.get('static_obstacles', []):
            replies[spec['actor_id']] = ensure_static_obstacle(spec, before)
            before = inventory()
    if selected['static-vehicles']:
        for spec in CONFIG['static_vehicles']:
            replies[spec['actor_id']] = ensure_static_vehicle(spec, before)
            before = inventory()
    if selected['moving-vehicle']:
        if moving_vehicle_enabled():
            replies['moving_overtake_vehicle'] = ensure_moving_vehicle(before)
        else:
            replies['moving_overtake_vehicle'] = remove_disabled_moving_vehicle(
                before)
        before = inventory()
    if selected['pedestrian']:
        replies['pedestrian'] = configure_pedestrian(before)
    time.sleep(0.6)
    after = inventory()
    verified_obstacles = {}
    if selected['construction']:
        for spec in CONFIG.get('static_obstacles', []):
            state = after.get(spec['actor_id'])
            if state is None or obstacle_distance_xyz(state, spec) > 0.10:
                raise RuntimeError(
                    spec['actor_id'] + ' obstacle verification failed')
            verified_obstacles[spec['actor_id']] = state
    verified = {}
    first_vehicle_positions = {}
    if selected['static-vehicles']:
        for spec in CONFIG['static_vehicles']:
            state = after.get(spec['actor_id'])
            if state is None or distance_xy(state, spec) > 0.05:
                raise RuntimeError(
                    spec['actor_id'] + ' placement verification failed')
            velocity = state.get('velocity', {})
            speed = math.sqrt(sum(
                float(velocity.get(k, 0.0)) ** 2 for k in 'xyz'))
            if speed > 0.01:
                raise RuntimeError(spec['actor_id'] + ' is not stationary')
            verified[spec['actor_id']] = state
            first_vehicle_positions[spec['actor_id']] = \
                state['transform']['location']
    moving_spec = CONFIG['moving_overtake_vehicle']
    moving_state = after.get(moving_spec['actor_id'])
    if selected['moving-vehicle'] and moving_vehicle_enabled():
        if (moving_state is None or
                moving_vehicle_distance_xy(moving_state,
                                           moving_spec['start']) > 0.10):
            raise RuntimeError('moving vehicle start verification failed')
        velocity = moving_state.get('velocity', {})
        speed = math.sqrt(sum(float(velocity.get(k, 0.0)) ** 2 for k in 'xyz'))
        if speed > 0.01:
            raise RuntimeError('moving vehicle is not waiting at zero speed')
    elif (selected['moving-vehicle'] and not moving_vehicle_enabled()
          and moving_state is not None):
        raise RuntimeError('moving vehicle remains despite disable option')
    time.sleep(2.0)
    held = inventory()
    if selected['construction']:
        for spec in CONFIG.get('static_obstacles', []):
            state = held.get(spec['actor_id'])
            if state is None or obstacle_distance_xyz(state, spec) > 0.10:
                raise RuntimeError(spec['actor_id'] +
                                   ' obstacle moved during stationary hold')
    if selected['static-vehicles']:
        for spec in CONFIG['static_vehicles']:
            state = held.get(spec['actor_id'])
            if state is None:
                raise RuntimeError(
                    spec['actor_id'] + ' disappeared during hold')
            velocity = state.get('velocity', {})
            speed = math.sqrt(sum(float(velocity.get(k, 0.0)) ** 2
                                  for k in 'xyz'))
            original = first_vehicle_positions[spec['actor_id']]
            current = state['transform']['location']
            drift = math.sqrt(sum((float(current.get(k, 0.0)) -
                                   float(original.get(k, 0.0))) ** 2
                                  for k in 'xyz'))
            if speed > 0.01 or drift > 0.01:
                raise RuntimeError(spec['actor_id'] +
                                   ' moved during stationary hold')
            verified[spec['actor_id']] = state
    if selected['moving-vehicle'] and moving_vehicle_enabled():
        state = held.get(moving_spec['actor_id'])
        if (state is None or
                moving_vehicle_distance_xy(state, moving_spec['start']) > 0.10):
            raise RuntimeError('moving vehicle drifted during waiting hold')
    receipt = {
        'scenario': CONFIG['name'],
        'component': component,
        'applied_unix_time': time.time(),
        'replies': replies,
        'verified_static_obstacles': verified_obstacles,
        'verified_static_vehicles': verified,
        'moving_overtake_vehicle_state': (
            held.get(moving_spec['actor_id'])
            if selected['moving-vehicle'] else None),
        'moving_overtake_vehicle_enabled': (
            moving_vehicle_enabled() if selected['moving-vehicle'] else None),
        'pedestrian_state_after_apply': (
            after.get(CONFIG['pedestrian']['actor_id'])
            if selected['pedestrian'] else None),
    }
    (ROOT / 'last_apply_receipt.json').write_text(
        json.dumps(receipt, indent=2) + '\n')
    print(json.dumps(receipt, indent=2))


if __name__ == '__main__':
    main()
