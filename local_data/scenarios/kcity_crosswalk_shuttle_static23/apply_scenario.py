#!/usr/bin/env python3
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


def ensure_static_obstacle(spec, states):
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
    observed = inventory().get(actor_id)
    if observed is None or obstacle_distance_xy(observed, spec) > 0.10:
        raise RuntimeError('SpawnObstacle failed: ' + str(reply))
    model = call('actor.Actor', 'GetOptionName', observed['actor_info']).get('value')
    if model != spec['model_name']:
        raise RuntimeError(actor_id + ' spawned model mismatch: ' + str(model))
    return {'spawn_reply': reply, 'verified_model_name': model}


def freeze_vehicle(actor_id):
    info = actor_info(actor_id, 'OBJECT_TYPE_VEHICLE')
    replies = {
        'pause_on': call('actor.Actor', 'SetPause', {
            'actor_info': info, 'enable': True}),
        'ai_off': call('actor.Actor', 'SetAI', {
            'actor_info': info, 'enable': False}),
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
    for name, reply in replies.items():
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
    info = actor_info(actor_id, 'OBJECT_TYPE_VEHICLE')
    replies = {
        'pause_on': call('actor.Actor', 'SetPause', {
            'actor_info': info, 'enable': True}),
        'ai_off': call('actor.Actor', 'SetAI', {
            'actor_info': info, 'enable': False}),
        'velocity_0': call('actor.Actor', 'SetVelocity', {
            'actor_info': info, 'velocity': 0.0}),
        'speed_limit_0': call('actor.Actor', 'SetVehicleDynamicsSpeedLimit', {
            'actor_info': info, 'speed_limiter': True,
            'speed_limit': 0.0, 'reset': False}),
        'physics_off': call('actor.Actor', 'SetPhysics', {
            'actor_info': info, 'enable': False}),
    }
    for name, reply in replies.items():
        if reply.get('status') != 'STATUS_CODE_SUCCESS':
            raise RuntimeError(actor_id + ' ' + name + ' failed: ' + str(reply))
    return replies


def ensure_moving_vehicle(states):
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
        if moving_vehicle_distance_xy(existing, start) <= 0.10:
            return {'status': 'EXISTING_AT_START_REFROZEN',
                    'waiting_replies': configure_moving_vehicle_waiting(actor_id)}
        ego = states.get('Ego')
        if ego is not None:
            ego_location = ego['transform']['location']
            if min(math.hypot(ego_location['x'] - start['x'],
                              ego_location['y'] - start['y']),
                   moving_vehicle_distance_xy(ego, spec['end'])) < 120.0:
                raise RuntimeError(
                    actor_id + ' reset refused while Ego is near the segment')
        reply = call('actor.Actor', 'DestroyActor', moving_vehicle_info())
        if reply.get('status') != 'STATUS_CODE_SUCCESS':
            raise RuntimeError(actor_id + ' recreate destroy failed: ' + str(reply))
        states = inventory()
    for state in states.values():
        if state['actor_info']['id']['value'] == 'Ego':
            continue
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
    return {'spawn_reply': reply,
            'waiting_replies': configure_moving_vehicle_waiting(actor_id)}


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
        if distance_xy(state, spec) > 0.05:
            recreate_reason = 'POSITION_DRIFT'
        else:
            try:
                replies = freeze_vehicle(actor_id)
                return {'status': 'EXISTING_EXACT_REFROZEN',
                        'freeze_replies': replies}
            except RuntimeError as exc:
                recreate_reason = 'REFREEZE_FAILED: ' + str(exc)
        destroy = call('actor.Actor', 'DestroyActor',
                       actor_info(actor_id, 'OBJECT_TYPE_VEHICLE'))
        if destroy.get('status') != 'STATUS_CODE_SUCCESS':
            raise RuntimeError(actor_id + ' recreate destroy failed: ' +
                               str(destroy))
        states = inventory()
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
    return {'spawn_reply': reply,
            'recreate_reason': recreate_reason,
            'freeze_replies': freeze_vehicle(actor_id)}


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
    before = inventory()
    if 'Ego' not in before:
        raise RuntimeError('Ego missing; scene not modified')
    replies = {}
    for spec in CONFIG.get('static_obstacles', []):
        replies[spec['actor_id']] = ensure_static_obstacle(spec, before)
        before = inventory()
    for spec in CONFIG['static_vehicles']:
        replies[spec['actor_id']] = ensure_static_vehicle(spec, before)
        before = inventory()
    if moving_vehicle_enabled():
        replies['moving_overtake_vehicle'] = ensure_moving_vehicle(before)
    else:
        replies['moving_overtake_vehicle'] = remove_disabled_moving_vehicle(before)
    before = inventory()
    replies['pedestrian'] = configure_pedestrian(before)
    time.sleep(0.6)
    after = inventory()
    verified_obstacles = {}
    for spec in CONFIG.get('static_obstacles', []):
        state = after.get(spec['actor_id'])
        if state is None or obstacle_distance_xy(state, spec) > 0.10:
            raise RuntimeError(spec['actor_id'] + ' obstacle verification failed')
        verified_obstacles[spec['actor_id']] = state
    verified = {}
    first_vehicle_positions = {}
    for spec in CONFIG['static_vehicles']:
        state = after.get(spec['actor_id'])
        if state is None or distance_xy(state, spec) > 0.05:
            raise RuntimeError(spec['actor_id'] + ' placement verification failed')
        velocity = state.get('velocity', {})
        speed = math.sqrt(sum(float(velocity.get(k, 0.0)) ** 2 for k in 'xyz'))
        if speed > 0.01:
            raise RuntimeError(spec['actor_id'] + ' is not stationary')
        verified[spec['actor_id']] = state
        first_vehicle_positions[spec['actor_id']] = state['transform']['location']
    moving_spec = CONFIG['moving_overtake_vehicle']
    moving_state = after.get(moving_spec['actor_id'])
    if moving_vehicle_enabled():
        if (moving_state is None or
                moving_vehicle_distance_xy(moving_state,
                                           moving_spec['start']) > 0.10):
            raise RuntimeError('moving vehicle start verification failed')
        velocity = moving_state.get('velocity', {})
        speed = math.sqrt(sum(float(velocity.get(k, 0.0)) ** 2 for k in 'xyz'))
        if speed > 0.01:
            raise RuntimeError('moving vehicle is not waiting at zero speed')
    elif moving_state is not None:
        raise RuntimeError('moving vehicle remains despite disable option')
    time.sleep(2.0)
    held = inventory()
    for spec in CONFIG['static_vehicles']:
        state = held.get(spec['actor_id'])
        if state is None:
            raise RuntimeError(spec['actor_id'] + ' disappeared during hold')
        velocity = state.get('velocity', {})
        speed = math.sqrt(sum(float(velocity.get(k, 0.0)) ** 2
                              for k in 'xyz'))
        before = first_vehicle_positions[spec['actor_id']]
        current = state['transform']['location']
        drift = math.sqrt(sum((float(current.get(k, 0.0)) -
                               float(before.get(k, 0.0))) ** 2
                              for k in 'xyz'))
        if speed > 0.01 or drift > 0.01:
            raise RuntimeError(spec['actor_id'] +
                               ' moved during stationary hold')
        verified[spec['actor_id']] = state
    if moving_vehicle_enabled():
        state = held.get(moving_spec['actor_id'])
        if (state is None or
                moving_vehicle_distance_xy(state, moving_spec['start']) > 0.10):
            raise RuntimeError('moving vehicle drifted during waiting hold')
    receipt = {
        'scenario': CONFIG['name'],
        'applied_unix_time': time.time(),
        'replies': replies,
        'verified_static_obstacles': verified_obstacles,
        'verified_static_vehicles': verified,
        'moving_overtake_vehicle_state': held.get(moving_spec['actor_id']),
        'moving_overtake_vehicle_enabled': moving_vehicle_enabled(),
        'pedestrian_state_after_apply': after.get(CONFIG['pedestrian']['actor_id'])
    }
    (ROOT / 'last_apply_receipt.json').write_text(
        json.dumps(receipt, indent=2) + '\n')
    print(json.dumps(receipt, indent=2))


if __name__ == '__main__':
    main()
