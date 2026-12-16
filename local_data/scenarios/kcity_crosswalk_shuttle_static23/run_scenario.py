#!/usr/bin/env python3
import json
import math
import signal
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CONFIG = json.loads((ROOT / 'scenario.json').read_text())
sys.path.extend(['/tmp/edgenode_morai_grpc', '/tmp'])
from edgenode_morai_grpc_client import call
from apply_scenario import (
    actor_info, configure_moving_vehicle_route,
    configure_moving_vehicle_waiting, distance_xy, freeze_vehicle,
    ensure_moving_vehicle, ensure_static_vehicle, inventory,
    moving_vehicle_distance_xy, moving_vehicle_enabled, moving_vehicle_info,
    remove_disabled_moving_vehicle)

running = True
vehicle_guard_last = 0.0
VEHICLE_GUARD_PERIOD_SEC = 1.0
moving_poll_last = 0.0
moving_phase = 'DISABLED'


def stop(signum, frame):
    global running
    running = False


for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, stop)


def pedestrian_info():
    return actor_info(CONFIG['pedestrian']['actor_id'],
                      'OBJECT_TYPE_PEDESTRIAN')


def set_transform(point, yaw):
    reply = call('actor.Actor', 'SetTransform', {
        'actor_info': pedestrian_info(),
        'transform': {
            'location': point,
            'rotation': {'z': yaw}
        }
    })
    if reply.get('status') != 'STATUS_CODE_SUCCESS':
        raise RuntimeError('SetTransform failed: ' + str(reply))


def guard_static_vehicles():
    """Restore only a K7 whose position or measured speed actually changed."""
    global vehicle_guard_last
    now = time.monotonic()
    if now - vehicle_guard_last < VEHICLE_GUARD_PERIOD_SEC:
        return
    vehicle_guard_last = now
    states = inventory()
    for spec in CONFIG['static_vehicles']:
        actor_id = spec['actor_id']
        state = states.get(actor_id)
        velocity = state.get('velocity', {}) if state is not None else {}
        speed = math.sqrt(sum(float(velocity.get(key, 0.0)) ** 2
                              for key in ('x', 'y', 'z')))
        drift = distance_xy(state, spec) if state is not None else float('inf')
        if state is None:
            raise RuntimeError(actor_id + ' disappeared; guard stopped')
        if drift > 0.05 or speed > 0.02:
            result = freeze_vehicle(actor_id, spec)
            restored = inventory().get(actor_id)
            restored_speed = math.sqrt(sum(
                float(restored.get('velocity', {}).get(key, 0.0)) ** 2
                for key in ('x', 'y', 'z'))) if restored is not None else float('inf')
            restored_drift = (distance_xy(restored, spec)
                              if restored is not None else float('inf'))
            if restored_drift > 0.05 or restored_speed > 0.02:
                raise RuntimeError(actor_id + ' stationary restore failed')
            print(json.dumps({'vehicle_guard': 'RESTORED', 'actor_id': actor_id,
                              'drift_m': drift, 'speed_mps': speed,
                              'result': result}), flush=True)


def _vehicle_command(name, method, payload):
    reply = call('actor.Actor', method, payload)
    if reply.get('status') != 'STATUS_CODE_SUCCESS':
        raise RuntimeError(name + ' failed: ' + str(reply))
    return reply


def _segment_projection(location, spec):
    start = spec['start']
    end = spec['end']
    dx = end['x'] - start['x']
    dy = end['y'] - start['y']
    length = math.hypot(dx, dy)
    along = ((location['x'] - start['x']) * dx +
             (location['y'] - start['y']) * dy) / length
    lateral = abs((location['x'] - start['x']) * dy -
                  (location['y'] - start['y']) * dx) / length
    return along, lateral


def _heading_matches(state, yaw_deg, tolerance_deg):
    actual = float(state['transform']['rotation'].get('z', 0.0))
    difference = (actual - yaw_deg + 180.0) % 360.0 - 180.0
    return abs(difference) <= tolerance_deg


def _transition_moving_vehicle(phase, reason):
    global moving_phase
    moving_phase = phase
    print(json.dumps({'moving_overtake_vehicle': phase, 'reason': reason,
                      'monotonic_time': time.monotonic()}), flush=True)


def _start_moving_vehicle():
    spec = CONFIG['moving_overtake_vehicle']
    info = moving_vehicle_info()
    state = inventory().get(spec['actor_id'])
    if state is None or moving_vehicle_distance_xy(state, spec['start']) > 0.50:
        raise RuntimeError('moving vehicle is not at the saved start')
    configure_moving_vehicle_route(spec['actor_id'])
    _vehicle_command('moving physics_on', 'SetPhysics', {
        'actor_info': info, 'enable': True})
    _vehicle_command('moving ai_on', 'SetAI', {
        'actor_info': info, 'enable': True})
    _vehicle_command('moving speed_limit', 'SetVehicleDynamicsSpeedLimit', {
        'actor_info': info, 'speed_limiter': True,
        'speed_limit': spec['velocity_kmh'] / 3.6, 'reset': False})
    _vehicle_command('moving velocity', 'SetVelocity', {
        'actor_info': info, 'velocity': spec['velocity_kmh']})
    _vehicle_command('moving pause_off', 'SetPause', {
        'actor_info': info, 'enable': False})


def _stop_moving_vehicle():
    configure_moving_vehicle_waiting(
        CONFIG['moving_overtake_vehicle']['actor_id'])


def _reset_moving_vehicle():
    spec = CONFIG['moving_overtake_vehicle']
    start = spec['start']
    _stop_moving_vehicle()
    _vehicle_command('moving endpoint reset', 'SetTransform', {
        'actor_info': moving_vehicle_info(),
        'transform': {
            'location': {key: start[key] for key in ('x', 'y', 'z')},
            'rotation': {'z': start['yaw_deg']},
        },
    })
    configure_moving_vehicle_waiting(spec['actor_id'])
    configure_moving_vehicle_route(spec['actor_id'])


def update_moving_vehicle(states=None):
    """Advance the low-rate native-AI vehicle state machine."""
    global moving_poll_last, moving_phase
    if not moving_vehicle_enabled():
        moving_phase = 'DISABLED'
        return
    spec = CONFIG['moving_overtake_vehicle']
    now = time.monotonic()
    if now - moving_poll_last < spec['poll_period_seconds']:
        return
    moving_poll_last = now
    states = states or inventory()
    ego = states.get('Ego')
    vehicle = states.get(spec['actor_id'])
    if ego is None or vehicle is None:
        raise RuntimeError('Ego or moving scenario vehicle disappeared')
    ego_along, ego_lateral = _segment_projection(
        ego['transform']['location'], spec)
    vehicle_along, vehicle_lateral = _segment_projection(
        vehicle['transform']['location'], spec)
    if moving_phase == 'WAITING':
        velocity = vehicle.get('velocity', {})
        speed = math.sqrt(sum(float(velocity.get(key, 0.0)) ** 2
                              for key in ('x', 'y', 'z')))
        if (moving_vehicle_distance_xy(vehicle, spec['start']) > 0.50 or
                speed > 0.10):
            _stop_moving_vehicle()
            raise RuntimeError('moving vehicle left WAITING before Ego trigger')
        before = -ego_along
        if (spec['ego_trigger_before_start_min_m'] <= before <=
                spec['ego_trigger_before_start_max_m'] and
                ego_lateral <= 8.0 and
                _heading_matches(ego, spec['start']['yaw_deg'],
                                 spec['ego_heading_tolerance_deg'])):
            _start_moving_vehicle()
            _transition_moving_vehicle('MOVING', 'EGO_APPROACH_TRIGGER')
    elif moving_phase == 'MOVING':
        endpoint_distance = moving_vehicle_distance_xy(vehicle, spec['end'])
        if endpoint_distance <= spec['endpoint_tolerance_m'] or \
                vehicle_along >= spec['segment_length_m']:
            _stop_moving_vehicle()
            _transition_moving_vehicle('SEGMENT_END', 'ENDPOINT_REACHED')
        elif vehicle_lateral > 6.0:
            _stop_moving_vehicle()
            _transition_moving_vehicle('SEGMENT_END',
                                       'NATIVE_AI_LEFT_SAVED_CORRIDOR')
    elif moving_phase == 'SEGMENT_END':
        _transition_moving_vehicle('RESET_WAIT', 'VEHICLE_STOPPED')
    elif moving_phase == 'RESET_WAIT':
        ego_clear = (ego_along >= spec['segment_length_m'] +
                     spec['reset_after_ego_ahead_m'])
        start_clear = all(
            state['actor_info']['id']['value'] in
            (spec['actor_id'], 'Ego') or
            moving_vehicle_distance_xy(state, spec['start']) >=
            spec['start_clearance_m']
            for state in states.values())
        if ego_clear and start_clear:
            _reset_moving_vehicle()
            _transition_moving_vehicle('WAITING', 'SAFE_RESET_COMPLETE')


def wait_for(duration):
    deadline = time.monotonic() + duration
    while running and time.monotonic() < deadline:
        guard_static_vehicles()
        update_moving_vehicle()
        remaining = deadline - time.monotonic()
        if remaining > 0.0:
            time.sleep(min(0.1, remaining))


def move_between(first, second):
    distance = math.dist((first['x'], first['y']), (second['x'], second['y']))
    duration = distance / CONFIG['pedestrian']['speed_mps']
    yaw = 0.0 if second['x'] >= first['x'] else 180.0
    started = time.monotonic()
    period = 1.0 / CONFIG['pedestrian']['update_hz']
    while running:
        elapsed = time.monotonic() - started
        ratio = min(1.0, elapsed / duration)
        point = {key: first[key] + ratio * (second[key] - first[key])
                 for key in ('x', 'y', 'z')}
        set_transform(point, yaw)
        if ratio >= 1.0:
            break
        guard_static_vehicles()
        update_moving_vehicle()
        time.sleep(period)


def main():
    states = inventory()
    if 'Ego' not in states:
        raise RuntimeError('Ego missing; scenario not started')
    for spec in CONFIG['static_vehicles']:
        ensure_static_vehicle(spec, states)
        states = inventory()
    global moving_phase, moving_poll_last
    if moving_vehicle_enabled():
        # start_saved_scenario.sh already held the vehicle and installed its
        # explicit route in apply_scenario.py; only validate it here.
        ensure_moving_vehicle(states, configure_existing=False)
        states = inventory()
        moving_phase = 'WAITING'
    else:
        remove_disabled_moving_vehicle(states)
        states = inventory()
        moving_phase = 'DISABLED'
    moving_poll_last = time.monotonic()
    global vehicle_guard_last
    vehicle_guard_last = time.monotonic()
    pedestrian_id = CONFIG['pedestrian']['actor_id']
    pedestrian = states.get(pedestrian_id)
    if pedestrian is None or pedestrian['actor_info']['object_type'] != 'OBJECT_TYPE_PEDESTRIAN':
        raise RuntimeError('saved pedestrian actor is missing')
    call('actor.Actor', 'SetPause', {
        'actor_info': pedestrian_info(), 'enable': True})
    start = CONFIG['pedestrian']['start']
    opposite = CONFIG['pedestrian']['opposite']
    current = pedestrian['transform']['location']
    if min(math.dist((current['x'], current['y']), (start['x'], start['y'])),
           math.dist((current['x'], current['y']), (opposite['x'], opposite['y']))) > 1.5:
        raise RuntimeError('pedestrian is outside the saved crosswalk endpoints')
    print(json.dumps({'status': 'started', 'pid': __import__('os').getpid(),
                      'speed_mps': CONFIG['pedestrian']['speed_mps'],
                      'pause_seconds': CONFIG['pedestrian']['pause_seconds_each_side'],
                      'moving_overtake_vehicle': moving_phase}),
          flush=True)
    distance_start = math.dist((current['x'], current['y']),
                               (start['x'], start['y']))
    distance_opposite = math.dist((current['x'], current['y']),
                                  (opposite['x'], opposite['y']))
    if distance_opposite < distance_start:
        move_between(opposite, start)
        if running:
            print(json.dumps({'phase': 'start_wait', 'seconds': 10.0}), flush=True)
            wait_for(CONFIG['pedestrian']['pause_seconds_each_side'])
    while running:
        move_between(start, opposite)
        if not running:
            break
        print(json.dumps({'phase': 'opposite_wait', 'seconds': 10.0}), flush=True)
        wait_for(CONFIG['pedestrian']['pause_seconds_each_side'])
        if not running:
            break
        move_between(opposite, start)
        if not running:
            break
        print(json.dumps({'phase': 'start_wait', 'seconds': 10.0}), flush=True)
        wait_for(CONFIG['pedestrian']['pause_seconds_each_side'])
    call('actor.Actor', 'SetPause', {
        'actor_info': pedestrian_info(), 'enable': True})
    if moving_vehicle_enabled() and moving_phase == 'MOVING':
        _stop_moving_vehicle()
        moving_phase = 'SEGMENT_END'
    print(json.dumps({'status': 'stopped'}), flush=True)


if __name__ == '__main__':
    main()
