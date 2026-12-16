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
from apply_scenario import actor_info, distance_xy, ensure_static_vehicle, inventory

running = True
vehicle_guard_last = 0.0
VEHICLE_GUARD_PERIOD_SEC = 1.0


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
        if state is None or drift > 0.05 or speed > 0.01:
            result = ensure_static_vehicle(spec, states)
            states = inventory()
            print(json.dumps({'vehicle_guard': 'RESTORED', 'actor_id': actor_id,
                              'drift_m': drift, 'speed_mps': speed,
                              'result': result}), flush=True)


def wait_for(duration):
    deadline = time.monotonic() + duration
    while running and time.monotonic() < deadline:
        guard_static_vehicles()
        time.sleep(min(0.1, deadline - time.monotonic()))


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
        time.sleep(period)


def main():
    states = inventory()
    if 'Ego' not in states:
        raise RuntimeError('Ego missing; scenario not started')
    for spec in CONFIG['static_vehicles']:
        ensure_static_vehicle(spec, states)
        states = inventory()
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
                      'pause_seconds': CONFIG['pedestrian']['pause_seconds_each_side']}),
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
    print(json.dumps({'status': 'stopped'}), flush=True)


if __name__ == '__main__':
    main()
