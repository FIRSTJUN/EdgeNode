#!/usr/bin/env python3
"""Run only the saved crosswalk shuttle; failures cannot stop vehicles."""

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
from apply_scenario import actor_info, inventory


running = True


def stop(_signum, _frame):
    global running
    running = False


for caught in (signal.SIGINT, signal.SIGTERM):
    signal.signal(caught, stop)


def pedestrian_info():
    return actor_info(CONFIG['pedestrian']['actor_id'],
                      'OBJECT_TYPE_PEDESTRIAN')


def set_transform(point, yaw):
    reply = call('actor.Actor', 'SetTransform', {
        'actor_info': pedestrian_info(),
        'transform': {'location': point, 'rotation': {'z': yaw}},
    })
    if reply.get('status') != 'STATUS_CODE_SUCCESS':
        raise RuntimeError('pedestrian SetTransform failed: ' + str(reply))


def wait_for(duration):
    deadline = time.monotonic() + duration
    while running:
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            return
        time.sleep(min(0.1, remaining))


def move_between(first, second):
    distance = math.dist((first['x'], first['y']), (second['x'], second['y']))
    duration = distance / CONFIG['pedestrian']['speed_mps']
    yaw = 0.0 if second['x'] >= first['x'] else 180.0
    started = time.monotonic()
    period = 1.0 / CONFIG['pedestrian']['update_hz']
    while running:
        ratio = min(1.0, (time.monotonic() - started) / duration)
        point = {key: first[key] + ratio * (second[key] - first[key])
                 for key in ('x', 'y', 'z')}
        set_transform(point, yaw)
        if ratio >= 1.0:
            return
        time.sleep(period)


def ego_stopped_before_crossing(ego, point):
    if ego is None:
        return False
    location = ego['transform']['location']
    yaw = ego['transform'].get('rotation', {}).get('z')
    velocity = ego.get('velocity', {})
    brake = ego.get('vehicle_state', {}).get('brake', 0.)
    return (4. <= point['y'] - location['y'] <= 35.
            and abs(point['x'] - location['x']) <= 2.
            and yaw is not None and abs((yaw - 90. + 180.) % 360. - 180.) <= 30.
            and math.hypot(*(velocity.get(axis, 0.) for axis in 'xyz')) * 3.6 < .15
            and brake >= .6)


def cross_after_ego_stops(start, opposite):
    while running:
        ego = inventory().get('Ego')
        if ego is not None:
            location = ego['transform']['location']
            if math.hypot(start['x'] - location['x'], start['y'] - location['y']) > 40.:
                break
        wait_for(.2)
    if not running:
        return
    set_transform(start, 0.)
    print(json.dumps({'pedestrian_phase': 'waiting_for_ego_stop'}), flush=True)
    stopped_since = None
    while running:
        now = time.monotonic()
        if ego_stopped_before_crossing(inventory().get('Ego'), start):
            if stopped_since is None:
                stopped_since = now
            elif now - stopped_since >= .5:
                print(json.dumps({'pedestrian_phase': 'crossing_after_ego_stop'}), flush=True)
                move_between(start, opposite)
                if running:
                    print(json.dumps({'pedestrian_phase': 'crossing_complete'}), flush=True)
                return
        else:
            stopped_since = None
        wait_for(.1)


def main():
    spec = CONFIG['pedestrian']
    state = inventory().get(spec['actor_id'])
    if (state is None or state['actor_info']['object_type'] !=
            'OBJECT_TYPE_PEDESTRIAN'):
        raise RuntimeError('saved pedestrian actor is missing')
    start, opposite = spec['start'], spec['opposite']
    current = state['transform']['location']
    waiting = spec.get('wait_for_ego_stop')
    if waiting is not None:
        if (not min(start['x'], opposite['x']) - 1.5
                <= current['x'] <= max(start['x'], opposite['x']) + 1.5
                or abs(current['y'] - waiting['y']) > 1.5):
            raise RuntimeError('pedestrian is outside saved crosswalk')
    elif min(
        math.dist((current['x'], current['y']), (start['x'], start['y'])),
        math.dist((current['x'], current['y']), (opposite['x'], opposite['y'])),
    ) > 1.5:
        raise RuntimeError('pedestrian is outside saved crosswalk endpoints')
    call('actor.Actor', 'SetPause', {
        'actor_info': pedestrian_info(), 'enable': True})
    print(json.dumps({'pedestrian_controller': 'started',
                      'speed_mps': spec['speed_mps'],
                      'pause_seconds': spec['pause_seconds_each_side']}),
          flush=True)
    try:
        if waiting is not None:
            cross_after_ego_stops(waiting, opposite)
            return
        if math.dist((current['x'], current['y']),
                     (opposite['x'], opposite['y'])) < math.dist(
                         (current['x'], current['y']),
                         (start['x'], start['y'])):
            move_between(opposite, start)
            wait_for(spec['pause_seconds_each_side'])
        while running:
            move_between(start, opposite)
            if not running:
                break
            print(json.dumps({'pedestrian_phase': 'opposite_wait'}), flush=True)
            wait_for(spec['pause_seconds_each_side'])
            move_between(opposite, start)
            if not running:
                break
            print(json.dumps({'pedestrian_phase': 'start_wait'}), flush=True)
            wait_for(spec['pause_seconds_each_side'])
    finally:
        call('actor.Actor', 'SetPause', {
            'actor_info': pedestrian_info(), 'enable': True})
        print(json.dumps({'pedestrian_controller': 'stopped'}), flush=True)


if __name__ == '__main__':
    main()
