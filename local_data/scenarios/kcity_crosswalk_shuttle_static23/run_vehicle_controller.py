#!/usr/bin/env python3
"""Guard two fixed K7s and run the routed overtaking vehicle."""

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
    configure_moving_vehicle_route, configure_moving_vehicle_waiting,
    distance_xy, ensure_moving_vehicle, freeze_vehicle, inventory,
    moving_vehicle_distance_xy, moving_vehicle_enabled, moving_vehicle_info,
)


running = True
vehicle_guard_last = 0.0
moving_poll_last = 0.0
moving_phase = 'DISABLED'
drive_active_at = None


def observe_drive(message):
    global drive_active_at
    drive_active_at = time.monotonic() if message.data == 'ACTIVE' else None


def stop(_signum, _frame):
    global running
    running = False


for caught in (signal.SIGINT, signal.SIGTERM):
    signal.signal(caught, stop)


def vector_speed(state):
    velocity = state.get('velocity', {})
    return math.sqrt(sum(float(velocity.get(key, 0.0)) ** 2
                         for key in ('x', 'y', 'z'))) / 3.6


def guard_static_vehicles():
    global vehicle_guard_last
    now = time.monotonic()
    if now - vehicle_guard_last < 1.0:
        return
    vehicle_guard_last = now
    states = inventory()
    for spec in CONFIG['static_vehicles']:
        actor_id = spec['actor_id']
        state = states.get(actor_id)
        if state is None:
            raise RuntimeError(actor_id + ' disappeared; controller stopped')
        drift = distance_xy(state, spec)
        speed = vector_speed(state)
        if drift > 0.05 or speed > 0.02:
            # Restore the same actor only; never create another K7 here.
            freeze_vehicle(actor_id, spec)
            restored = inventory().get(actor_id)
            if (restored is None or distance_xy(restored, spec) > 0.05
                    or vector_speed(restored) > 0.02):
                raise RuntimeError(actor_id + ' stationary restore failed')
            print(json.dumps({'fixed_vehicle_restored': actor_id,
                              'drift_m': drift, 'speed_mps': speed}),
                  flush=True)


def vehicle_command(name, method, payload):
    reply = call('actor.Actor', method, payload)
    if reply.get('status') != 'STATUS_CODE_SUCCESS':
        raise RuntimeError(name + ' failed: ' + str(reply))
    return reply


def projection(location, spec):
    start, end = spec['start'], spec['end']
    dx, dy = end['x'] - start['x'], end['y'] - start['y']
    length = math.hypot(dx, dy)
    along = ((location['x'] - start['x']) * dx +
             (location['y'] - start['y']) * dy) / length
    lateral = abs((location['x'] - start['x']) * dy -
                  (location['y'] - start['y']) * dx) / length
    return along, lateral


def heading_matches(state, yaw_deg, tolerance_deg):
    actual = float(state['transform']['rotation'].get('z', 0.0))
    return abs((actual - yaw_deg + 180.0) % 360.0 - 180.0) <= tolerance_deg


def actor_link(state):
    return (state.get('vehicle_state', {}).get('current_link_info', {})
            .get('id', {}).get('value'))


def transition(phase, reason, **details):
    global moving_phase
    moving_phase = phase
    print(json.dumps(dict(moving_overtake_vehicle=phase, reason=reason,
                          monotonic_time=time.monotonic(), **details)),
          flush=True)


def start_moving_vehicle():
    spec = CONFIG['moving_overtake_vehicle']
    info = moving_vehicle_info()
    state = inventory().get(spec['actor_id'])
    if (state is None or
            moving_vehicle_distance_xy(state, spec['start']) > 0.50 or
            vector_speed(state) > 0.10):
        raise RuntimeError('moving vehicle is not stationary at saved start')
    configure_moving_vehicle_route(spec['actor_id'])
    vehicle_command('moving physics_on', 'SetPhysics', {
        'actor_info': info, 'enable': True})
    vehicle_command('moving speed_limit', 'SetVehicleDynamicsSpeedLimit', {
        'actor_info': info, 'speed_limiter': True,
        'speed_limit': spec['velocity_kmh'] / 3.6, 'reset': False})
    vehicle_command('moving pause_off', 'SetPause', {
        'actor_info': info, 'enable': False})
    vehicle_command('moving velocity', 'SetVelocity', {
        'actor_info': info, 'velocity': spec['velocity_kmh']})


def stop_moving_vehicle():
    configure_moving_vehicle_waiting(
        CONFIG['moving_overtake_vehicle']['actor_id'])


def update_moving_vehicle():
    global moving_poll_last
    spec = CONFIG['moving_overtake_vehicle']
    now = time.monotonic()
    if now - moving_poll_last < spec['poll_period_seconds']:
        return
    moving_poll_last = now
    states = inventory()
    ego, vehicle = states.get('Ego'), states.get(spec['actor_id'])
    if ego is None or vehicle is None:
        raise RuntimeError('Ego or moving scenario vehicle disappeared')
    ego_along, ego_lateral = projection(ego['transform']['location'], spec)
    vehicle_along, vehicle_lateral = projection(
        vehicle['transform']['location'], spec)
    speed = vector_speed(vehicle)
    if moving_phase == 'WAITING':
        if (moving_vehicle_distance_xy(vehicle, spec['start']) > 0.50
                or speed > 0.10):
            stop_moving_vehicle()
            raise RuntimeError('moving vehicle left WAITING before Ego trigger')
        before = -ego_along
        # The upstream approach bends away from this straight segment, and
        # MORAI may report a different link ID near its lane connectors.
        if (spec['ego_trigger_before_start_min_m'] <= before <=
                spec['ego_trigger_before_start_max_m']
                and ego_lateral <= spec['ego_trigger_lateral_m']
                and drive_active_at is not None
                and 0 <= now - drive_active_at <= .35
                and vector_speed(ego) > .15
                and heading_matches(
                    ego, spec['start']['yaw_deg'],
                    spec['ego_heading_tolerance_deg'])):
            start_moving_vehicle()
            transition('MOVING', 'ACTIVE_EGO_APPROACH',
                       target_kmh=spec['velocity_kmh'],
                       ego_before_start_m=before,
                       ego_lateral_m=ego_lateral,
                       ego_link=actor_link(ego))
    elif moving_phase == 'MOVING':
        remaining = spec['segment_length_m'] - vehicle_along
        if (vehicle_lateral > spec['maximum_corridor_lateral_m']
                or vehicle_along < -1.0
                or speed > spec['maximum_allowed_speed_kmh'] / 3.6):
            stop_moving_vehicle()
            transition('FAULT_HOLD', 'MOVING_VEHICLE_ENVELOPE_VIOLATION',
                       remaining_m=remaining, lateral_m=vehicle_lateral,
                       speed_mps=speed)
            return
        braking = speed * speed / (2.0 * spec['stop_deceleration_mps2'])
        if remaining <= max(spec['deceleration_start_min_m'],
                            braking + spec['stop_margin_m']):
            vehicle_command('moving endpoint low limit',
                            'SetVehicleDynamicsSpeedLimit', {
                                'actor_info': moving_vehicle_info(),
                                'speed_limiter': True,
                                'speed_limit': spec['endpoint_creep_kmh'] / 3.6,
                                'reset': False,
                            })
            transition('DECELERATING', 'ENDPOINT_BRAKING_START',
                       remaining_m=remaining, braking_distance_m=braking)
    elif moving_phase == 'DECELERATING':
        remaining = spec['segment_length_m'] - vehicle_along
        if (remaining <= spec['endpoint_stop_before_m'] or
                speed <= spec['stopped_speed_mps'] or
                vehicle_along >= spec['segment_length_m']):
            stop_moving_vehicle()
            transition('RESET_WAIT', 'ENDPOINT_STOPPED',
                       remaining_m=remaining, speed_mps=speed)
        elif vehicle_lateral > spec['maximum_corridor_lateral_m']:
            stop_moving_vehicle()
            transition('FAULT_HOLD', 'DECELERATION_CORRIDOR_EXIT')
    elif moving_phase == 'RESET_WAIT':
        ego_clear = ego_along >= (
            spec['segment_length_m'] + spec['reset_after_ego_ahead_m'])
        start_clear = all(
            state['actor_info']['id']['value'] in (spec['actor_id'], 'Ego') or
            moving_vehicle_distance_xy(state, spec['start']) >=
            spec['start_clearance_m']
            for state in states.values())
        if (ego_clear and start_clear and speed <= .02
                and moving_vehicle_distance_xy(ego, spec['end']) >= 120.):
            ensure_moving_vehicle(states)
            transition('WAITING', 'SAFE_RESET_COMPLETE')


def main():
    states = inventory()
    if 'Ego' not in states:
        raise RuntimeError('Ego missing; vehicle controller not started')
    for spec in CONFIG['static_vehicles']:
        state = states.get(spec['actor_id'])
        if (state is None or distance_xy(state, spec) > 0.05 or
                vector_speed(state) > 0.02):
            raise RuntimeError(spec['actor_id'] + ' is not prepared')
    global moving_phase, moving_poll_last, vehicle_guard_last
    if moving_vehicle_enabled():
        ensure_moving_vehicle(states, configure_existing=False)
        moving_phase = 'WAITING'
    else:
        moving_phase = 'DISABLED'
    moving_poll_last = vehicle_guard_last = time.monotonic()
    observer = None
    if moving_vehicle_enabled():
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import String
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        observer = rclpy.create_node('kcity_vehicle_drive_observer')
        observer.create_subscription(
            String, '/planning/drive_status', observe_drive, 1)
    import os
    print('controller PID', os.getpid(), time.time(), sys.argv, flush=True)
    print(json.dumps({'vehicle_controller': 'started',
                      'moving_overtake_vehicle': moving_phase}), flush=True)
    try:
        while running:
            if observer is not None:
                rclpy.spin_once(observer, timeout_sec=0.0)
            guard_static_vehicles()
            if moving_vehicle_enabled() and moving_phase != 'FAULT_HOLD':
                update_moving_vehicle()
            time.sleep(0.05)
    finally:
        if observer is not None:
            observer.destroy_node()
            rclpy.shutdown()
        if moving_vehicle_enabled():
            try:
                stop_moving_vehicle()
            except Exception as error:
                print(json.dumps({'moving_safe_stop_error': str(error)}),
                      flush=True)
        print(json.dumps({'vehicle_controller': 'stopped'}), flush=True)


if __name__ == '__main__':
    main()
