"""실제 MORAI 제어 고정 실패의 정지·복원 계약 회귀."""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from s4_d_actual_stop import stop_with_actual_ack, request_parked_brake


class Clock:
    def __init__(self): self.now = 0.
    def __call__(self): return self.now


class Monitor:
    def __init__(self, clock):
        self.clock = clock
        self.values = {'/ctrl_cmd': dict(accel=0., brake=.8, steer=0.)}
        self.disabled = False
        self.stationary = False
    def set_parameters_remote(self, params):
        assert params == {'enable_drive': False}
        self.disabled = True
    def spin(self, duration): self.clock.now += duration
    def stopped(self): return self.disabled and self.stationary


def state(brake=0., speed=20., throttle=.10158128):
    return dict(velocity=dict(x=speed, y=0., z=0.),
                vehicle_state=dict(brake=brake, throttle=throttle))


def test_frozen_actual_inputs_get_emergency_brake_before_old_eight_second_wait():
    clock = Clock(); monitor = Monitor(clock); calls = []
    def call(service, method, data):
        calls.append((clock(), method, data))
        if method == 'ControlVehicle':
            monitor.stationary = True
            return {'status': 'STATUS_CODE_SUCCESS'}
        return state(1., 0., 0.) if monitor.stationary else state()
    result = stop_with_actual_ack(monitor, {'id': {'value': 'Ego'}}, call, clock=clock)
    assert result['success'] and result['emergency_brake_requested']
    assert .6 <= result['emergency_brake_requested_elapsed_s'] < .8
    assert 1. <= result['elapsed_s'] < 2.
    brake = next(data for _, method, data in calls if method == 'ControlVehicle')
    assert brake['brake'] == 1. and brake['throttle'] == 0. and brake['steer'] == 0.


def test_normal_ros_brake_ack_needs_both_actual_and_ros_stable_stop():
    clock = Clock(); monitor = Monitor(clock); monitor.stationary = True
    def call(service, method, data):
        assert method == 'GetActorState'
        return state(.8, 0., 0.)
    result = stop_with_actual_ack(monitor, {}, call, clock=clock)
    assert result['success'] and not result['emergency_brake_requested']
    assert result['elapsed_s'] >= .5


def test_ros_only_stop_never_requests_sdk_emergency_control():
    clock = Clock(); monitor = Monitor(clock); calls = []
    def call(service, method, data):
        calls.append(method)
        assert method == 'GetActorState'
        return state()
    result = stop_with_actual_ack(
        monitor, {}, call, clock=clock, allow_sdk_emergency=False)
    assert not result['success'] and not result['emergency_brake_requested']
    assert result['sdk_emergency_allowed'] is False
    assert set(calls) == {'GetActorState'}


def test_quiet_fsm_does_not_hide_fresh_ros_and_actual_stop():
    clock = Clock(); monitor = Monitor(clock); monitor.stationary = True
    monitor.values.update({
        '/ego_vehicle_status': {'speed_kmh': 0.},
        '/planning/target_speed': 0.,
        '/ctrl_cmd': {'accel': 0., 'brake': .8, 'steer': 0.},
    })
    monitor.received = {topic: 0. for topic in
        ('/ego_vehicle_status', '/planning/target_speed', '/ctrl_cmd')}
    monitor.stopped = lambda: False  # stale, unrelated FSM topic
    original_spin = monitor.spin
    def spin(duration):
        original_spin(duration)
        for topic in monitor.received: monitor.received[topic] = clock()
    monitor.spin = spin
    def call(service, method, data):
        assert method == 'GetActorState'
        return state(.8, 0., 0.)
    result = stop_with_actual_ack(monitor, {}, call, clock=clock)
    assert result['success'] and result['ros_stop_confirmed']


def test_successful_rpc_without_actual_brake_is_never_stop_success():
    clock = Clock(); monitor = Monitor(clock); monitor.stationary = True
    def call(service, method, data):
        return {'status': 'STATUS_CODE_SUCCESS'} if method == 'ControlVehicle' else state()
    result = stop_with_actual_ack(monitor, {}, call, clock=clock)
    assert not result['success'] and not result['actual_stop_confirmed']
    assert result['emergency_brake_requested'] and result['elapsed_s'] >= 8.


def test_braked_actual_motion_does_not_pass_or_trigger_unneeded_override():
    clock = Clock(); monitor = Monitor(clock)
    def call(service, method, data):
        assert method == 'GetActorState'
        return state(.8, 3., 0.)
    result = stop_with_actual_ack(monitor, {}, call, clock=clock)
    assert not result['success'] and not result['emergency_brake_requested']


def test_lost_actual_query_attempts_brake_and_never_grants_success():
    clock = Clock(); monitor = Monitor(clock); monitor.stationary = True
    def call(service, method, data):
        if method == 'GetActorState': raise TimeoutError('actual unavailable')
        return {'status': 'STATUS_CODE_SUCCESS'}
    result = stop_with_actual_ack(monitor, {}, call, clock=clock)
    assert not result['success'] and result['emergency_brake_requested']
    assert result['emergency_brake_requested_elapsed_s'] < .1


def test_restore_requests_brake_then_park_with_no_positive_input():
    calls = []
    def call(service, method, data):
        calls.append((method, data))
        return state(.8, 0., 0.) if method == 'GetActorState' else {'status': 'STATUS_CODE_SUCCESS'}
    request_parked_brake(call, {'id': {'value': 'Ego'}})
    assert [method for method, _ in calls] == ['ControlVehicle', 'GetActorState', 'SetVehicleGear']
    assert calls[0][1]['throttle'] == 0. and calls[0][1]['brake'] == .8
    assert calls[2][1]['gear'] == 'GEAR_MODE_P'


def test_restore_never_requests_park_while_actual_vehicle_is_moving():
    import pytest
    calls = [];clock = Clock()
    def call(service, method, data):
        calls.append(method)
        return state(.8, 5., 0.) if method == 'GetActorState' else {'status': 'STATUS_CODE_SUCCESS'}
    def sleeper(duration): clock.now += duration
    with pytest.raises(RuntimeError, match='P단 요청 전'):
        request_parked_brake(call, {}, clock=clock, sleeper=sleeper)
    assert calls[0] == 'ControlVehicle' and calls.count('GetActorState') > 1
    assert 'SetVehicleGear' not in calls


def test_restore_waits_for_transform_settle_before_requesting_park():
    calls = [];clock = Clock();queries = 0
    def call(service, method, data):
        nonlocal queries
        calls.append(method)
        if method == 'GetActorState':
            queries += 1
            return state(.8, 1. if queries < 4 else 0., 0.)
        return {'status': 'STATUS_CODE_SUCCESS'}
    def sleeper(duration): clock.now += duration
    result = request_parked_brake(call, {}, clock=clock, sleeper=sleeper)
    assert result['settle_samples'] == 4 and result['settle_elapsed_s'] >= .15
    assert calls[-1] == 'SetVehicleGear'
