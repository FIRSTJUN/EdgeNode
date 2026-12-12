"""D 시험 종료: 실제 제동을 확인하며 기존 ROS 정지 계약을 유지한다.

Planning 입력이나 주행 허가에는 관여하지 않는다. ROS 제어 발행자를 추가하지
않으며, 이미 사용하던 SDK 비상 제동을 제어 반영 실패 시 먼저 요청한다.
"""
import time

from s4_d_actuator_ack import neutral_stopped_with_brake


def _ros_stop_observed(monitor, now):
    """Confirm the ROS stop contract without requiring an unrelated FSM refresh.

    ``Monitor.stopped`` historically routes through ``fresh()``, which also
    requires a recently republished FSM state.  The FSM topic can be quiet
    after a transition while Ego status, target speed and CtrlCmd remain fresh.
    Those three live topics are the actual ROS stop contract.
    """
    if monitor.stopped():
        return True
    values = getattr(monitor, 'values', {})
    received = getattr(monitor, 'received', None)
    topics = ('/ego_vehicle_status', '/planning/target_speed', '/ctrl_cmd')
    if not isinstance(received, dict) or any(topic not in values for topic in topics):
        return False
    if any(received.get(topic) is None or not 0. <= now-received[topic] <= .6
           for topic in topics):
        return False
    ego = values['/ego_vehicle_status']; command = values['/ctrl_cmd']
    return bool(ego.get('speed_kmh', float('inf')) < .2
        and values['/planning/target_speed'] == 0.
        and command.get('accel') == 0. and command.get('brake', 0.) >= .6)


def request_parked_brake(call, actor, *, clock=time.monotonic,
                         sleeper=time.sleep, settle_timeout_s=2.):
    """장면 복원 중에도 제동·P단을 명시적으로 유지한다.

    SetTransform 직후에는 MORAI 물리 엔진이 짧은 settle 속도를 보고할 수 있다.
    제동 요청 뒤 기존 실제 정지 한도를 만족할 때까지만 bounded wait하고,
    움직이는 동안에는 P단을 절대 요청하지 않는다.
    """
    brake = call('actor.Actor', 'ControlVehicle', dict(actor_info=actor,
        long_cmd_type='LONG_CMD_TYPE_THROTTLE', throttle=0., brake=.8, steer=0.))
    started = clock();samples = 0
    while True:
        actual = call('actor.Actor', 'GetActorState', actor);samples += 1
        if neutral_stopped_with_brake(actual):break
        if clock()-started >= settle_timeout_s:
            raise RuntimeError('P단 요청 전 실제 브레이크·정지 확인 실패')
        sleeper(.05)
    park = call('actor.Actor', 'SetVehicleGear', dict(actor_info=actor, gear='GEAR_MODE_P'))
    return dict(brake=brake, actual_stopped_before_park=actual, park=park,
                settle_samples=samples, settle_elapsed_s=clock()-started,
                settle_timeout_s=settle_timeout_s)


def stop_with_actual_ack(monitor, actor, call, *, clock=time.monotonic,
                         allow_sdk_emergency=True):
    """원래 8초 정지 상한·0.5초 유지와 실제 ACK를 함께 검사한다.

    원래 Control watchdog과 같은 0.6초 안에 실제 브레이크 반영이 확인되지
    않으면 SDK 비상 제동을 요청한다. RPC 완료만으로 정지 성공을 판정하지 않는다.
    """
    monitor.set_parameters_remote({'enable_drive': False})
    start = clock()
    proof = dict(success=False, rows=[], ros_stop_confirmed=False,
                 actual_stop_confirmed=False, emergency_brake_requested=False,
                 sdk_emergency_allowed=bool(allow_sdk_emergency))
    stable = None
    next_query = start
    while clock() - start < 8.:
        monitor.spin(.05)
        now = clock()
        if now < next_query:
            continue
        next_query = now + .1
        row = dict(elapsed_s=now-start, command=dict(monitor.values.get('/ctrl_cmd', {})))
        try:
            actual = call('actor.Actor', 'GetActorState', actor)
            row['actual'] = actual
            state = actual.get('vehicle_state', {})
            control_ack = (state.get('brake', 0.) >= .6
                and state.get('throttle', 0.) == 0.
                and abs(state.get('steer',0.))<=.03)
            actual_stopped = control_ack and neutral_stopped_with_brake(actual)
        except Exception as error:
            row['actual_query_error'] = repr(error)
            control_ack = actual_stopped = False
        ros_stopped = _ros_stop_observed(monitor, now)
        proof['rows'].append(row)
        proof.update(ros_stop_confirmed=ros_stopped, actual_stop_confirmed=actual_stopped)
        stable = (stable if stable is not None else now) if ros_stopped and actual_stopped else None
        if stable is not None and now-stable >= .5:
            proof['success'] = True
            break
        if (allow_sdk_emergency and not proof['emergency_brake_requested']
                and not control_ack
                and (now-start >= .6 or 'actual_query_error' in row)):
            proof['emergency_brake_requested'] = True
            proof['emergency_brake_requested_elapsed_s'] = clock()-start
            try:
                proof['emergency_brake_reply'] = call('actor.Actor', 'ControlVehicle',
                    dict(actor_info=actor, long_cmd_type='LONG_CMD_TYPE_THROTTLE',
                         throttle=0., brake=1., steer=0.))
            except Exception as error:
                proof['emergency_brake_error'] = repr(error)
    proof['elapsed_s'] = clock()-start
    return proof
