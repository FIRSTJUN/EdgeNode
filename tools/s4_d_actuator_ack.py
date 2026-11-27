"""D 실험용 실제 MORAI 입력 확인. Planning에 정답을 전달하지 않는다."""
from collections import deque
import math


def measured_speed(state):
    return math.sqrt(sum(float(v)**2 for v in state.get('velocity', {}).values()))


def requested_inputs(command):
    return tuple(float(command.get(key, 0.)) for key in ('accel', 'brake', 'steer'))


def input_pair(command, state):
    actual = state.get('vehicle_state', {})
    return (requested_inputs(command),
            (float(actual.get('throttle', 0.)),
             float(actual.get('brake', 0.)),
             float(actual.get('steer', 0.))))


class ActuatorAcknowledgement:
    """짧은 전달 지연창의 어느 명령에도 실제 입력이 응답하지 않으면 실패한다."""
    def __init__(self,ack_latency_s=.35,mismatch_timeout_s=.6):
        self.commands=deque()
        self.ack_latency_s=float(ack_latency_s)
        self.mismatch_timeout_s=float(mismatch_timeout_s)
        self.mismatch_since = None

    def observe(self, now, command, state):
        return self.observe_published(now, [(now, command)], state)

    def observe_published(self, now, commands, state):
        _, actual = input_pair({}, state)
        received = [(stamp, requested_inputs(command)) for stamp, command in commands]
        if (not all(math.isfinite(x) for x in actual)
                or any(not all(math.isfinite(x) for x in (stamp, *vector))
                       for stamp, vector in received)):
            return '실제 제어 입력이 유한수가 아님'
        self.commands.extend(received)
        self.commands = deque((stamp, vector) for stamp, vector in self.commands
                              if 0. <= now - stamp <= self.ack_latency_s)
        matched=any(all(abs(want-got)<=limit
            for want,got,limit in zip(candidate,actual,(.05,.05,.03)))
            for _,candidate in self.commands)
        if matched:
            self.mismatch_since = None
            return None
        if self.mismatch_since is None:
            self.mismatch_since = now
        if now-self.mismatch_since >= self.mismatch_timeout_s:
            return '안정된 ROS 가속·브레이크·조향 명령이 실제 MORAI 입력에 반영되지 않음'
        return None


def stopped_with_brake(state):
    return measured_speed(state) < .15 and state.get('vehicle_state', {}).get('brake', 0.) >= .6


def neutral_stopped_with_brake(state):
    controls=state.get('vehicle_state',{})
    return bool(stopped_with_brake(state)
        and abs(float(controls.get('throttle',0.)))<=.01
        and abs(float(controls.get('steer',0.)))<=.03)
