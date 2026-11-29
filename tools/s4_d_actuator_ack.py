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
    """안정된 명령 또는 제어 원본 단절에 실제 입력이 응답하지 않으면 실패한다.

    Control의 PID 출력이 변하는 동안에는 각 축이 서로 다른 주기로 반영될 수
    있으므로 한 SDK 표본과 3축 벡터가 정확히 일치한다고 요구하지 않는다. 명령이
    충분히 안정된 뒤에는 기존 0.6초 ACK 한도를 그대로 적용한다.
    """
    def __init__(self,ack_latency_s=.35,mismatch_timeout_s=.6,
                 command_stability_s=.2):
        self.commands=deque()
        self.ack_latency_s=float(ack_latency_s)
        self.mismatch_timeout_s=float(mismatch_timeout_s)
        self.command_stability_s=float(command_stability_s)
        self.mismatch_since = None
        self.mismatch_kind = None
        self.stable_command = None
        self.command_stable_since = None
        self.last_command_stamp = None

    def observe(self, now, command, state):
        return self.observe_published(now, [(now, command)], state)

    def observe_published(self, now, commands, state):
        _, actual = input_pair({}, state)
        received = [(stamp, requested_inputs(command)) for stamp, command in commands]
        if (not all(math.isfinite(x) for x in actual)
                or any(not all(math.isfinite(x) for x in (stamp, *vector))
                       for stamp, vector in received)):
            return '실제 제어 입력이 유한수가 아님'
        usable = [(stamp, vector) for stamp, vector in received
                  if 0. <= now-stamp <= self.ack_latency_s]
        for stamp, vector in sorted(usable):
            if self.last_command_stamp is not None and stamp <= self.last_command_stamp:
                continue
            if (self.stable_command is None
                    or any(abs(before-after)>limit for before,after,limit in
                           zip(self.stable_command,vector,(.05,.05,.03)))):
                self.stable_command = vector
                self.command_stable_since = stamp
            self.last_command_stamp = stamp
        self.commands.extend(usable)
        self.commands = deque((stamp, vector) for stamp, vector in self.commands
                              if 0. <= now - stamp <= self.ack_latency_s)
        matched=any(all(abs(want-got)<=limit
            for want,got,limit in zip(candidate,actual,(.05,.05,.03)))
            for _,candidate in self.commands)
        if matched:
            self.mismatch_since = None
            self.mismatch_kind = None
            return None
        command_stable = bool(self.commands and
            self.command_stable_since is not None and
            now-self.command_stable_since >= self.command_stability_s)
        if self.commands and not command_stable:
            # A prior missing-command interval remains a fault until an actual
            # ACK arrives.  Ordinary PID changes cannot accumulate a false
            # "stable command" timeout.
            if self.mismatch_kind != 'missing':
                self.mismatch_since = None
                self.mismatch_kind = None
            return None
        kind = 'stable' if command_stable else 'missing'
        if self.mismatch_since is None:
            self.mismatch_since = now
            self.mismatch_kind = kind
        elif self.mismatch_kind != kind:
            # A missing-command interval followed by a stable but still
            # unacknowledged command is one continuous absence of ACK.
            if self.mismatch_kind == 'missing' and kind == 'stable':
                self.mismatch_kind = kind
            else:
                self.mismatch_since = now
                self.mismatch_kind = kind
        if now-self.mismatch_since >= self.mismatch_timeout_s:
            if kind == 'missing':
                return '신선한 ROS 제어 원본이 실제 ACK 창에 없음'
            return '안정된 ROS 가속·브레이크·조향 명령이 실제 MORAI 입력에 반영되지 않음'
        return None


def stopped_with_brake(state):
    return measured_speed(state) < .15 and state.get('vehicle_state', {}).get('brake', 0.) >= .6


def neutral_stopped_with_brake(state):
    controls=state.get('vehicle_state',{})
    return bool(stopped_with_brake(state)
        and abs(float(controls.get('throttle',0.)))<=.01
        and abs(float(controls.get('steer',0.)))<=.03)


def neutral_stop_command_acknowledged(command, state):
    """Accept a safe stopped handoff even when MORAI saturates the brake.

    Relocation can hold the actual brake above the ROS stop request.  That is
    a safe one-sided response, not a failed drive-control acknowledgement.
    Exact three-axis tracking remains the responsibility of
    :class:`ActuatorAcknowledgement` after drive is armed.
    """
    requested = requested_inputs(command)
    actual = state.get('vehicle_state', {})
    return bool(requested[0] == 0.
        and requested[1] >= .6
        and abs(requested[2]) <= .03
        and neutral_stopped_with_brake(state)
        and float(actual.get('brake', 0.)) >= requested[1] - .05)
