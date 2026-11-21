"""D 실험용 실제 MORAI 입력 확인. Planning에 정답을 전달하지 않는다."""
import math


def measured_speed(state):
    return math.sqrt(sum(float(v)**2 for v in state.get('velocity', {}).values()))


def input_pair(command, state):
    actual = state.get('vehicle_state', {})
    return ((float(command.get('accel', 0.)), float(command.get('brake', 0.))),
            (float(actual.get('throttle', 0.)), float(actual.get('brake', 0.))))


class ActuatorAcknowledgement:
    """같은 명령이 안정된 뒤에도 실제 입력이 다르면 시험을 실패시킨다."""
    def __init__(self):
        self.command = None
        self.since = None
        self.mismatch_since = None

    def observe(self, now, command, state):
        expected, actual = input_pair(command, state)
        if not all(math.isfinite(x) for x in (*expected, *actual)):
            return '실제 제어 입력이 유한수가 아님'
        if self.command is None or max(abs(a-b) for a,b in zip(expected,self.command)) > .01:
            self.command, self.since, self.mismatch_since = expected, now, None
        if max(abs(a-b) for a,b in zip(expected,actual)) <= .05:
            self.mismatch_since = None
            return None
        if now-self.since < .25:
            return None
        if self.mismatch_since is None:
            self.mismatch_since = now
        if now-self.mismatch_since >= .75:
            return '안정된 ROS 가속·브레이크 명령이 실제 MORAI 입력에 반영되지 않음'
        return None


def stopped_with_brake(state):
    return measured_speed(state) < .15 and state.get('vehicle_state', {}).get('brake', 0.) >= .6
