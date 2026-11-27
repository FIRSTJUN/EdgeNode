"""실제 D 복귀 뒤 생산 노드의 목적지 정지만 관측한다."""
import math


class GoalObservation:
    def __init__(self):
        self.hold_since = None

    def observe(self, values, now, *, overtake_return_verified):
        goal = values.get('/planning/goal_state', {})
        speed = values.get('/ego_vehicle_status', {}).get('speed_kmh')
        position = goal.get('position_error_m')
        heading = goal.get('heading_error_rad')
        command = values.get('/ctrl_cmd', {})
        sensor = values.get('/planning/s4_sensor_state', {})
        finite = all(type(x) in (int, float) and math.isfinite(x)
                     for x in (now, speed, position, heading))
        terminal = (values.get('/planning/fsm_state'),
                    values.get('/planning/drive_status'))
        arrived = (overtake_return_verified and finite
                   # The unchanged producer may retain a short local path.
                   # ACTIVE describes path/speed availability, not motion:
                   # it is terminal only with the explicit GOAL_REACHED FSM.
                   and goal.get('phase') == 'GOAL_REACHED'
                   and terminal in (('WAIT_FOR_LOCAL_PATH', 'NOT_READY'),
                                    ('GOAL_REACHED', 'NOT_READY'),
                                    ('GOAL_REACHED', 'ACTIVE'))
                   and goal.get('reached') is True
                   and 0. <= speed <= .15 and 0. <= position <= .8
                   and 0. <= heading <= math.radians(8.)
                   and values.get('/planning/target_speed') == 0.
                   and command.get('accel') == 0. and command.get('brake', 0.) >= .6
                   and sensor.get('ready') is True and not sensor.get('latched_reason'))
        if not arrived or self.hold_since is not None and now < self.hold_since:
            self.hold_since = None
            return None
        if self.hold_since is None:
            self.hold_since = now
        if now - self.hold_since < 5.:
            return None
        return dict(goal, verified_hold_s=now-self.hold_since,
                    observed_before_supervisor_stop=True)
