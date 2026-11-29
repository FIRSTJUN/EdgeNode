from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))

from s4_d_actuator_ack import (ActuatorAcknowledgement,
    neutral_stopped_with_brake,neutral_stop_command_acknowledged)


def state(*,throttle=0.,brake=.65,steer=0.,speed=0.):
    return {'vehicle_state':{'throttle':throttle,'brake':brake,
                             'steer':steer},
            'velocity':{'x':speed,'y':0.,'z':0.}}


def test_prearm_neutral_stop_requires_throttle_brake_steer_and_speed():
    assert neutral_stopped_with_brake(state())
    for candidate in (state(throttle=.02),state(brake=.59),
                      state(steer=.031),state(speed=.15)):
        assert not neutral_stopped_with_brake(candidate)


def test_relocation_handoff_accepts_stronger_actual_stop_brake_only():
    command={'accel':0.,'brake':.65,'steer':0.}
    assert neutral_stop_command_acknowledged(command,state(brake=1.))
    assert neutral_stop_command_acknowledged(command,state(brake=.65))
    for candidate in (state(throttle=.02,brake=1.),state(brake=.59),
                      state(brake=1.,steer=.031),state(brake=1.,speed=.15)):
        assert not neutral_stop_command_acknowledged(command,candidate)
    for unsafe in ({'accel':.01,'brake':.65,'steer':0.},
                   {'accel':0.,'brake':.59,'steer':0.},
                   {'accel':0.,'brake':.65,'steer':.031}):
        assert not neutral_stop_command_acknowledged(unsafe,state(brake=1.))


def test_ack_accepts_close_three_axis_input_and_rejects_stuck_steer():
    guard=ActuatorAcknowledgement()
    command={'accel':.4,'brake':0.,'steer':.12}
    assert guard.observe(0.,command,state(throttle=.4,brake=0.,steer=.1)) is None
    assert guard.observe(.3,command,state(throttle=.4,brake=0.,steer=.1)) is None
    assert guard.observe(1.1,command,state(throttle=.4,brake=0.,steer=.1)) is None

    guard=ActuatorAcknowledgement()
    assert guard.observe(0.,command,state(throttle=.4,brake=0.,steer=0.)) is None
    assert guard.observe(.3,command,state(throttle=.4,brake=0.,steer=0.)) is None
    assert guard.observe(.91,command,state(throttle=.4,brake=0.,steer=0.))


def test_changing_pid_commands_are_not_misreported_as_stable_ack_failure():
    guard=ActuatorAcknowledgement()
    for index in range(8):
        now=index*.2
        command={'accel':.2+.05*index,'brake':0.,'steer':.08+.02*index}
        assert guard.observe(now,command,state(throttle=0.,brake=0.,steer=0.)) is None
    assert guard.mismatch_since is None


def test_actual_case2_changing_brake_window_does_not_claim_stable_failure():
    guard=ActuatorAcknowledgement()
    batches=[
        (0.30,[(0.02,{'brake':.0796,'steer':-.0110}),
               (0.10,{'brake':.0803,'steer':-.0110}),
               (0.18,{'brake':.1878,'steer':-.0158}),
               (0.26,{'brake':.1263,'steer':-.0158})]),
        (0.55,[(0.34,{'brake':.1272,'steer':-.0158}),
               (0.43,{'brake':.1816,'steer':-.0193}),
               (0.52,{'brake':.1838,'steer':-.0223})]),
    ]
    actual=state(brake=.01,steer=-.007)
    for now,commands in batches:
        assert guard.observe_published(now,commands,actual) is None
    assert guard.mismatch_since is None


def test_bounded_command_history_accepts_normal_actuator_delay():
    guard=ActuatorAcknowledgement()
    first={'accel':.2,'brake':0.,'steer':.05}
    second={'accel':.4,'brake':0.,'steer':.12}
    assert guard.observe(0.,first,state(throttle=.2,brake=0.,steer=.05)) is None
    assert guard.observe(.2,second,state(throttle=.2,brake=0.,steer=.05)) is None
    assert guard.observe(.4,second,state(throttle=.4,brake=0.,steer=.12)) is None


def test_actual_case2_ack_accepts_intermediate_and_changing_commands():
    sampled_guard = ActuatorAcknowledgement()
    dds_guard = ActuatorAcknowledgement()
    # Commands and SDK inputs observed after 12s of the same live case2.
    rows = [
        (12.226, .48386105, 0., .6, 0., [(12.174, {'accel': .6})]),
        (12.490, 0., .28809463, .6, 0., []),
        (12.741, 0., .27450299, 0., .02843357, [
            (12.408, {'brake': .02843357}), (12.608, {'brake': .07330773})]),
        (12.947, 0., .35595554, 0., .07330773, []),
    ]
    for now, throttle, brake, actual_throttle, actual_brake, commands in rows:
        observed = state(throttle=actual_throttle, brake=actual_brake)
        old_fault = sampled_guard.observe(now, {'accel': throttle, 'brake': brake}, observed)
        assert dds_guard.observe_published(now, commands, observed) is None
        assert dds_guard.mismatch_since is None
    assert old_fault is None


def test_stale_or_future_published_commands_cannot_acknowledge_stuck_input():
    guard = ActuatorAcknowledgement()
    actual = state(brake=.8)
    assert guard.observe_published(1., [(.64, {'brake': .8}),
                                        (1.01, {'brake': .8})], actual) is None
    assert guard.mismatch_since == 1.
    for now in (1.2, 1.4):
        assert guard.observe_published(now, [(now, {'accel': .4})], actual) is None
    assert guard.observe_published(1.61, [(1.61, {'accel': .4})], actual)
