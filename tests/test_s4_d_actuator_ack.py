import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from s4_d_actuator_ack import ActuatorAcknowledgement, stopped_with_brake


def state(throttle=0., brake=0., speed=0.):
    return dict(vehicle_state=dict(throttle=throttle,brake=brake),velocity=dict(x=speed))


def test_missing_default_zero_fields_does_not_ack_brake():
    assert not stopped_with_brake(dict(vehicle_state={},velocity={}))


def test_physical_motion_does_not_ack_stop():
    assert not stopped_with_brake(state(brake=.8,speed=.2))
    assert stopped_with_brake(state(brake=.8))


def test_persistent_missing_throttle_is_failure():
    guard=ActuatorAcknowledgement();command=dict(accel=.6,brake=0.)
    assert guard.observe(0.,command,state()) is None
    assert guard.observe(.3,command,state()) is None
    assert guard.observe(.8,command,state()) is None
    assert guard.observe(1.1,command,state())


def test_delayed_ack_clears_mismatch():
    guard=ActuatorAcknowledgement();command=dict(accel=0.,brake=.8)
    for t in [0.,.3,.6]:assert guard.observe(t,command,state()) is None
    assert guard.observe(.7,command,state(brake=.8)) is None
    assert guard.observe(1.2,command,state(brake=.8)) is None


def test_changed_command_is_not_compared_to_previous_ack():
    guard=ActuatorAcknowledgement()
    assert guard.observe(0.,dict(accel=.6),state()) is None
    assert guard.observe(.3,dict(accel=.6),state()) is None
    assert guard.observe(.9,dict(accel=0.,brake=.65),state(throttle=.6)) is None
    assert guard.observe(1.1,dict(accel=0.,brake=.65),state(brake=.65)) is None


def test_nonfinite_inputs_fail():
    assert ActuatorAcknowledgement().observe(0.,dict(accel=float('nan')),state())
