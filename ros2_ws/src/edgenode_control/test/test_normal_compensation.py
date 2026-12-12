"""NORMAL response compensation and pedal anti-windup preserve S4 gates."""
import math

import pytest
from std_msgs.msg import String

from edgenode_control.control_node import (
    BrakeHysteresis,PID,directionally_consistent_pedal)
from edgenode_control.pure_pursuit import PurePursuit
import test_control_node as control_tests


def test_zero_prediction_is_exactly_the_existing_pp():
    pp=PurePursuit();points=[(0.,1.,0.),(20.,1.,0.)]
    assert pp.compute_compensated(points,0.,0.,0.,speed_kmh=30.,measured_curvature=0.,
        prediction_time_sec=0.)==pp.compute(points,0.,0.,0.)


def test_prediction_preserves_measured_tracking_error_and_exact_arc_motion():
    points=[(float(x),0.,0.) for x in range(41)]
    result=PurePursuit().compute_compensated(points,0.,1.,0.,speed_kmh=36.,
        measured_curvature=.1,prediction_time_sec=.2)
    assert result['nearest_distance_m']==pytest.approx(1.)
    assert result['predicted_nearest_distance_m']>1.
    assert result['prediction_pose']==pytest.approx((10*math.sin(.2),1+10*(1-math.cos(.2)),.2))


@pytest.mark.parametrize('time',[-.1,.6,math.nan,True])
def test_invalid_prediction_never_produces_steering(time):
    assert PurePursuit().compute_compensated([(0.,0.,0.),(20.,0.,0.)],0.,0.,0.,
        speed_kmh=30.,measured_curvature=0.,prediction_time_sec=time) is None


@pytest.mark.parametrize('error',[30.,-30.])
def test_saturated_pedals_do_not_accumulate_windup(error):
    pid=PID(.14,.015,.02,12.)
    for _ in range(100):pid.update(error,.033,output_limits=(-.8,.6))
    assert pid.integral==0.
    pid.update(.1,.033,output_limits=(-.8,.6))
    # A sudden sign change can saturate the derivative for one sample.
    pid.update(.1,.033,output_limits=(-.8,.6))
    assert 0<pid.integral<.01


def test_measurement_derivative_does_not_kick_on_target_step():
    pid=PID(.14,.015,.02,12.)
    pid.update(0.,.1,measurement=30.)
    stepped=pid.update(-2.,.1,measurement=30.)
    proportional_integral=pid.kp*-2.+pid.ki*pid.integral
    assert stepped==pytest.approx(proportional_integral)
    assert -.8<stepped<0.


def test_measurement_derivative_uses_source_interval_and_holds_between_samples():
    pid=PID(0.,0.,1.,12.)
    assert pid.update(0.,.033,measurement=30.,measurement_stamp_ns=1_000_000_000)==0.
    sampled=pid.update(0.,.033,measurement=31.,measurement_stamp_ns=1_100_000_000)
    repeated=pid.update(0.,.033,measurement=31.,measurement_stamp_ns=1_100_000_000)
    assert sampled==pytest.approx(-10.)
    assert repeated==sampled


def test_measurement_derivative_filter_uses_source_interval_and_holds_result():
    pid=PID(0.,0.,1.,12.)
    options=dict(derivative_filter_time_constant_sec=.1)
    assert pid.update(0.,.033,measurement=30.,
        measurement_stamp_ns=1_000_000_000,**options)==0.
    sampled=pid.update(0.,.033,measurement=31.,
        measurement_stamp_ns=1_100_000_000,**options)
    repeated=pid.update(0.,.033,measurement=31.,
        measurement_stamp_ns=1_100_000_000,**options)
    assert pid.raw_derivative==pytest.approx(-10.)
    assert pid.filtered_derivative==pytest.approx(-5.)
    assert sampled==pytest.approx(-5.)
    assert repeated==sampled


def test_measurement_derivative_filter_reduces_sample_rate_brake_toggling():
    raw=PID(.14,.015,.02,12.)
    filtered=PID(.14,.015,.02,12.)
    raw_braking=[];filtered_braking=[]
    for sample in range(80):
        stamp=1_000_000_000+sample*100_000_000
        target=40.-.25*sample
        measured=target+1.5+(.35 if sample%2 else -.35)
        error=target-measured
        raw_effort=raw.update(error,.1,measurement=measured,
            measurement_stamp_ns=stamp)
        filtered_effort=filtered.update(error,.1,measurement=measured,
            measurement_stamp_ns=stamp,
            derivative_filter_time_constant_sec=.1)
        raw_braking.append(directionally_consistent_pedal(raw_effort,error,.5)<0.)
        filtered_braking.append(
            directionally_consistent_pedal(filtered_effort,error,.5)<0.)
    raw_rises=sum(value and not raw_braking[index-1]
        for index,value in enumerate(raw_braking) if index)
    filtered_rises=sum(value and not filtered_braking[index-1]
        for index,value in enumerate(filtered_braking) if index)
    assert filtered_rises<raw_rises
    assert filtered_rises<=1


def test_measurement_source_clock_reset_starts_a_new_derivative_epoch():
    pid=PID(0.,0.,1.,12.)
    pid.update(0.,.033,measurement=30.,measurement_stamp_ns=2_000_000_000)
    assert pid.update(0.,.033,measurement=31.,measurement_stamp_ns=2_100_000_000)==pytest.approx(-10.)
    assert pid.update(0.,.033,measurement=40.,measurement_stamp_ns=1_000_000_000)==0.


@pytest.mark.parametrize('tau',[-.1,2.1,math.nan,math.inf,True,'0.1'])
def test_invalid_derivative_filter_fails_before_mutating_history(tau):
    pid=PID(.14,.015,.02,12.)
    before=vars(pid).copy()
    assert math.isnan(pid.update(1.,.1,
        derivative_filter_time_constant_sec=tau))
    assert vars(pid)==before


def _brake_hysteresis_apply(hysteresis,requested_brake,speed_error_kmh,
                            target_decreasing=False):
    return hysteresis.apply(requested_brake=requested_brake,
        speed_error_kmh=speed_error_kmh,
        target_decreasing=target_decreasing,
        entry_error_kmh=.5,release_error_kmh=.5,
        hard_release_error_kmh=2.,minimum_brake=.07)


def test_brake_hysteresis_enters_with_minimum_and_preserves_stronger_demand():
    hysteresis=BrakeHysteresis()
    assert _brake_hysteresis_apply(hysteresis,.02,-.6)==pytest.approx(.07)
    assert hysteresis.active
    assert _brake_hysteresis_apply(hysteresis,.3,-.7)==pytest.approx(.3)


def test_brake_hysteresis_holds_falling_target_until_normal_release():
    hysteresis=BrakeHysteresis()
    assert _brake_hysteresis_apply(hysteresis,.1,-.6,
        target_decreasing=True)==pytest.approx(.1)
    assert _brake_hysteresis_apply(hysteresis,0.,.6,
        target_decreasing=True)==pytest.approx(.07)
    assert hysteresis.active
    assert _brake_hysteresis_apply(hysteresis,0.,.6,
        target_decreasing=False)==0.
    assert not hysteresis.active


def test_brake_hysteresis_hard_release_overrides_falling_target():
    hysteresis=BrakeHysteresis()
    _brake_hysteresis_apply(hysteresis,.1,-.6,target_decreasing=True)
    assert _brake_hysteresis_apply(hysteresis,0.,2.,
        target_decreasing=True)==0.
    assert not hysteresis.active


def test_brake_hysteresis_reset_clears_active_state():
    hysteresis=BrakeHysteresis()
    _brake_hysteresis_apply(hysteresis,.1,-.6)
    hysteresis.reset()
    assert not hysteresis.active
    assert _brake_hysteresis_apply(hysteresis,0.,0.)==0.


@pytest.mark.parametrize(('field','invalid'),[
    ('requested_brake',math.nan),('speed_error_kmh',math.inf),
    ('target_decreasing',1),('entry_error_kmh',-.1),
    ('release_error_kmh',-.1),('hard_release_error_kmh',-.1),
    ('minimum_brake',-.1)])
def test_invalid_brake_hysteresis_input_fails_before_mutating_state(field,invalid):
    hysteresis=BrakeHysteresis()
    _brake_hysteresis_apply(hysteresis,.1,-.6)
    arguments=dict(requested_brake=0.,speed_error_kmh=0.,
        target_decreasing=False,entry_error_kmh=.5,
        release_error_kmh=.5,hard_release_error_kmh=2.,
        minimum_brake=.07)
    arguments[field]=invalid
    before=vars(hysteresis).copy()
    assert hysteresis.apply(**arguments) is None
    assert vars(hysteresis)==before


@pytest.mark.parametrize(('pedal','error','expected'),[
    (-.8,1.,0.),(.6,-1.,0.),(.4,1.,.4),(-.3,-1.,-.3),
    (.6,.5,0.),(-.8,-.5,0.)])
def test_derivative_damping_never_reverses_pedal_direction(
        pedal,error,expected):
    assert directionally_consistent_pedal(pedal,error,.5)==expected


@pytest.mark.parametrize(('pedal','error','deadband'),[
    (math.nan,1.,.5),(0.,math.inf,.5),(0.,1.,-.1)])
def test_invalid_pedal_direction_input_fails_closed(pedal,error,deadband):
    assert directionally_consistent_pedal(pedal,error,deadband) is None


@pytest.fixture
def control():
    case=control_tests.ControlNodeTest();case.setUp()
    try:yield case
    finally:case.doCleanups()


def test_prediction_is_normal_only_and_stale_state_falls_back(control):
    case=control;n=case.node;case.parameters['normal_prediction_time_sec']=.1
    n.current_speed_kmh=20.;n.target_speed_kmh=20.
    n.avoidance_state_cb(String(data='NORMAL'))
    case.command();assert n.pure_pursuit.compute_compensated.call_count==1
    n.avoidance_state_cb(String(data='AVOID_ENTRY'))
    case.command();assert n.pure_pursuit.compute_compensated.call_count==1
    n.avoidance_state_cb(String(data='NORMAL'))
    n._avoidance_state_stamp_ns=case.now-700_000_000
    case.command();assert n.pure_pursuit.compute_compensated.call_count==1


def test_normal_physical_steering_does_not_raise_s4_limit(control):
    case=control;n=case.node;case.parameters['normal_max_front_steer_normalized']=1.
    n.target_speed_kmh=10.;case.set_path([(5.*math.sin(i*.05),5.*(1-math.cos(i*.05)),0.) for i in range(41)])
    n.avoidance_state_cb(String(data='NORMAL'));normal=case.command()
    assert .7<abs(normal.front_steer)<=1.
    n.avoidance_state_cb(String(data='AVOID_ENTRY'));avoid=case.command()
    assert abs(avoid.front_steer)<=.7
