import math
import pytest
from edgenode_control.steering_dynamics import SteeringDynamics,SteeringDynamicsConfig,corner_preview
from edgenode_control.pure_pursuit import PurePursuit
from offline.reference_steering_c import SteeringDynamics as PreviousC
from offline.compare_corner_approach import cases,simulate
from offline.compare_steering import path_from_segments


def test_preview_disabled_exactly_recovers_previous_c_math():
    previous=PreviousC();new=SteeringDynamics(SteeringDynamicsConfig(corner_preview_distance_m=0.,corner_response_gain_m=4.))
    points,_=path_from_segments([(6.,0.),(15.,1/12),(20.,0.)]);pp=PurePursuit();projection=pp.compute(points,0.,0.,0.)
    for _ in range(40):
        a=previous.preview(points,projection,2.5,2.5,10.,1/30)
        b=new.preview(points,projection,2.5,2.5,10.,1/30)
        assert a['lookahead_m']==pytest.approx(b['lookahead_m'],abs=1e-12)
        assert previous.shape(.4,20.,.12,1/30,'C')['command']==pytest.approx(new.shape(.4,20.,.12,1/30,'C')['command'],abs=1e-12)


def test_long_preview_prepares_response_without_creating_steering_on_straight():
    points,_=path_from_segments([(14.,0.),(15.,1/7),(20.,0.)]);pp=PurePursuit();projection=pp.compute(points,0.,0.,0.)
    p=SteeringDynamics(SteeringDynamicsConfig(corner_preview_distance_m=20.,corner_response_gain_m=4.))
    r=p.preview(points,projection,2.5,2.5,10.,1/30)
    assert r['lead_curvature']>0 and r['bend_distance_m']>8.
    assert p.approach_curvature>0
    assert p.shape(0.,30.,0.,1/30,'C')['command']==0.


def test_s_bend_does_not_expand_preview_for_a_nonexistent_straight_exit():
    points,_=path_from_segments([(40.,0.),(18*math.pi/3,1/18),(36*math.pi/3,-1/18),(25.,0.)])
    r=corner_preview(points,45.,20.)
    assert r['lead_curvature']>0 and r['bend_exit_distance_m'] is None


def test_true_curve_to_straight_exit_is_visible_before_end():
    points,turns=path_from_segments([(40.,0.),(7*math.pi/2,1/7),(30.,0.)])
    r=corner_preview(points,turns[0][1]-4.,20.)
    assert r['bend_exit_distance_m'] is not None
    assert 0<r['bend_exit_distance_m']<10.


@pytest.mark.parametrize('field',['corner_preview_distance_m','corner_response_gain_m'])
@pytest.mark.parametrize('bad',[-1.,math.nan,math.inf,True,'bad',10**400])
def test_bad_approach_settings_fail_closed(field,bad):
    cfg=SteeringDynamicsConfig();setattr(cfg,field,bad)
    assert not cfg.valid()


def test_approach_filter_rejects_noisy_feedback_as_a_reason_to_weaken_apex_filter():
    p=SteeringDynamics(SteeringDynamicsConfig(corner_preview_distance_m=20.,corner_response_gain_m=4.))
    p.filtered_curvature=.05;p.approach_curvature=0.
    r=p.shape(.7,30.,.3,1/30,'C')
    old=PreviousC().shape(.7,30.,.3,1/30,'C')
    assert r['filter_tau_sec']>old['filter_tau_sec']
    for _ in range(300):r=p.shape(.7,30.,.3,1/30,'C')
    assert r['command']==pytest.approx(.7,abs=1e-10)


CASES={r[0]:r for r in cases()}
@pytest.mark.parametrize('name',list(CASES))
def test_selected_approach_controller_preserves_tracking_and_amplitude(name):
    case=CASES[name];speed=case[3][1]
    baseline,_=simulate(case,speed,'A',True);selected,_=simulate(case,speed,'C',True)
    assert selected['failure'] is None and selected['completed']
    assert selected['max_steering']<=.7
    assert selected['path_rms_error_m']<=baseline['path_rms_error_m']+.03
    assert selected['apex_rms_error_m'] is None or selected['apex_rms_error_m']<=baseline['apex_rms_error_m']+.015
    if name=='straight':assert selected['steering_rms']<=baseline['steering_rms']*1.01
    if name in ('corner_90','entry','s_bend'):
        a,_=simulate(case,speed,'A',False);b,_=simulate(case,speed,'C',False)
        assert b['final_start_distance_m']>=a['final_start_distance_m']+.08


def test_corner_preparation_keeps_longer_target_until_approach_then_reaches_apex_minimum():
    case=CASES['corner_90'];speed=10
    _,a=simulate(case,speed,'A',False);_,b=simulate(case,speed,'C',False)
    nearest=lambda rows,s:min(rows,key=lambda r:abs(r['progress']-s))
    entry=case[2][0][0];apex=sum(case[2][0])/2
    assert nearest(b,entry-4)['lookahead']>nearest(a,entry-4)['lookahead']
    assert nearest(b,apex)['lookahead']<2.6


def test_projection_first_path_still_recognizes_apex_curvature():
    points,_=path_from_segments([(12.,1/7),(25.,0.)])
    r=corner_preview(points,0.,20.)
    assert r['current_curvature']>0.1
    assert r['bend_distance_m']==0.
    p=SteeringDynamics(SteeringDynamicsConfig(corner_preview_distance_m=20.,corner_response_gain_m=4.))
    projection=PurePursuit().compute(points,0.,0.,0.)
    active=p.preview(points,projection,2.5,2.5,10.,1/30)
    assert active['lookahead_m']==2.5
    assert p.approach_curvature<.01
