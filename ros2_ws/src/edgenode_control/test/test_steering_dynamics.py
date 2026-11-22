import math
import pytest
from edgenode_control.pure_pursuit import PurePursuit
from edgenode_control.steering_dynamics import SteeringDynamics,SteeringDynamicsConfig,spatial_curvature


def circle(radius=7.):
    return [[radius*math.sin(i*.025),radius*(1-math.cos(i*.025)),0.] for i in range(81)]


def test_preview_reuses_speed_baseline_and_keeps_low_speed_turning_floor():
    pp=PurePursuit();line=[[0.,0.,0.],[30.,0.,0.]]
    r=pp.compute(line,0.,0.,0.)
    assert SteeringDynamics().preview(line,r,2.5,2.5,10.,1/30)['lookahead_m']==pytest.approx(3.5)
    assert SteeringDynamics().preview(line,r,6.25,2.5,10.,1/30)['lookahead_m']==pytest.approx(8.75)
    points=circle();r=pp.compute(points,0.,0.,0.)
    assert SteeringDynamics().preview(points,r,2.5,2.5,10.,1/30)['lookahead_m']==2.5


def test_curvature_change_and_lookahead_return_are_continuous():
    pp=PurePursuit();policy=SteeringDynamics();line=[[0.,0.,0.],[30.,0.,0.]]
    straight=policy.preview(line,pp.compute(line,0.,0.,0.),6.25,2.5,10.,1/30)['lookahead_m']
    pts=circle();projection=pp.compute(pts,0.,0.,0.)
    corner=policy.preview(pts,projection,6.25,2.5,10.,1/30)
    assert corner['requested_lookahead_m']<corner['lookahead_m']<straight
    back=policy.preview(line,pp.compute(line,0.,0.,0.),6.25,2.5,10.,1/30)
    # Two continuous states (curvature + preview) may briefly keep contracting
    # at corner exit; they must converge smoothly, not jump to straight preview.
    assert 2.5<back['lookahead_m']<straight
    for _ in range(90):back=policy.preview(line,pp.compute(line,0.,0.,0.),6.25,2.5,10.,1/30)
    assert back['lookahead_m']==pytest.approx(straight,abs=.002)


def test_filter_is_fast_at_low_speed_and_sharp_curve_but_smooth_at_high_speed():
    low=SteeringDynamics().shape(.7,5.,0.,1/30,'C')
    high=SteeringDynamics().shape(.7,50.,0.,1/30,'C')
    curve=SteeringDynamics().shape(.7,50.,.15,1/30,'C')
    assert 0<high['command']<low['command']<.7
    assert high['command']<curve['command']<.7
    assert curve['filter_tau_sec']<high['filter_tau_sec']
    assert high['rate_limit_per_sec'] is None  # selected C has no hard slew cap


@pytest.mark.parametrize('target',[-.7,.7])
def test_filter_does_not_reduce_steady_state_maximum_steering(target):
    policy=SteeringDynamics()
    for _ in range(300):r=policy.shape(target,50.,.15,1/30,'C')
    assert r['command']==pytest.approx(target,abs=1e-10)
    exit_value=policy.shape(0.,50.,0.,1/30,'C')['command']
    assert 0<abs(exit_value)<abs(target) and exit_value*target>0


def test_filter_uses_elapsed_time_not_frame_count():
    a=SteeringDynamics();b=SteeringDynamics()
    for _ in range(30):ra=a.shape(.7,30.,.1,1/30,'C')
    for _ in range(10):rb=b.shape(.7,30.,.1,.1,'C')
    assert ra['command']==pytest.approx(rb['command'],abs=1e-12)
    assert a.shape(-.7,30.,.1,0.,'C')['command']==ra['command']


def test_candidate_b_rate_limit_uses_actual_dt_and_preserves_steady_limit():
    p=SteeringDynamics();previous=0.
    for dt in (.01,.04,.02,.1):
        r=p.shape(.7,50.,.1,dt,'B')
        assert abs(r['command']-previous)<=r['rate_limit_per_sec']*dt+1e-12
        previous=r['command']


def test_progress_only_locks_identical_path_and_resets_for_sliding_path():
    p=SteeringDynamics();pp=PurePursuit();line=[[0.,0.,0.],[50.,0.,0.]]
    a=p.continuous_compute(pp,line,(10.,0.,0.),2.5)
    b=p.continuous_compute(pp,line,(9.8,0.,0.),2.5)
    assert b['current_arc_m']==a['current_arc_m']
    assert b['target_point'][0]>=a['target_point'][0]
    assert b['nearest_distance_m']==0.  # progress guard must not invent lateral error
    c=p.continuous_compute(pp,[[10.,0.,0.],[50.,0.,0.]],(10.,0.,0.),2.5)
    assert c['current_arc_m']==0. and c['target_point'][0]==12.5


def test_irregular_straight_points_preserve_interpolated_target():
    p=SteeringDynamics();pp=PurePursuit()
    points=[[0.,0.,0.],[.1,0.,0.],[.1,0.,0.],[4.,0.,0.],[4.4,0.,0.],[25.,0.,0.]]
    r=p.continuous_compute(pp,points,(1.,0.,0.),3.5)
    assert r['target_point']==pytest.approx([4.5,0.,0.])
    assert spatial_curvature(points,1.,2.5)==0.


@pytest.mark.parametrize('field',[k for k,v in vars(SteeringDynamicsConfig()).items() if v>0])
@pytest.mark.parametrize('value',[0.,-1.,math.nan,math.inf,True,'bad',10**400])
def test_invalid_parameters_fail_closed(field,value):
    cfg=SteeringDynamicsConfig();setattr(cfg,field,value);p=SteeringDynamics(cfg)
    projection=dict(current_arc_m=0.)
    assert p.preview([[0.,0.,0.],[20.,0.,0.]],projection,2.5,2.5,10.,1/30) is None
    assert p.shape(.5,10.,.1,1/30,'C') is None


def test_reset_discards_preview_progress_and_previous_steering():
    p=SteeringDynamics();p.shape(.7,10.,.1,.2,'C');p.progress=5.;p.lookahead=4.
    p.reset();assert p.command==0. and p.progress is None and p.lookahead is None


def test_live_preview_bound_change_applies_without_stale_filter_value():
    p=SteeringDynamics();points=[[0.,0.,0.],[30.,0.,0.]];r=PurePursuit().compute(points,0.,0.,0.)
    assert p.preview(points,r,6.25,2.5,10.,1/30)['lookahead_m']==8.75
    assert p.preview(points,r,5.,2.5,5.,1/30)['lookahead_m']<=5.
    assert p.preview(points,r,6.,6.,8.,1/30)['lookahead_m']>=6.
