"""Safety/curve equivalence of straight-only preview extension, without ROS."""
import pytest
from edgenode_control.straight_lookahead import StraightLookahead


def profile(now,**changes):
    result=dict(status='VALID',stamp_ns=now,frame_id='map',global_max_curvature=.0001,
                local_max_curvature=.0001,preview_distance_m=100.,progress_arc_m=10.)
    result.update(changes);return result


def call(g,now,**kwargs):
    return g.update(2.5,20.,kwargs.pop('profile',profile(now)),now,now,'map',
                    kwargs.pop('error',.05),kwargs.pop('heading',.5),enabled=True,**kwargs)


def armed():
    g=StraightLookahead()
    for i in range(1,101):call(g,i*50_000_000)
    return g


def test_extends_only_after_stable_entry_and_limits_growth():
    g=StraightLookahead();last=2.5
    for i in range(1,101):
        value=call(g,i*50_000_000)
        assert 0<=value-last<=.05+1e-9
        if i<=20:assert value==2.5
        last=value
    assert value==pytest.approx(20/3.6*.8)


@pytest.mark.parametrize('change', [dict(global_max_curvature=.003),dict(local_max_curvature=.003),
    dict(preview_distance_m=15.),dict(frame_id='odom'),dict(stamp_ns=0),
    dict(status='INVALID'),dict(global_max_curvature=float('nan')),dict(global_max_curvature=-1)])
def test_corners_invalid_or_short_global_support_release_immediately(change):
    g=armed();assert g.distance>2.5
    assert call(g,5_050_000_000,profile=profile(5_050_000_000,**change))==2.5
    assert g.mode=='BASELINE'


@pytest.mark.parametrize('kwargs', [dict(error=.251),dict(heading=3.01),dict(preview_sec=float('nan')),
                                    dict(maximum_m='bad')])
def test_position_and_config_uncertainty_use_baseline(kwargs):
    assert call(armed(),5_050_000_000,**kwargs)==2.5


def test_stale_receive_or_source_and_clock_rewind_cannot_reuse_straight_mode():
    g=armed();now=5_050_000_000
    assert g.update(2.5,20.,profile(now),now-600_000_000,now,'map',.05,.5,enabled=True)==2.5
    g=armed()
    assert call(g,now,profile=profile(now-600_000_000))==2.5
    assert call(armed(),1_000_000)==2.5


def test_disabled_and_missing_profile_retain_baseline_and_absolute_limit():
    g=armed();now=5_050_000_000
    assert g.update(2.5,20.,profile(now),now,now,'map',.05,.5)==2.5
    assert call(armed(),now,profile=None)==2.5
    for i in range(1,101):value=call(g,i*50_000_000,absolute_max_m=3.)
    assert value==3.


def test_fallback_reason_reports_actual_gate_without_changing_distance():
    g=armed();now=5_050_000_000
    assert call(g,now,profile=profile(now,global_max_curvature=.003))==2.5
    assert g.reason=='CURVATURE_ABOVE_STRAIGHT_GATE'
    assert call(g,now+50_000_000,profile=profile(now+50_000_000,preview_distance_m=10.))==2.5
    assert g.reason=='INSUFFICIENT_STRAIGHT_PREVIEW'
    assert call(g,now+100_000_000,error=.3)==2.5
    assert g.reason=='POSE_ERROR_ABOVE_STRAIGHT_GATE'


def test_spatial_classifier_is_opt_in_and_missing_proof_fails_closed():
    now=5_050_000_000
    p=profile(now,global_max_curvature=.01,local_max_curvature=.01,
              straight_global_curvature=.0001,straight_local_curvature=.0001,
              straight_support_m=94.,straight_curvature_spacing_m=3.)
    assert call(armed(),now,profile=p)==2.5
    g=armed()
    assert call(g,now,profile=p,use_spatial_curvature=True)>2.5
    assert g.curvature_source=='SPATIAL_3M'
    p['straight_global_curvature']=.003
    assert call(g,now+50_000_000,profile=p,use_spatial_curvature=True)==2.5
    assert g.reason=='CURVATURE_ABOVE_STRAIGHT_GATE'
    assert g.curvature_source=='SPATIAL_3M'
    assert call(armed(),now,use_spatial_curvature=True)==2.5


@pytest.mark.parametrize('change', [dict(straight_support_m=10.),
    dict(straight_local_curvature=float('nan')),dict(straight_curvature_spacing_m=5.)])
def test_spatial_proof_cannot_relax_support_or_freshness(change):
    now=5_050_000_000
    p=profile(now,straight_global_curvature=0.,straight_local_curvature=0.,
              straight_support_m=94.,straight_curvature_spacing_m=3.)
    p.update(change)
    assert call(armed(),now,profile=p,use_spatial_curvature=True)==2.5


def test_near_preview_arms_on_clear_near_geometry_and_releases_before_corner():
    import json
    def data(now,curve):
        samples=[[float(a),.05 if a>=curve else 0.] for a in range(5,100,5)]
        raw=dict(schema=1,road=dict(spacing_m=5.,start_m=0.,end_m=95.,samples=samples))
        return profile(now,global_max_curvature=.05,local_max_curvature=.02,
            straight_local_curvature=0.,straight_curvature_spacing_m=3.,steering_local_curvature_5m=0.,
            steering_geometry_json=json.dumps(raw))
    g=StraightLookahead()
    for i in range(1,101):
        now=i*50_000_000
        value=call(g,now,profile=data(now,75.),use_near_curvature=True)
    assert value>2.5
    assert g.curvature_source=='NEAR_5M'
    assert call(g,now+50_000_000,profile=data(now+50_000_000,30.),use_near_curvature=True)==2.5
    assert g.reason=='CURVATURE_ABOVE_STRAIGHT_GATE'
    assert call(g,now+100_000_000,profile=profile(now+100_000_000),use_near_curvature=True)==2.5
    assert g.reason=='NEAR_CURVATURE_UNAVAILABLE'
