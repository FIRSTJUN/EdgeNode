"""Original failed source, dependent endpoint errors, and conservative forecasts."""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
import json
import math
import numpy as np
import pytest
from edgenode_dynamic_overtake.kinematic_time import KinematicTimeHistory,SHARED_ENDPOINTS,INDEPENDENT_INCREMENTS
from edgenode_dynamic_overtake.reported_time import reported_time_view,projected_moments
from test_reported_time import fixture,old_moments


def failed_histories():
    raw=json.loads((Path(__file__).parent/'data/d100-r19-shared-clock-endpoints.json').read_text())
    old=KinematicTimeHistory();new=KinematicTimeHistory(uncertainty_model=SHARED_ENDPOINTS)
    for stamp,position,speed in raw['history']:
        old.add(stamp,position,speed);new.add(stamp,position,speed)
    return raw,old,new


def test_original_r19_failure_rejects_legacy_and_preserves_all_raw_inputs():
    raw,old,new=failed_histories();before=list(new.rows)
    assert raw['legacy_estimate'] is None and old.estimate(raw['source_ns'])is None
    value=new.estimate(raw['source_ns'])
    assert value is not None
    assert value['rate_std']==pytest.approx(.10796980131738905)
    assert value['future_rate_std']>=value['legacy_increment_scatter_std']>.15
    assert list(new.rows)==before==list(old.rows)
    original=old.measure(value['first_source_ns'],value['last_source_ns'])
    for key in ('rate','position_arc_m','reported_speed_source_integral_m','first_source_bracket_ns','last_source_bracket_ns','source_segments'):
        assert value[key]==original[key]
    assert value['last_source_ns']==raw['source_ns']


def test_longest_window_failure_cannot_search_for_favorable_shorter_uncertainty():
    h=KinematicTimeHistory(uncertainty_model=SHARED_ENDPOINTS);origin=1_000_000_000;position=0.
    for i in range(10):
        if i:position+=5*.1*(.25 if i<=3 else 1.)
        h.add(origin+i*100_000_000,(position,0.),5.)
    assert h.measure(origin+300_000_000,origin+900_000_000)['rate_std']<.15
    assert h.measure(origin,origin+900_000_000)['rate_std']>.15
    assert h.estimate(origin+900_000_000)is None


def test_shared_endpoint_model_preserves_brackets_gap_and_low_speed_rejections():
    h=KinematicTimeHistory(uncertainty_model=SHARED_ENDPOINTS);origin=1_000_000_000
    for i in range(10):h.add(origin+i*100_000_000,(.4*i,0.),5.)
    assert h.estimate(origin+900_000_001)is None
    assert h.measure(origin-1,origin+900_000_000)is None
    assert h.measure(origin,origin+500_000_000)is None
    h.rows[4]=(origin+400_000_000,(1.6,0.),.1)
    assert h.measure(origin,origin+900_000_000)is None
    h.rows.remove(h.rows[4]);h.rows.remove(h.rows[4]);h.rows.remove(h.rows[4])
    assert h.measure(origin,origin+900_000_000)is None


def test_independent_endpoint_noise_retains_mean_coverage_and_positive_variance():
    # Difference noise shares the middle position. Ground truth motion rate
    # is fixed; errors are injected into original positions, not increments.
    rng=np.random.default_rng(2106);covered=0
    for _ in range(1000):
        h=KinematicTimeHistory(uncertainty_model=SHARED_ENDPOINTS)
        noise=rng.normal(0.,.01,10)
        for i,n in enumerate(noise):h.add(1_000_000_000+i*100_000_000,(.375*i+n,0.),5.)
        v=h.measure(1_000_000_000,1_900_000_000)
        assert v['rate_std']>=v['quantization_rate_bound']>0
        covered+=abs(v['rate']-.75)<=2*v['rate_std']
    assert covered>=950


def test_relocation_and_reset_preserve_explicit_opt_in(monkeypatch):
    import edgenode_dynamic_overtake.tracking_node as module
    raw,old,h=failed_histories();last=raw['source_ns']
    assert h.add(last+100_000_000,(1000.,1000.),5.)
    assert len(h.rows)==1 and h.estimate(last+100_000_000)is None
    node=module.RoadTrackingNode.__new__(module.RoadTrackingNode)
    node.kinematic_history=h;node.pub=SimpleNamespace()
    sentinel=object()
    monkeypatch.setattr(module.DynamicTrackingNode,'reset',lambda *args:sentinel)
    assert module.RoadTrackingNode.reset(node,None,None)is sentinel
    assert node.kinematic_history.uncertainty_model==SHARED_ENDPOINTS and not node.kinematic_history.rows
    assert KinematicTimeHistory().uncertainty_model==INDEPENDENT_INCREMENTS
    with pytest.raises(ValueError):KinematicTimeHistory(uncertainty_model='unknown')


def shared_view():
    raw,_,h=failed_histories();e=h.estimate(raw['source_ns'])
    view=fixture(e['rate'],e['rate_std']);view['source_stamp_ns']=raw['source_ns'];view['kinematic_time']=e
    return view


@pytest.mark.parametrize('age',[0.,.1,.3,.6])
def test_phase_and_drift_keep_current_source_projection_exact(age):
    raw=shared_view();before=deepcopy(raw);track=reported_time_view(raw)['tracks'][0]
    actual=projected_moments(track,0.,age,1.5,.15);expected=old_moments(raw['tracks'][0],0.,age)
    assert raw==before
    assert np.allclose(actual[0],expected[0],atol=1e-12)
    assert np.allclose(actual[1],expected[1],atol=1e-12)


@pytest.mark.parametrize('t',[.1,.5,1.,2.3])
def test_forecast_never_removes_legacy_rate_scatter_or_source_ellipse(t):
    raw=shared_view();legacy=deepcopy(raw);e=raw['kinematic_time']
    legacy['kinematic_time']={k:e[k]for k in ('basis','last_source_ns','rate','rate_std')}
    legacy['kinematic_time']['rate_std']=e['rate_std']
    new=reported_time_view(raw)['tracks'][0];old=reported_time_view(legacy)['tracks'][0]
    # Compare the actual old forecast equation even when its scatter exceeds
    # admission. This is an offline covariance floor test, not admission.
    floor=deepcopy(old)
    floor['d_source_motion']['rate_std']=e['legacy_increment_scatter_std']
    a=projected_moments(new,t,.3,1.5,.15);b=projected_moments(old,t,.3,1.5,.15)
    assert np.array_equal(a[0],b[0])
    assert np.linalg.eigvalsh(a[1]-b[1]).min()>=-1e-10
    assert np.linalg.eigvalsh(a[1]-projected_moments(floor,t,.3,1.5,.15)[1]).min()>=-1e-10
    assert np.linalg.eigvalsh(a[1]-old_moments(raw['tracks'][0],t,.3)[1]).min()>=-1e-10
    assert new['motion_sigma_mps']>=old['motion_sigma_mps']


@pytest.mark.parametrize('key,value',[('future_rate_std',None),('future_rate_std',float('nan')),('future_rate_std',.01),('legacy_increment_scatter_std',-1.),('phase_time_bound_s',-1.),('observed_rate_change_per_source_s',True),('uncertainty_model','unknown'),('rate_std',.15000000001)])
def test_invalid_opt_in_cannot_silently_downgrade_to_legacy_or_bypass_gate(key,value):
    raw=shared_view();raw['kinematic_time'][key]=value
    assert reported_time_view(raw)is None
