"""Physical future coordinate; original current envelope and all fixed gates."""
from copy import deepcopy
from pathlib import Path
import json,math
import numpy as np
import pytest
from shapely.geometry import Polygon
from shapely.affinity import translate
from edgenode_dynamic_overtake.reported_time import reported_time_view
from edgenode_dynamic_overtake.physical_state_forecast import BASIS,SOURCE_CLOCK,TRACK_KEY,select_basis
from edgenode_dynamic_overtake.traffic import projected_piece,_source_clock_projected_piece,assess
from edgenode_planning.vehicle_geometry import VerifiedVehicleGeometry


def original():
    return json.loads((Path(__file__).parent/'data/d100-r25-physical-future-conflict.json').read_text())


def view():
    return reported_time_view(original()['original_raw'])


def track():
    return select_basis(view(),BASIS)['tracks'][0]


def test_explicit_selection_preserves_complete_current_state_without_mutating_original():
    v=view();before=deepcopy(v);new=select_basis(v,BASIS)
    assert v==before and new['source_stamp_ns']==v['source_stamp_ns']
    assert select_basis(v,SOURCE_CLOCK)is v
    for a,b in zip(v['tracks'],new['tracks']):
        assert {k:x for k,x in b.items()if k!=TRACK_KEY}==a
        assert b['covariance']==a['covariance'] and b['d_source_motion']==a['d_source_motion']
    with pytest.raises(ValueError):select_basis(new,SOURCE_CLOCK)
    with pytest.raises(ValueError):select_basis(v,'unknown')
    with pytest.raises(ValueError):select_basis(dict(v,original_source_stamps_unchanged=False),BASIS)


def test_planner_cannot_select_physical_future_without_reported_current_state():
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    for basis in (BASIS,'unknown'):
        with pytest.raises(ValueError):
            DynamicPlanner(traffic_provider=lambda:None,coverage_provider=lambda:None,
                           reported_time_enabled=False,prediction_time_basis=basis)


@pytest.mark.parametrize('age',[0.,.1,.3,.6])
def test_original_current_source_age_geometry_is_exact_even_for_long_short_envelope(age):
    source=view()['tracks'][0];current=track()
    assert projected_piece(source,0.,age,1.5)==projected_piece(current,0.,age,1.5)


@pytest.mark.parametrize('t',[0.,.3,1.,2.])
def test_default_source_clock_path_remains_exact(t):
    source=view()['tracks'][0]
    for age in [0.,.1,.6]:assert projected_piece(source,t,age,1.5)==_source_clock_projected_piece(source,t,age,1.5)


def test_real_r25_zero_age_conflict_replays_and_old_age_and_collision_gates_remain():
    fixture=original();source=fixture['source_ns'];body=VerifiedVehicleGeometry(**fixture['body']);v=view();current=select_basis(v,BASIS)
    args=[fixture['points'],fixture['pose'],max(20.,fixture['speed_kmh'])]
    opts=dict(now_ns=source,source_ns=source,minimum_speed_kmh=18.,margin_m=.4)
    assert assess(*args,v['tracks'],body,**opts)==fixture['original_zero_age_result']
    assert assess(*args,current['tracks'],body,**dict(opts,now_ns=source+200_000_000))['ready']
    late=assess(*args,current['tracks'],body,**dict(opts,now_ns=source+600_000_000))
    assert not late['ready'] and late['reason']=='D_PREDICTED_TRAFFIC_CONFLICT'
    assert assess(*args,current['tracks'],body,**dict(opts,now_ns=source+600_000_001))['reason']=='D_TRAFFIC_SOURCE_STALE'
    occupied=deepcopy(current['tracks'][0]);occupied['center_xy']=fixture['pose'][:2]
    assert not assess(*args,[occupied],body,**opts)['ready']


def test_partial_observation_has_no_invented_full_position_fit_or_timestamp():
    fixture=original();raw=deepcopy(fixture['original_raw']);raw['tracks'][0]['reported_motion_confidence']=None
    partial=reported_time_view(raw);new=select_basis(partial,BASIS)
    assert new['tracks'][0]['reported_motion_confidence']is None
    for key in ['observed_ns','state_source_ns','covariance','source_footprints_raw']:
        assert new['tracks'][0][key]==partial['tracks'][0][key]
    assert projected_piece(new['tracks'][0],1.,.2,1.5)==projected_piece(track(),1.,.2,1.5)


@pytest.mark.parametrize('rate',[.25,.5,.8,1.,1.5,2.])
def test_full_legacy_source_position_floor_survives_rate_conversion(rate):
    from edgenode_dynamic_overtake.kinematic_time import SHARED_ENDPOINTS
    current=deepcopy(track());source=current['d_source_motion'];source['rate']=rate;source['rate_std']=.02;source['future_rate_std']=.1;source['legacy_increment_scatter_std']=.1;source['uncertainty_model']=SHARED_ENDPOINTS;source.pop('original_long_window_forecast_floor',None);source.pop('short_window_forecast_floor',None)
    raw=deepcopy(current);raw.pop('d_source_motion');raw.pop(TRACK_KEY);raw['covariance']=source['covariance'];raw['velocity_xy_mps']=source['velocity_xy_mps'];current['velocity_xy_mps']=(np.asarray(source['velocity_xy_mps'])/rate).tolist()
    for age in [0.,.3,.6]:
        for t in [.3,1.,2.]:
            old=Polygon(_source_clock_projected_piece(raw,t,age,1.5));offset=np.asarray(source['velocity_xy_mps'])*t*(1/rate-1)
            old=translate(old,xoff=offset[0],yoff=offset[1]);new=Polygon(projected_piece(current,t,age,1.5))
            assert new.buffer(1e-8).covers(old)


def test_unknown_state_correlation_and_complete_physical_envelope_are_bounded():
    current=track();rng=np.random.default_rng(2026112327);raw=current['d_source_motion'];C=np.asarray(current['covariance']);P=np.asarray(raw['covariance']);L=np.linalg.cholesky(C);R=np.linalg.cholesky(P);Q,_=np.linalg.qr(rng.normal(size=(4,4)));yaw=current['heading_rad'];f=np.array([math.cos(yaw),math.sin(yaw)]);left=np.array([-f[1],f[0]])
    models=[raw]+[raw[name] for name in (
        'original_long_window_forecast_floor','short_window_forecast_floor')
        if name in raw]
    for age,t in [(.1,.3),(.3,1.),(.6,2.)]:
        shape=Polygon(projected_piece(current,t,age,1.5));mu=np.asarray(current['center_xy'])+age*np.asarray(raw['velocity_xy_mps'])+t*np.asarray(current['velocity_xy_mps'])
        q=max([.5*(age+t)**2]+[age**2/2+age*t/max(.2,e['rate']-2*e['future_rate_std'])+t*t/2 for e in models])
        for _ in range(200):
            z=rng.normal(size=6);z*=2*rng.uniform(.1,1.)/np.linalg.norm(z);shared=z[:4];state=L@shared;old_velocity=R[2:]@(Q@shared)
            point=mu+state[:2]+age*old_velocity+t*state[2:]+q*(1.5*z[4]*f+.15*z[5]*left)
            assert shape.buffer(1e-8).covers(__import__('shapely.geometry',fromlist=['Point']).Point(point))


def test_growing_either_current_marginal_or_prior_process_bound_never_shrinks_future():
    before=track();larger=deepcopy(before);cov=np.asarray(larger['covariance']);cov+=np.diag([.2,.1,.3,.2]);larger['covariance']=cov.tolist()
    a=Polygon(projected_piece(before,2.,.6,1.5));b=Polygon(projected_piece(larger,2.,.6,1.5));assert b.buffer(1e-8).covers(a)
    larger=deepcopy(before);larger['d_source_motion']['short_window_forecast_floor']['future_rate_std']=.9
    b=Polygon(projected_piece(larger,2.,.6,1.5));assert b.buffer(1e-8).covers(a)


@pytest.mark.parametrize('change',[dict(covariance=[[0.]*4]*4),dict(covariance=[[float('nan')]*4]*4),dict(vehicle_width_model_m=0.),dict(d_prediction_time_basis='unknown')])
def test_malformed_state_cannot_silently_enable_another_model(change):
    current=track();current.update(change)
    if change==dict(covariance=[[0.]*4]*4):
        current['covariance'][0][0]=-1.
    with pytest.raises(ValueError):projected_piece(current,1.,.2,1.5)


@pytest.mark.parametrize('age,t',[(.600001,1.),(-.001,1.),(.1,-1.),(.1,float('nan'))])
def test_invalid_time_does_not_relax_source_limits(age,t):
    with pytest.raises(ValueError):projected_piece(track(),t,age,1.5)


@pytest.mark.parametrize('change',['missing_short','unknown_model',
                                   'smaller_process','invalid_short'])
def test_missing_or_narrower_original_process_evidence_refuses_prediction(change):
    current=track();source=current['d_source_motion']
    if change=='missing_short':source.pop('short_window_forecast_floor')
    if change=='unknown_model':source['uncertainty_model']='unknown'
    if change=='smaller_process':source['future_rate_std']=source['rate_std']/2
    if change=='invalid_short':source['short_window_forecast_floor']['basis']='unknown'
    with pytest.raises(ValueError):projected_piece(current,1.,.2,1.5)
