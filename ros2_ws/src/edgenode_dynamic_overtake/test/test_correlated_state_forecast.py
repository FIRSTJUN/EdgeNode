"""Known source/current coupling, complete ellipsoids and unchanged gates."""
from copy import deepcopy
from pathlib import Path
import json, math
import numpy as np
import pytest
from shapely.geometry import Polygon, Point
from edgenode_dynamic_overtake.physical_state_forecast import CORRELATED_BASIS, BASIS, TRACK_KEY, select_basis
from edgenode_dynamic_overtake.reported_time import reported_time_view
from edgenode_dynamic_overtake.traffic import assess, projected_piece
from edgenode_planning.vehicle_geometry import VerifiedVehicleGeometry


def fixture():
    return json.loads((Path(__file__).parent/'data/d100-r27-correlated-current-state.json').read_text())


def track():
    return select_basis(reported_time_view(fixture()['original_raw']),CORRELATED_BASIS)['tracks'][0]


@pytest.mark.parametrize('age',[0.,.1,.3,.6])
def test_current_geometry_and_complete_state_remain_exact(age):
    raw=reported_time_view(fixture()['original_raw']);before=deepcopy(raw)
    new=select_basis(raw,CORRELATED_BASIS)
    assert raw==before and new['source_stamp_ns']==raw['source_stamp_ns']
    for a,b in zip(raw['tracks'],new['tracks']):
        assert a=={k:v for k,v in b.items() if k!=TRACK_KEY}
        assert projected_piece(a,0.,age,1.5)==projected_piece(b,0.,age,1.5)


def test_actual_r27_geometry_conservative_speed_band_keeps_collision_and_age_limits():
    f=fixture();body=VerifiedVehicleGeometry(**f['body']);current=track()
    for row in f['sweep']:
        got=assess(f['points'],f['pose'],f['maximum_speed_kmh'],[current],body,**row['options'])
        assert got==row['V2']
    assert not f['sweep'][2]['V1']['ready'] and f['sweep'][2]['V2']['ready']
    assert not f['sweep'][3]['V2']['ready'] and not f['sweep'][4]['V2']['ready']
    assert f['sweep'][-1]['V2']['reason']=='D_TRAFFIC_SOURCE_STALE'
    occupied=deepcopy(current);occupied['center_xy']=f['pose'][:2]
    assert not assess(f['points'],f['pose'],20.,[occupied],body,**f['sweep'][0]['options'])['ready']


def test_timed_body_sweep_cache_reuses_only_exact_immutable_inputs():
    from edgenode_dynamic_overtake import traffic
    f=fixture();body=VerifiedVehicleGeometry(**f['body'])
    first=tuple(f['pose']);second=(first[0]+.25,first[1]-.5,first[2]+.01)
    traffic._cached_swept_body.cache_clear()
    expected=traffic.original_swept_body(body,first,second,native=True)
    assert traffic.swept_body(body,list(first),list(second))==expected
    cold=traffic._cached_swept_body.cache_info()
    assert (cold.hits,cold.misses,cold.maxsize)==(0,1,8192)
    assert traffic.swept_body(body,first,second)==expected
    hit=traffic._cached_swept_body.cache_info()
    assert (hit.hits,hit.misses)==(1,1)
    changed=(second[0]+1e-12,*second[1:])
    assert traffic.swept_body(body,first,changed)==traffic.original_swept_body(
        body,first,changed,native=True)
    distinct=traffic._cached_swept_body.cache_info()
    assert (distinct.hits,distinct.misses)==(1,2)


@pytest.mark.parametrize('age,t',[(0.,.3),(.1,.6),(.3,1.),(.6,2.)])
def test_entire_known_joint_and_short_joint_two_sigma_ellipsoids_are_contained(age,t):
    a=track();o=a['d_source_motion'];P=np.asarray(o['covariance']);C=np.asarray(a['covariance']);T=np.diag([1.,1.,1/o['rate'],1/o['rate']]);E=C-T@P@T.T
    # Both complete marginals are unchanged, with the actual construction's
    # cross covariance P T'. No assumption of zero position/velocity entries.
    joint=np.block([[P,P@T.T],[T@P,C]])
    assert np.linalg.eigvalsh(joint)[0]>=-1e-9
    vals,axes=np.linalg.eigh(E);root=(axes*np.sqrt(np.maximum(vals,0.)))@axes.T
    L=np.linalg.cholesky(P);rng=np.random.default_rng(2026112328)
    yaw=a['heading_rad'];forward=np.array([math.cos(yaw),math.sin(yaw)]);left=np.array([-forward[1],forward[0]])
    models=[o]+[o[name] for name in (
        'original_long_window_forecast_floor','short_window_forecast_floor')
        if name in o]
    q=max([.5*(age+t)**2]+[age**2/2+age*t/max(.2,m['rate']-2*m['future_rate_std'])+t*t/2 for m in models])
    center=np.asarray(a['center_xy'])+age*np.asarray(o['velocity_xy_mps'])+t*np.asarray(a['velocity_xy_mps'])
    shape=Polygon(projected_piece(a,t,age,1.5)).buffer(1e-8)
    for _ in range(300):
        z=rng.normal(size=10);z*=2*rng.uniform(.1,1.)/np.linalg.norm(z)
        source=L@z[:4];current=T@source+root@z[4:8]
        delta=current[:2]+age*source[2:]+t*current[2:]+q*(1.5*z[8]*forward+.15*z[9]*left)
        assert shape.covers(Point(center+delta))
        for floor in (o[name] for name in (
                'original_long_window_forecast_floor',
                'short_window_forecast_floor') if name in o):
            r=floor['rate'];velocity=np.asarray(o['velocity_xy_mps'])
            # Explicit former-model mean and shared source-state correlation.
            delta=source[:2]+(age+t/r)*source[2:]+t*(
                velocity/r-np.asarray(a['velocity_xy_mps']))
            delta+=t*floor['future_rate_std']*velocity/r**2*z[4]
            delta+=q*(1.5*z[8]*forward+.15*z[9]*left)
            assert shape.covers(Point(center+delta))


@pytest.mark.parametrize('rate',[.25,.5,.8,1.,1.5,2.])
def test_legacy_full_body_floor_for_consistent_source_current_covariance(rate):
    from edgenode_dynamic_overtake.kinematic_time import SHARED_ENDPOINTS
    from edgenode_dynamic_overtake.traffic import _source_clock_projected_piece
    from shapely.affinity import translate
    a=track();o=a['d_source_motion'];o.update(rate=rate,rate_std=.02,future_rate_std=.1,legacy_increment_scatter_std=.1,uncertainty_model=SHARED_ENDPOINTS);o.pop('original_long_window_forecast_floor',None);o.pop('short_window_forecast_floor',None)
    T=np.diag([1.,1.,1/rate,1/rate]);P=np.asarray(o['covariance']);v=np.asarray(o['velocity_xy_mps']);s=np.r_[0.,0.,-v/rate**2]
    a['covariance']=(T@P@T.T+.1**2*np.outer(s,s)).tolist();a['velocity_xy_mps']=(v/rate).tolist()
    old=deepcopy(a);old.pop('d_source_motion');old.pop(TRACK_KEY);old['covariance']=P.tolist();old['velocity_xy_mps']=v.tolist()
    for age,t in [(.1,.3),(.3,1.),(.6,2.)]:
        floor=Polygon(_source_clock_projected_piece(old,t,age,1.5));d=t*v*(1/rate-1.)
        floor=translate(floor,xoff=d[0],yoff=d[1]);assert Polygon(projected_piece(a,t,age,1.5)).buffer(1e-8).covers(floor)


def test_invalid_current_coupling_is_rejected_even_when_both_marginals_are_psd():
    a=track();a['covariance']=(np.asarray(a['d_source_motion']['covariance'])*.01).tolist()
    for t in [0.,1.]:
        with pytest.raises(ValueError,match='coupling'):projected_piece(a,t,.2,1.5)


def test_growing_full_current_or_short_process_envelope_never_shrinks():
    a=track();b=deepcopy(a);b['covariance']=(np.asarray(a['covariance'])+np.diag([.1,.2,.3,.4])).tolist()
    base=Polygon(projected_piece(a,2.,.3,1.5))
    assert Polygon(projected_piece(b,2.,.3,1.5)).buffer(1e-8).covers(base)
    b=deepcopy(a);b['d_source_motion']['short_window_forecast_floor']['future_rate_std']=.9
    assert Polygon(projected_piece(b,2.,.3,1.5)).buffer(1e-8).covers(base)


def test_correlated_optin_requires_reported_current_and_unknown_basis_still_refuses():
    from edgenode_dynamic_overtake.planner import DynamicPlanner
    with pytest.raises(ValueError):DynamicPlanner(traffic_provider=lambda:None,coverage_provider=lambda:None,prediction_time_basis=CORRELATED_BASIS)
    a=track();a[TRACK_KEY]='unknown'
    with pytest.raises(ValueError):projected_piece(a,1.,.2,1.5)


@pytest.mark.parametrize('basis',[BASIS,CORRELATED_BASIS])
def test_preparation_keeps_all_timed_shapes_exact_and_is_not_shared_with_a_new_assessment(basis):
    from edgenode_dynamic_overtake.physical_state_forecast import PreparedProjection
    a=track();a[TRACK_KEY]=basis
    for age in [0.,.25,.6]:
        prepared=PreparedProjection(a,age,1.5)
        for t in [0.,.1,.5,1.,2.,2.3]:
            assert prepared.at(t)==projected_piece(a,t,age,1.5)
    f=fixture();body=VerifiedVehicleGeometry(**f['body']);args=(f['points'],f['pose'],20.,[a],body);options=f['sweep'][0]['options']
    assert assess(*args,**options)['ready']
    a['covariance']=[[-1. if i==j else 0. for j in range(4)]for i in range(4)]
    with pytest.raises(ValueError):assess(*args,**options)
