from copy import deepcopy
from pathlib import Path
import json
import numpy as np
import pytest
from edgenode_dynamic_overtake.kinematic_time import KinematicTimeHistory,SHARED_ENDPOINTS,LONG_WINDOW
from edgenode_dynamic_overtake.reported_time import reported_time_view,projected_moments
from edgenode_dynamic_overtake.ellipse_envelope import contain_shifted
from test_reported_time import fixture


def original_failure():
    data=json.loads((Path(__file__).parent/'data/d100-r22b-short-window-time-rejection.json').read_text())
    old=KinematicTimeHistory(uncertainty_model=SHARED_ENDPOINTS)
    new=KinematicTimeHistory(uncertainty_model=LONG_WINDOW)
    for ns,position,speed in data['history']:
        old.add(ns,position,speed);new.add(ns,position,speed)
    return data,old,new


def test_actual_short_rejection_and_fixed_long_causal_precision_oracle():
    data,old,new=original_failure();source=data['source_ns'];before=list(new.rows)
    assert old.estimate(source)is None and data['actual_short_estimate']is None
    value=new.estimate(source);assert value is not None
    assert value['rate_std']==pytest.approx(.06942732552837505)
    assert value['uncertainty_model']==LONG_WINDOW
    for key in ('rate','rate_std','position_arc_m','reported_speed_source_integral_m',
                'first_source_bracket_ns','last_source_bracket_ns','source_segments'):
        assert value[key]==data['fixed_long_measurement'][key]
    short=value['short_window_forecast_floor']
    assert short==data['original_short_measurement']
    assert short['rate_std']>.15
    assert value['future_rate_std']>=short['future_rate_std']*(value['rate']/short['rate'])**2
    assert list(new.rows)==before==list(old.rows)
    assert max(ns for ns,_,_ in new.rows)==data['latest_available_source_ns']


def test_longest_fixed_window_cannot_search_for_a_favorable_shorter_one():
    h=KinematicTimeHistory(uncertainty_model=LONG_WINDOW);origin=1_000_000_000;position=0.
    for i in range(19):
        if i:position+=5*.1*(.1 if i<=3 else 1.)
        h.add(origin+i*100_000_000,(position,0.),5.)
    assert h.measure(origin+300_000_000,origin+1_800_000_000)['rate_std']<.15
    assert h.measure(origin,origin+1_800_000_000)['rate_std']>.15
    assert h.estimate(origin+1_800_000_000)is None


def test_actual_20261124_long_precision_failure_retains_original_refusal():
    data=json.loads((Path(__file__).parent/'data/d100-actual-long-time-rejection-20261124.json').read_text())
    h=KinematicTimeHistory(uncertainty_model=LONG_WINDOW)
    for ns,position,speed in data['history']:
        h.add(ns,position,speed)
    before=list(h.rows);source=data['source_ns']
    assert h.rows[-1][0]==data['latest_available_source_ns']
    assert h.sample(source) is not None
    measured=h._longest_measurement(source,1_500_000_000,1_800_000_000)
    assert measured==data['fixed_long_measurement']
    assert measured['rate_std']==pytest.approx(.2020086031669131)
    assert measured['rate_std']>.15
    assert h.estimate(source) is data['recorded_kinematic_time'] is None
    assert reported_time_view(fixture(measured['rate'],measured['rate_std'])) is None
    assert list(h.rows)==before


def test_actual_r2_hold_long_precision_failure_retains_point_one_five_refusal():
    data=json.loads((Path(__file__).parent/'data/d100-r2-kinematic-time-rejection-20261124.json').read_text())
    h=KinematicTimeHistory(uncertainty_model=LONG_WINDOW)
    for ns,position,speed in data['history']:
        h.add(ns,position,speed)
    before=list(h.rows);source=data['source_ns']
    assert h.rows[-1][0]==data['latest_available_source_ns']
    assert h.sample(source) is not None
    measured=h._longest_measurement(source,1_500_000_000,1_800_000_000)
    assert measured==data['fixed_long_measurement']
    assert measured['rate_std']==pytest.approx(.15790410045973235)
    assert measured['rate_std']==pytest.approx(
        measured['shared_endpoint_sampling_std']+
        measured['half_window_rate_contrast']+
        measured['quantization_rate_bound'])
    assert measured['rate_std']>.15
    assert h.estimate(source) is data['recorded_kinematic_time'] is None
    assert reported_time_view(fixture(measured['rate'],measured['rate_std'])) is None
    assert list(h.rows)==before


def test_latest_source_brackets_gap_low_speed_and_relocation_still_reject():
    data,_,h=original_failure();source=data['source_ns']
    assert h.estimate(h.rows[-1][0]+1)is None
    row=h.rows[-5];h.rows[-5]=(row[0],row[1],.1)
    assert h.estimate(source)is None
    _,_,h=original_failure()
    keep=h.rows[-1][0]-300_000_000
    h.rows=type(h.rows)(row for row in h.rows if not keep-10_000_000<row[0]<h.rows[-1][0])
    assert h.estimate(source)is None
    _,_,h=original_failure()
    assert h.add(h.rows[-1][0]+100_000_000,(1000.,1000.),5.)
    assert len(h.rows)==1 and h.estimate(h.rows[-1][0])is None


@pytest.mark.parametrize('dimensions',[2,4])
def test_envelope_contains_both_original_two_sigma_ellipsoids(dimensions):
    rng=np.random.default_rng(20261123+dimensions)
    for _ in range(25):
        a=rng.normal(size=(dimensions,dimensions));candidate=a@a.T+.01*np.eye(dimensions)
        a=rng.normal(size=(dimensions,dimensions));reference=a@a.T+.01*np.eye(dimensions)
        delta=rng.normal(size=dimensions)*3
        envelope=contain_shifted(candidate,reference,delta)
        assert np.linalg.eigvalsh(envelope-candidate).min()>-1e-9
        for covariance,center in [(candidate,np.zeros(dimensions)),(reference,delta)]:
            eigenvalues,axes=np.linalg.eigh(covariance)
            unit=rng.normal(size=(dimensions,150));unit/=np.linalg.norm(unit,axis=0)
            points=center[:,None]+2*(axes*np.sqrt(eigenvalues))@unit
            distance=np.sum(points*np.linalg.solve(envelope,points),axis=0)
            assert distance.max()<=4.+1e-9
    singular=np.diag([0.]*(dimensions-1)+[1.]);delta=np.ones(dimensions)
    assert np.linalg.eigvalsh(contain_shifted(singular,singular,delta)).min()>0
    assert np.isfinite(contain_shifted(np.eye(dimensions)*1e-30,singular,delta)).all()


def new_and_short_view():
    data,_,h=original_failure();evidence=h.estimate(data['source_ns'])
    value=fixture(evidence['rate'],evidence['rate_std'])
    value['source_stamp_ns']=data['source_ns'];value['kinematic_time']=evidence
    before=deepcopy(value);converted=reported_time_view(value)
    assert converted is not None and value==before
    new=converted['tracks'][0];short=deepcopy(new)
    short['d_source_motion'].update(evidence['short_window_forecast_floor'])
    short['d_source_motion'].pop('short_window_forecast_floor')
    return value,new,short


@pytest.mark.parametrize('age',[0.,.1,.3,.6])
@pytest.mark.parametrize('seconds',[0.,.1,.5,1.,2.3])
def test_actual_prediction_contains_full_short_window_forecast_and_mean_shift(age,seconds):
    _,new,short=new_and_short_view()
    mean,covariance=projected_moments(new,seconds,age,1.5,.15)
    old_mean,old_covariance=projected_moments(short,seconds,age,1.5,.15)
    assert np.linalg.eigvalsh(covariance-old_covariance).min()>-1e-9
    if seconds==0:
        np.testing.assert_array_equal(mean,old_mean)
        np.testing.assert_array_equal(covariance,old_covariance)
    else:
        angles=np.linspace(0,2*np.pi,301);unit=np.array([np.cos(angles),np.sin(angles)])
        values,axes=np.linalg.eigh(old_covariance)
        points=old_mean[:,None]+2*(axes*np.sqrt(values))@unit-mean[:,None]
        assert np.max(np.sum(points*np.linalg.solve(covariance,points),axis=0))<=4.+1e-8


@pytest.mark.parametrize('mutation',['missing','source','std','future','span'])
def test_missing_or_weakened_short_forecast_evidence_cannot_grant_permission(mutation):
    value,_,_=new_and_short_view();short=value['kinematic_time']['short_window_forecast_floor']
    if mutation=='missing':value['kinematic_time'].pop('short_window_forecast_floor')
    elif mutation=='source':short['last_source_ns']-=1
    elif mutation=='std':value['kinematic_time']['rate_std']=.1500000001
    elif mutation=='future':short['future_rate_std']=0.
    else:short['first_source_ns']=short['last_source_ns']-2_000_000_000
    assert reported_time_view(value)is None
