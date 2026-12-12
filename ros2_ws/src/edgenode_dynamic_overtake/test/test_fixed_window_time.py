from copy import deepcopy
from pathlib import Path
import json
import numpy as np
import pytest
from edgenode_dynamic_overtake.kinematic_time import (
    BASIS,KinematicTimeHistory,LONG_WINDOW,RECOVERY_VALIDATION_MAX_AGE_NS,
    SHARED_ENDPOINTS,LOW_SPEED_CONTINUATION,
    LOW_SPEED_CONTINUATION_MAX_AGE_NS,LOW_SPEED_CONTINUATION_MAX_SPEED_MPS)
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
    assert value['rate_std']==pytest.approx(.06144536145072433)
    assert value['uncertainty_model']==LONG_WINDOW
    original_long=value['original_long_window_forecast_floor']
    assert original_long==data['fixed_long_measurement']
    short=value['short_window_forecast_floor']
    assert short==data['original_short_measurement']
    assert short['rate_std']>.15
    assert value['rate_std']<=.15
    assert value['future_rate_std']>=original_long['future_rate_std']*(
        value['rate']/original_long['rate'])**2
    assert value['future_rate_std']>=short['future_rate_std']*(value['rate']/short['rate'])**2
    assert list(new.rows)==before==list(old.rows)
    assert max(ns for ns,_,_ in new.rows)==data['latest_available_source_ns']


def test_longest_fixed_window_cannot_search_for_a_favorable_shorter_one():
    h=KinematicTimeHistory(uncertainty_model=LONG_WINDOW);origin=1_000_000_000;position=0.
    for i in range(25):
        if i:position+=5*.1*(.1 if i<=3 else 1.)
        h.add(origin+i*100_000_000,(position,0.),5.)
    source=origin+2_400_000_000
    assert h.measure(origin+300_000_000,source)['rate_std']<.15
    assert h.measure(origin,source)['rate_std']>.15
    assert h.estimate(source)is None


def test_actual_20261124_long_precision_failure_uses_strict_longer_precision():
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
    value=h.estimate(source)
    assert data['recorded_kinematic_time'] is None and value is not None
    assert value['rate_std']==pytest.approx(.1148586405988343)
    assert value['rate_std']<=.15
    assert value['original_long_window_forecast_floor']==measured
    assert reported_time_view(fixture(measured['rate'],measured['rate_std'])) is None
    wire=fixture(value['rate'],value['rate_std'])
    wire['source_stamp_ns']=source;wire['kinematic_time']=value
    assert reported_time_view(wire) is not None
    assert list(h.rows)==before


def test_actual_r2_hold_preserves_old_failure_as_forecast_floor():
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
    value=h.estimate(source)
    assert data['recorded_kinematic_time'] is None and value is not None
    assert value['rate_std']==pytest.approx(.13082746231900455)
    assert value['rate_std']<=.15
    assert value['original_long_window_forecast_floor']==measured
    assert reported_time_view(fixture(measured['rate'],measured['rate_std'])) is None
    wire=fixture(value['rate'],value['rate_std'])
    wire['source_stamp_ns']=source;wire['kinematic_time']=value
    assert reported_time_view(wire) is not None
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


def test_current_long_estimate_adds_three_recent_exact_ego_source_proofs():
    h=KinematicTimeHistory(uncertainty_model=LONG_WINDOW)
    origin=1_000_000_000
    for i in range(45):
        elapsed=i*.05
        h.add(origin+i*50_000_000,(5.*elapsed,0.),5.)
    source=h.rows[-1][0];before=list(h.rows);ordinary=h.estimate(source)
    value=h.estimate_with_recovery_sources(source)
    assert ordinary is not None and 'recovery_validation_sources' not in ordinary
    proof=value['recovery_validation_sources']
    assert isinstance(proof,tuple) and len(proof)==3
    assert [row['source_ns']for row in proof]==[row[0]for row in list(h.rows)[-3:]]
    assert [set(row)for row in proof]==[{
        'source_ns','basis','uncertainty_model','rate','rate_std'}]*3
    for row in proof:
        assert row['basis']==BASIS and row['uncertainty_model']==LONG_WINDOW
        assert row['rate']==pytest.approx(1.) and 0.<=row['rate_std']<=.15
        assert 0<=source-row['source_ns']<=RECOVERY_VALIDATION_MAX_AGE_NS
    assert {k:v for k,v in value.items()if k!='recovery_validation_sources'}==ordinary
    assert list(h.rows)==before
    misses=h._recovery_cache_misses;hits=h._recovery_cache_hits
    repeated=h.estimate_with_recovery_sources(source)
    assert repeated==value and h._recovery_cache_misses==misses
    assert h._recovery_cache_hits==hits+2


def test_recovery_proof_never_searches_past_a_failing_recent_exact_source(monkeypatch):
    h=KinematicTimeHistory(uncertainty_model=LONG_WINDOW)
    source=1_000_000_000
    for stamp in (300_000_000,400_000_000,500_000_000,600_000_000,
                  700_000_000,800_000_000,900_000_000):
        h.rows.append((stamp,(0.,0.),1.))
    calls=[]
    def estimate(stamp):
        calls.append(stamp)
        if stamp==800_000_000:return None
        return dict(basis=BASIS,uncertainty_model=LONG_WINDOW,
                    last_source_ns=stamp,source_timestamps_unchanged=True,
                    rate=1.,rate_std=.1)
    monkeypatch.setattr(h,'estimate',estimate)
    value=h.estimate_with_recovery_sources(source)
    assert 'recovery_validation_sources' not in value
    assert calls==[source,700_000_000,800_000_000]
    assert source-700_000_000<=RECOVERY_VALIDATION_MAX_AGE_NS


def low_speed_continuation_fixture():
    h=KinematicTimeHistory(uncertainty_model=LONG_WINDOW)
    origin=1_000_000_000
    for i in range(45):
        elapsed=i*.05
        h.add(origin+i*50_000_000,(5.*elapsed,0.),5.)
    anchor_source=h.rows[-1][0]
    native=h.estimate_with_recovery_sources(anchor_source)
    position=h.rows[-1][1]
    current=anchor_source+50_000_000
    h.add(current,position,0.)
    continuation=h.estimate_with_recovery_sources(current)
    value=fixture(continuation['rate'],continuation['rate_std'])
    value['source_stamp_ns']=current
    value['kinematic_time']=continuation
    return h,anchor_source,current,value


def test_low_speed_gap_carries_only_last_native_rate_at_worst_present_precision():
    h,anchor_source,current,value=low_speed_continuation_fixture()
    evidence=value['kinematic_time'];proof=evidence['low_speed_continuation']
    assert proof['basis']==LOW_SPEED_CONTINUATION
    assert proof['anchor_source_ns']==anchor_source
    assert proof['current_source_ns']==current
    assert proof['maximum_age_s']==LOW_SPEED_CONTINUATION_MAX_AGE_NS/1e9
    assert proof['maximum_reported_speed_mps']==LOW_SPEED_CONTINUATION_MAX_SPEED_MPS
    assert evidence['rate_std']==.15
    assert evidence['future_rate_std']>=.15
    assert 'recovery_validation_sources' not in evidence
    assert evidence['continuation_anchor_evidence']['last_source_ns']==anchor_source
    converted=reported_time_view(value)
    assert converted is not None
    source=converted['tracks'][0]['d_source_motion']
    assert source['rate_std']==.15
    assert source['low_speed_continuation']==proof
    assert h.estimate(current) is None


@pytest.mark.parametrize('mutation',(
    'age','speed','anchor_source','rate','precision','anchor_evidence'))
def test_low_speed_continuation_tampering_never_creates_reported_time(mutation):
    _,_,_,value=low_speed_continuation_fixture()
    evidence=value['kinematic_time'];proof=evidence['low_speed_continuation']
    if mutation=='age':proof['age_s']=LOW_SPEED_CONTINUATION_MAX_AGE_NS/1e9+1e-9
    elif mutation=='speed':proof['reported_speed_mps']=1.700000001
    elif mutation=='anchor_source':proof['anchor_source_ns']+=1
    elif mutation=='rate':evidence['rate']+=.001
    elif mutation=='precision':evidence['rate_std']=.149
    else:evidence['continuation_anchor_evidence']['rate_std']=.16
    assert reported_time_view(value) is None


def test_low_speed_continuation_expires_and_relocation_clears_its_anchor():
    h,anchor_source,current,_=low_speed_continuation_fixture()
    position=h.rows[-1][1]
    expired=anchor_source+LOW_SPEED_CONTINUATION_MAX_AGE_NS+50_000_000
    for source in range(current+50_000_000,expired+1,50_000_000):
        h.add(source,position,0.)
    assert h.estimate_with_recovery_sources(expired) is None

    h,_,current,_=low_speed_continuation_fixture()
    assert h.add(current+50_000_000,(1000.,1000.),0.)
    assert h._last_native_estimate is None
    assert h.estimate_with_recovery_sources(current+50_000_000) is None


def test_low_speed_continuation_keeps_fail_closed_deceleration_plus_native_window():
    h,anchor_source,current,_=low_speed_continuation_fixture()
    position=h.rows[-1][1]
    # A301 r231 needed 5.46 s to pass the native estimator's 0.5 m/s floor
    # after fail-closed braking and a live-conflict retry. Preserve the full
    # 2.4 s fixed-window opportunity plus bounded scheduling margin without
    # treating any carried source as native evidence.
    reacquisition_end=anchor_source+8_500_000_000
    for source in range(current+50_000_000,reacquisition_end+1,50_000_000):
        h.add(source,position,0.)
    continuation=h.estimate_with_recovery_sources(reacquisition_end)
    assert continuation is not None
    assert continuation['low_speed_continuation']['age_s']==8.5
    assert continuation['rate_std']==.15
    assert 'recovery_validation_sources' not in continuation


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


def new_and_floor_views():
    data,_,h=original_failure();evidence=h.estimate(data['source_ns'])
    value=fixture(evidence['rate'],evidence['rate_std'])
    value['source_stamp_ns']=data['source_ns'];value['kinematic_time']=evidence
    before=deepcopy(value);converted=reported_time_view(value)
    assert converted is not None and value==before
    new=converted['tracks'][0];floors={}
    for name in ('original_long_window_forecast_floor',
                 'short_window_forecast_floor'):
        floor=deepcopy(new)
        floor['d_source_motion'].update(evidence[name])
        floor['d_source_motion'].pop('original_long_window_forecast_floor',None)
        floor['d_source_motion'].pop('short_window_forecast_floor',None)
        floors[name]=floor
    return value,new,floors


@pytest.mark.parametrize('age',[0.,.1,.3,.6])
@pytest.mark.parametrize('seconds',[0.,.1,.5,1.,2.3])
@pytest.mark.parametrize('floor_name',[
    'original_long_window_forecast_floor','short_window_forecast_floor'])
def test_actual_prediction_contains_every_previous_forecast_and_mean_shift(
        age,seconds,floor_name):
    _,new,floors=new_and_floor_views();floor=floors[floor_name]
    mean,covariance=projected_moments(new,seconds,age,1.5,.15)
    old_mean,old_covariance=projected_moments(floor,seconds,age,1.5,.15)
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
    value,_,_=new_and_floor_views();short=value['kinematic_time']['short_window_forecast_floor']
    if mutation=='missing':value['kinematic_time'].pop('short_window_forecast_floor')
    elif mutation=='source':short['last_source_ns']-=1
    elif mutation=='std':value['kinematic_time']['rate_std']=.1500000001
    elif mutation=='future':short['future_rate_std']=0.
    else:short['first_source_ns']=short['last_source_ns']-2_000_000_000
    assert reported_time_view(value)is None


@pytest.mark.parametrize('mutation',['missing','source','future','span'])
def test_missing_or_weakened_former_long_forecast_cannot_grant_permission(mutation):
    value,_,_=new_and_floor_views()
    evidence=value['kinematic_time']
    original=evidence['original_long_window_forecast_floor']
    if mutation=='missing':evidence.pop('original_long_window_forecast_floor')
    elif mutation=='source':original['last_source_ns']-=1
    elif mutation=='future':original['future_rate_std']=0.
    else:original['first_source_ns']=original['last_source_ns']-1_000_000_000
    assert reported_time_view(value)is None
