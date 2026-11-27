"""Same original observation times, physical clock and unchanged future guards."""
from collections import deque
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
import json
import math
import numpy as np
import pytest
from edgenode_dynamic_overtake.kinematic_time import KinematicTimeHistory
from edgenode_dynamic_overtake.motion_time_confidence import fit_motion_confidence,BASIS
from edgenode_dynamic_overtake.reported_time import reported_time_view,projected_moments
from test_reported_time import fixture


def synthetic(stretch=1.,noise=0.):
    history=KinematicTimeHistory();observations=[];origin=1_000_000_000
    for i in range(40):
        physical=i*.05
        source=origin+round(stretch*(i*.075+(.01 if i%2 else 0.))*1e9)
        history.add(source,(5*physical,0.),5.)
        if i%2==0:observations.append((source,(2*physical+noise*(-1)**(i//2),0.)))
    return history,observations


def physical_view():
    history,rows=synthetic();fit=fit_motion_confidence(rows,history,.09)
    raw=fixture(.7,.04);source=rows[-1][0];raw['source_stamp_ns']=source;raw['kinematic_time']['last_source_ns']=source
    raw['tracks'][0].update(observed_ns=source,missed=False,reported_motion_confidence=fit)
    return raw


def test_physical_constant_motion_is_invariant_to_irregular_source_clock_scale():
    estimates=[]
    for stretch in (.8,1.,1.3):
        h,rows=synthetic(stretch);before=list(h.rows);original=deepcopy(rows)
        value=fit_motion_confidence(rows,h,.09);estimates.append(value)
        assert value['mean_velocity_xy_mps']==pytest.approx([2.,0.])
        assert value['last_source_ns']==rows[-1][0]and value['original_sources']==[s for s,_ in rows]
        assert list(h.rows)==before and rows==original
        assert value['motion_sigma_mps']>=math.sqrt(.09/value['position_regression_denominator_s2'])
    assert [v['motion_sigma_mps']for v in estimates]==pytest.approx([estimates[0]['motion_sigma_mps']]*3)


def test_actual_r20b_original_measured_history_preserves_a_rejected_point_three_case():
    path=Path(__file__).parent/'data/d100-r20b-matched-motion-confidence.json';x=json.loads(path.read_text());h=KinematicTimeHistory();h.rows=deque((s,tuple(p),v)for s,p,v in x['ego_history'])
    value=fit_motion_confidence(x['track_history'],h,x['measurement_variance'])
    assert value['motion_sigma_mps']==pytest.approx(x['fit']['motion_sigma_mps'])
    assert value['mean_velocity_xy_mps']==pytest.approx(x['fit']['mean_velocity_xy_mps'])
    assert value['motion_sigma_mps']>.3
    assert value['position_measurement_variance']>=x['measurement_variance']


@pytest.mark.parametrize('failure',['stationary','gap','missing_bracket','too_few','reversed','nan_position','bad_variance'])
def test_missing_or_invalid_physical_clock_never_grants_confidence(failure):
    h,rows=synthetic();variance=.09
    if failure=='stationary':h.rows=deque((s,p,0.)for s,p,v in h.rows)
    if failure=='gap':h.rows=deque(list(h.rows)[:8]+list(h.rows)[15:])
    if failure=='missing_bracket':h.rows.pop();rows[-1]=(rows[-1][0]+500_000_000,rows[-1][1])
    if failure=='too_few':rows=rows[:4]
    if failure=='reversed':rows=list(reversed(rows))
    if failure=='nan_position':rows[5]=(rows[5][0],(float('nan'),0.))
    if failure=='bad_variance':variance=0.
    assert fit_motion_confidence(rows,h,variance)is None


def test_measured_position_scatter_still_fails_original_point_three_gate():
    h,rows=synthetic(noise=1.)
    assert fit_motion_confidence(rows,h,.09)['motion_sigma_mps']>.3


def test_reported_confidence_does_not_change_kf_velocity_any_future_or_current_covariance():
    raw=physical_view();original=deepcopy(raw);baseline=deepcopy(raw);baseline['tracks'][0].pop('reported_motion_confidence')
    new=reported_time_view(raw)['tracks'][0];old=reported_time_view(baseline)['tracks'][0]
    assert raw==original and new['d_motion_sigma_basis']==BASIS
    assert new['velocity_xy_mps']==old['velocity_xy_mps']and new['covariance']==old['covariance']
    for age in (0.,.3,.6):
        for t in (0.,.5,2.3):
            a=projected_moments(new,t,age,1.5,.15);b=projected_moments(old,t,age,1.5,.15)
            assert np.array_equal(a[0],b[0])and np.array_equal(a[1],b[1])
    assert new['motion_sigma_mps']==raw['tracks'][0]['reported_motion_confidence']['motion_sigma_mps']
    assert new['d_source_motion']['motion_sigma_source_mps']==raw['tracks'][0]['motion_sigma_mps']


@pytest.mark.parametrize('field,value',[('last_source_ns',2),('sources',True),('original_sources',[1,1,2,3,4]),('source_span_s',.3),('position_sigma_mps',0.),('position_regression_denominator_s2',0.),('motion_sigma_mps',.001),('actor_input_used',True),('source_clock_unchanged',False),('kinematic_span_s',float('nan'))])
def test_malformed_confidence_cannot_replace_original_motion_gate(field,value):
    raw=physical_view();raw['tracks'][0]['reported_motion_confidence'][field]=value
    assert reported_time_view(raw)is None


def test_old_or_missed_observation_cannot_claim_current_physical_confidence():
    raw=physical_view();raw['tracks'][0]['missed']=True
    assert reported_time_view(raw)is None
    raw=physical_view();raw['tracks'][0]['observed_ns']-=1
    assert reported_time_view(raw)is None


def test_node_only_uses_current_complete_observed_history_and_keeps_measurement_floor():
    from edgenode_dynamic_overtake.tracking_node import RoadTrackingNode
    h,rows=synthetic();source=rows[-1][0]
    track=SimpleNamespace(identifier=1,observed_ns=source,history=rows,motion_history_variances=[(s,.1 if i==5 else .09)for i,(s,_)in enumerate(rows)])
    node=SimpleNamespace(kinematic_history=h,_d_motion_confidence_cache={},tracker=SimpleNamespace(filter=SimpleNamespace(tracks={1:track})))
    result=RoadTrackingNode.motion_confidence(node,track,source)
    assert result['position_measurement_variance']>=.1
    assert RoadTrackingNode.motion_confidence(node,track,source)is result
    assert RoadTrackingNode.motion_confidence(node,track,source+1)is None
    track.history=rows[:-1];node._d_motion_confidence_cache={}
    assert RoadTrackingNode.motion_confidence(node,track,source)is None
