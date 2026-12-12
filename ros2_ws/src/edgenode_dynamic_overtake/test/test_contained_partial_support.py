"""Actual R29: an interior longitudinal face stole a partial width update."""
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import json
import numpy as np
import pytest
from test_prior_owned_view import actual
from edgenode_dynamic_overtake.contained_partial_support import merge_contained_partial_support


def fixture():
    return actual('d100-r29-contained-partial-rear-duplicate.json')


def merge(f,t,obs,owners=None):
    return merge_contained_partial_support(obs,owners or f['source_owners'],f['models'],
        t.tracks,f['source_ns'],t.process_modes)


def test_original_single_assignment_reproduces_actual_two_ids_and_covariance():
    f,t,obs=fixture();assert f['source_owners']==[2,None]
    assert [len(o.point_axes)for o in obs]==[1,1]
    result=t.update(f['source_ns'],obs,source_owners=f['source_owners'])
    assert [x.identifier for x in result]==[2,3]
    for x in result:
        assert np.array_equal(x.state,np.asarray(f['filter_after'][str(x.identifier)]['state']))
        assert np.array_equal(x.covariance,np.asarray(f['filter_after'][str(x.identifier)]['covariance']))


def test_real_contained_patch_keeps_original_partial_measurement_once_and_raw_parts():
    f,t,obs=fixture();before=deepcopy(t.tracks[2]);combined,owners,proof=merge(f,t,obs)
    assert len(combined)==1 and owners==[2]
    kept=combined[0];assert kept.center_xy==obs[1].center_xy
    assert kept.point_axes==obs[1].point_axes and kept.interval_axes==obs[1].interval_axes
    assert kept.footprints==obs[1].footprints+obs[0].footprints
    assert np.array_equal(t.tracks[2].state,before.state)
    _,reference,original=fixture();reference.update(f['source_ns'],[original[1]])
    result=t.update(f['source_ns'],combined,source_owners=owners)
    assert [x.identifier for x in result]==[2]
    assert np.array_equal(result[0].state,reference.tracks[2].state)
    assert np.array_equal(result[0].covariance,reference.tracks[2].covariance)
    assert result[0].history==reference.tracks[2].history==before.history
    # The hidden longitudinal midpoint is not a second position measurement.
    assert result[0].state[1]!=kept.center_xy[1]
    assert proof[0]['raw_hull_buffer_m']==proof[0]['prior_expansion_m']==0.
    assert not proof[0]['hidden_axis_midpoint_used_as_measurement']


@pytest.mark.parametrize('case',['no_owner','stale','unknown','unconditioned','outside',
    'different_owner','ambiguous_body','full_position','wrong_axis','wrong_model',
    'wrong_link','mismatched_dimensions','nonlocal_surface','broad_patch'])
def test_unproven_ambiguous_or_independent_support_retains_each_hypothesis(case):
    f,t,obs=fixture();owners=list(f['source_owners'])
    if case=='no_owner':owners=[None,None]
    if case=='stale':t.tracks[2].observed_ns=f['source_ns']-600_000_001
    if case=='unknown':t.tracks[2].frames=1
    if case=='unconditioned':t.process_modes[2]=False
    if case=='outside':obs[0]=replace(obs[0],footprints=tuple(tuple((x+3.,y)for x,y in p)for p in obs[0].footprints))
    if case=='different_owner':owners[1]=3
    if case=='ambiguous_body':obs.append(obs[1]);owners.append(None)
    if case=='full_position':obs[1]=replace(obs[1],point_axes=obs[0].point_axes+obs[1].point_axes,interval_axes=())
    if case=='wrong_axis':obs[0]=replace(obs[0],point_axes=obs[1].point_axes)
    if case=='wrong_model':f['models'][1]['view_constraints'][1]['kind']='VISIBLE_SUPPORT_INTERVAL'
    if case=='wrong_link':f['models'][1]['native_link']='other'
    if case=='mismatched_dimensions':obs[1]=replace(obs[1],model_width_m=2.5)
    if case=='nonlocal_surface':obs[0]=replace(obs[0],surface_center_xy=(300.,1800.))
    if case=='broad_patch':obs[0]=replace(obs[0],footprints=obs[0].footprints+obs[1].footprints)
    result,identities,proof=merge(f,t,obs,owners)
    assert result==obs and identities==owners and not proof


def test_original_statistical_gate_is_required_after_identity_metadata_merge():
    f,t,obs=fixture();combined,owners,_=merge(f,t,obs);t.tracks[2].state[0]+=100.
    result=t.update(f['source_ns'],combined,source_owners=owners)
    assert len(result)==2 and t.tracks[2].observed_ns<f['source_ns']


def test_actual_three_sensor_view_keeps_one_identity_with_every_original_raw_piece():
    from edgenode_dynamic_overtake.view_tracker import ViewConsistentTracker
    f,road,_=fixture();v=json.loads((Path(__file__).parent/'data/d100-r29-contained-partial-rear-view-input.json').read_text())
    tracker=ViewConsistentTracker.__new__(ViewConsistentTracker)
    tracker.__dict__.update(filter=road,length_prior=4.93,width_prior=2.12,
        matcher=SimpleNamespace(links=f['native_links'],bbox_candidate=lambda*a:True),
        stationary={},lanes={},source_support_association=True,
        rear_roi_max_x_m=v['rear_roi_max_x_m'],rear_edge_margin_m=v['rear_edge_margin_m'])
    result=tracker.update(v['envelope'],v['ego'])
    assert [t.identifier for t in result]==[2] and result[0].observed_ns==f['source_ns']
    assert any(p['kind']=='OWNED_INTERIOR_FACE_INSIDE_PARTIAL_RAW_SUPPORT_HULL'for p in tracker.source_association_evidence)


def test_actual_return_interior_face_keeps_the_original_partial_update_and_covariance():
    name='d100-return-contained-source-support-20261124.json'
    f,t,obs=actual(name)
    # The original recorded assignment created ID 2, despite both raw
    # supports fitting one body and the face being inside the larger hull.
    assert f['source_owners']==[1,None]
    assert sorted(f['filter_after'])==['1','2']
    yaw=f['models'][0]['native_heading_rad']
    forward=np.array((np.cos(yaw),np.sin(yaw)))
    raw=np.asarray([p for piece in obs[0].footprints for p in piece])
    assert float(np.ptp(raw@forward))==pytest.approx(.7871030381595574)
    combined,owners,proof=merge(f,t,obs)
    assert len(combined)==1 and owners==[1] and proof
    assert combined[0].point_axes==obs[1].point_axes
    assert combined[0].interval_axes==obs[1].interval_axes
    assert combined[0].footprints==obs[1].footprints+obs[0].footprints
    _,reference,original=actual(name)
    reference.update(f['source_ns'],[original[1]])
    result=t.update(f['source_ns'],combined,source_owners=owners)
    assert [a.identifier for a in result]==[1]
    assert np.array_equal(result[0].state,reference.tracks[1].state)
    assert np.array_equal(result[0].covariance,reference.tracks[1].covariance)
    assert result[0].history==reference.tracks[1].history


def test_actual_return_three_views_keep_the_fresh_parent_id_without_a_hidden_axis_measurement():
    from edgenode_dynamic_overtake.view_tracker import ViewConsistentTracker
    f,road,_=actual('d100-return-contained-source-support-20261124.json')
    v=json.loads((Path(__file__).parent/'data/d100-return-contained-source-view-20261124.json').read_text())
    tracker=ViewConsistentTracker.__new__(ViewConsistentTracker)
    tracker.__dict__.update(filter=road,length_prior=4.93,width_prior=2.12,
        matcher=SimpleNamespace(links=f['native_links'],bbox_candidate=lambda*a:True),
        stationary={},lanes={},source_support_association=True,
        rear_roi_max_x_m=v['rear_roi_max_x_m'],rear_edge_margin_m=v['rear_edge_margin_m'])
    result=tracker.update(v['envelope'],v['ego'])
    assert [a.identifier for a in result]==[1]
    assert result[0].observed_ns==f['source_ns']
    evidence=tracker.source_association_evidence
    assert any(p['kind']=='OWNED_INTERIOR_FACE_INSIDE_PARTIAL_RAW_SUPPORT_HULL'for p in evidence)
