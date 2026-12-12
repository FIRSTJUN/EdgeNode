"""Actual R12b: zero-innovation intervals stole the measured vehicle ID."""
import copy
from dataclasses import replace
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from edgenode_dynamic_overtake.source_body_measurement import merge_owned_intervals
from test_prior_owned_view import actual


def fixture():return actual('d100-r12b-interval-steals-measurement.json')


def merge(value,tracker,observations,owners=None):
    return merge_owned_intervals(observations,owners or value['source_owners'],
        value['models'],tracker.tracks,value['source_ns'],tracker.process_modes,
        tracker.source_ns,tracker)


def test_actual_zero_innovation_interval_wins_and_births_duplicate_without_merge():
    value,tracker,observations=fixture()
    assert value['source_owners']==[1,None]
    assert not observations[0].point_axes and len(observations[1].point_axes)==2
    assert value['assignment']['columns']==[0]
    tracker.update(value['source_ns'],observations,source_owners=value['source_owners'])
    for track in tracker.tracks.values():
        expected=value['filter_after'][str(track.identifier)]
        assert np.array_equal(track.state,np.asarray(expected['state']))
        assert np.array_equal(track.covariance,np.asarray(expected['covariance']))


def test_actual_one_measured_body_replaces_redundant_intervals_and_retains_all_raw():
    value,tracker,observations=fixture();before=copy.deepcopy(tracker.tracks[1])
    combined,owners,evidence=merge(value,tracker,observations)
    assert len(combined)==1 and owners==[1]
    assert combined[0].center_xy==observations[1].center_xy
    assert combined[0].point_axes==observations[1].point_axes
    assert combined[0].footprints==observations[1].footprints+observations[0].footprints
    assert np.array_equal(tracker.tracks[1].state,before.state)
    assert np.array_equal(tracker.tracks[1].covariance,before.covariance)
    _,reference,original=fixture()
    reference.update(value['source_ns'],[original[1]])
    result=tracker.update(value['source_ns'],combined,source_owners=owners)
    assert [t.identifier for t in result]==[1]
    assert np.array_equal(result[0].state,reference.tracks[1].state)
    assert np.array_equal(result[0].covariance,reference.tracks[1].covariance)
    assert evidence[0]['prior_expansion_m']==0.
    assert evidence[0]['original_statistical_gate_still_required']


@pytest.mark.parametrize('case',('no_owner','different_owner','stale','unknown',
    'unconditioned','outside','interval_incompatible','ambiguous_body','unproven_model'))
def test_independent_or_uncertain_observations_remain_separate(case):
    value,tracker,observations=fixture();owners=list(value['source_owners'])
    if case=='no_owner':owners=[None,None]
    if case=='different_owner':owners=[1,2]
    if case=='stale':tracker.tracks[1].observed_ns=value['source_ns']-600_000_001
    if case=='unknown':tracker.tracks[1].frames=1
    if case=='unconditioned':tracker.process_modes[1]=False
    if case=='outside':observations[0]=replace(observations[0],footprints=tuple(tuple((x+3.,y)for x,y in p)for p in observations[0].footprints))
    if case=='interval_incompatible':observations[0]=replace(observations[0],interval_axes=tuple((a,lo+100,hi+100)for a,lo,hi in observations[0].interval_axes))
    if case=='ambiguous_body':observations.append(observations[1]);owners.append(None)
    if case=='unproven_model':value['models'][1]['observed_position_axes']=1
    combined,actual_owners,evidence=merge(value,tracker,observations,owners)
    assert combined==observations and actual_owners==owners and not evidence


def test_original_statistical_rejection_survives_body_ownership():
    value,tracker,observations=fixture();combined,owners,_=merge(value,tracker,observations)
    tracker.tracks[1].state[0]+=100.
    result=tracker.update(value['source_ns'],combined,source_owners=owners)
    assert len(result)==2 and tracker.tracks[1].observed_ns<value['source_ns']


def test_live_tuple_model_coordinates_have_the_same_contract_as_json_fixture():
    value,tracker,observations=fixture()
    for model in value['models']:model['fitted_center_xy']=tuple(model['fitted_center_xy'])
    combined,owners,evidence=merge(value,tracker,observations)
    assert len(combined)==1 and owners==[1] and evidence


def test_actual_three_view_source_uses_the_measurement_after_original_overlap_merge():
    from edgenode_dynamic_overtake.view_tracker import ViewConsistentTracker
    value,road,_=fixture()
    source=json.loads((Path(__file__).parent/'data/d100-r12b-interval-view-input.json').read_text())
    view=ViewConsistentTracker.__new__(ViewConsistentTracker)
    view.__dict__.update(filter=road,length_prior=4.93,width_prior=2.12,
        matcher=SimpleNamespace(links=value['native_links'],bbox_candidate=lambda *a:True),
        stationary={},lanes={},source_support_association=True,
        rear_roi_max_x_m=source['rear_roi_max_x_m'],rear_edge_margin_m=source['rear_edge_margin_m'])
    tracks=view.update(source['envelope'],source['ego'])
    assert [t.identifier for t in tracks]==[1]
    assert tracks[0].observed_ns==source['source_ns']
    assert any(e['kind']=='UNIQUE_OWNED_INTERVAL_INSIDE_SAME_SOURCE_MEASURED_BODY'
        for e in view.source_association_evidence)
