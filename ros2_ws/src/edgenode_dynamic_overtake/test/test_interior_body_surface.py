"""R16: an interior patch's inferred face was born as a second vehicle."""
from dataclasses import replace
import copy
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from edgenode_dynamic_overtake.source_body_measurement import merge_owned_intervals
from test_prior_owned_view import actual


def fixture():return actual('d100-r16-interior-face-duplicate.json')


def merge(value,tracker,observations,owners=None):
    return merge_owned_intervals(observations,owners or value['source_owners'],
        value['models'],tracker.tracks,value['source_ns'],tracker.process_modes,
        tracker.source_ns,tracker)


def test_actual_unmerged_interior_face_fails_original_gate_and_births_duplicate():
    value,tracker,observations=fixture()
    assert value['source_owners']==[None,1]
    assert [len(o.point_axes)for o in observations]==[2,1]
    assert value['assignment']['cost'][0][1]==1e9
    tracks=tracker.update(value['source_ns'],observations,source_owners=value['source_owners'])
    assert [t.identifier for t in tracks]==[1,2]
    for t in tracks:
        expected=value['filter_after'][str(t.identifier)]
        assert np.array_equal(t.state,np.asarray(expected['state']))
        assert np.array_equal(t.covariance,np.asarray(expected['covariance']))


def test_actual_interior_raw_patch_retains_primary_measurement_and_its_gate():
    value,tracker,observations=fixture();before=copy.deepcopy(tracker.tracks[1])
    combined,owners,evidence=merge(value,tracker,observations)
    assert len(combined)==1 and owners==[1]
    assert combined[0].center_xy==observations[0].center_xy
    assert combined[0].point_axes==observations[0].point_axes
    assert combined[0].footprints==observations[0].footprints+observations[1].footprints
    assert np.array_equal(before.state,tracker.tracks[1].state)
    assert np.array_equal(before.covariance,tracker.tracks[1].covariance)
    _,reference,original=fixture();reference.update(value['source_ns'],[original[0]])
    tracks=tracker.update(value['source_ns'],combined,source_owners=owners)
    assert [t.identifier for t in tracks]==[1]
    assert np.array_equal(tracks[0].state,reference.tracks[1].state)
    assert np.array_equal(tracks[0].covariance,reference.tracks[1].covariance)
    assert evidence[0]['prior_expansion_m']==0.
    assert evidence[0]['original_statistical_gate_still_required']


@pytest.mark.parametrize('case',('no_owner','stale','unknown','unconditioned',
    'outside','interval_incompatible','ambiguous_body','different_owner',
    'long_surface','transverse_point_axis','unproven_model'))
def test_uncertain_or_independent_interior_patch_keeps_its_hypothesis(case):
    value,tracker,observations=fixture();owners=list(value['source_owners'])
    if case=='no_owner':owners=[None,None]
    if case=='stale':tracker.tracks[1].observed_ns=value['source_ns']-600_000_001
    if case=='unknown':tracker.tracks[1].frames=1
    if case=='unconditioned':tracker.process_modes[1]=False
    if case=='outside':observations[1]=replace(observations[1],footprints=tuple(tuple((x+3.,y)for x,y in p)for p in observations[1].footprints))
    if case=='interval_incompatible':observations[1]=replace(observations[1],interval_axes=tuple((a,lo+100.,hi+100.)for a,lo,hi in observations[1].interval_axes))
    if case=='ambiguous_body':observations.append(observations[0]);owners.append(None)
    if case=='different_owner':owners[0]=2
    if case=='long_surface':observations[1]=replace(observations[1],footprints=observations[1].footprints+observations[0].footprints)
    if case=='transverse_point_axis':observations[1]=replace(observations[1],point_axes=(observations[1].interval_axes[0][0],))
    if case=='unproven_model':value['models'][0]['observed_position_axes']=1
    combined,identities,evidence=merge(value,tracker,observations,owners)
    assert combined==observations and identities==owners and not evidence


def test_measured_primary_still_has_to_pass_original_statistical_gate():
    value,tracker,observations=fixture();combined,owners,_=merge(value,tracker,observations)
    tracker.tracks[1].state[0]+=100.
    tracks=tracker.update(value['source_ns'],combined,source_owners=owners)
    assert len(tracks)==2 and tracker.tracks[1].observed_ns<value['source_ns']


def test_actual_three_sensor_view_assigns_one_id_and_preserves_original_raw_parts():
    from edgenode_dynamic_overtake.view_tracker import ViewConsistentTracker
    value,road,_=fixture()
    source=json.loads((Path(__file__).parent/'data/d100-r16-interior-face-view-input.json').read_text())
    view=ViewConsistentTracker.__new__(ViewConsistentTracker)
    view.__dict__.update(filter=road,length_prior=4.93,width_prior=2.12,
        matcher=SimpleNamespace(links=value['native_links'],bbox_candidate=lambda *a:True),
        stationary={},lanes={},source_support_association=True,
        rear_roi_max_x_m=source['rear_roi_max_x_m'],rear_edge_margin_m=source['rear_edge_margin_m'])
    tracks=view.update(source['envelope'],source['ego'])
    assert [t.identifier for t in tracks]==[1]
    assert tracks[0].observed_ns==source['source_ns']
    assert any(e['kind']=='UNIQUE_OWNED_INTERIOR_FACE_INSIDE_SAME_SOURCE_MEASURED_BODY'
        for e in view.source_association_evidence)
