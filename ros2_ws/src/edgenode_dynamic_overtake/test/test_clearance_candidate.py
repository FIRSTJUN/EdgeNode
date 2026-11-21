"""A farther lane-internal candidate keeps the same geometric safety gates."""
import pytest
from edgenode_dynamic_overtake.lane_clearance import clearance_pair,parallel_clearance
from edgenode_dynamic_overtake.trajectory import transition_length
from edgenode_planning.lane_geometry import LanePair


def pair():
    return LanePair([(0.,0.,0.),(143.,0.,0.)],[(0.,3.5,0.),(143.,3.5,0.)],
        [('native','adjacent')],'left',[143.])


def test_additional_candidate_reserves_more_transition_length_and_preserves_native_reference():
    original=pair();previous=clearance_pair(original,.5);extended=clearance_pair(original,.6)
    assert extended.native_adjacent is original.adjacent
    assert extended.clearance_offset_m==.6
    assert transition_length(extended,(5.,0.,0.),20.)>transition_length(previous,(5.,0.,0.),20.)
    assert extended.original==original.original and extended.ids==original.ids


def test_candidate_bound_is_finite_and_does_not_accept_larger_or_invalid_offsets():
    for value in (-.01,.600001,float('nan'),float('inf')):
        with pytest.raises(ValueError):clearance_pair(pair(),value)


def test_larger_search_domain_requires_explicit_choice_and_keeps_original_reference():
    original=pair()
    result=clearance_pair(original,.8,maximum_offset_m=.8)
    assert result.original is original.original and result.native_adjacent is original.adjacent
    assert result.clearance_offset_m==.8 and result.ids==original.ids
    assert transition_length(result,(5.,0.,0.),20.)>transition_length(clearance_pair(original,.6),(5.,0.,0.),20.)
    for bound in (-.1,1.01,float('inf'),float('nan')):
        with pytest.raises(ValueError):clearance_pair(original,.8,maximum_offset_m=bound)
