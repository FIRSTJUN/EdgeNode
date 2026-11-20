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
