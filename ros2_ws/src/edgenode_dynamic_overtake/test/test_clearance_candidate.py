"""A farther lane-internal candidate keeps the same geometric safety gates."""
import pytest
from edgenode_dynamic_overtake.lane_clearance import clearance_pair,parallel_clearance
from edgenode_dynamic_overtake.trajectory import transition_length
from edgenode_dynamic_overtake.trajectory import ManeuverInfeasible
from edgenode_dynamic_overtake.planner import (
    _minimum_hold_transition_reduction)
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


def test_transition_reserves_full_lateral_distance_ratio_for_body_heading():
    original=pair();shifted=clearance_pair(original,.5)
    assert transition_length(shifted,(5.,0.,0.),20.) == pytest.approx(
        transition_length(original,(5.,0.,0.),20.)*4./3.5)


def test_hold_retry_uses_only_the_shortage_and_keeps_two_metre_bound():
    shortage=ManeuverInfeasible('D_GEOMETRY_HOLD_SPACE_UNPROVEN',
        entry_end_s=80.,latest_return_start_s=90.,minimum_hold_m=12.)
    assert _minimum_hold_transition_reduction(shortage)==pytest.approx(1.02)
    excessive=ManeuverInfeasible('D_GEOMETRY_HOLD_SPACE_UNPROVEN',
        entry_end_s=80.,latest_return_start_s=85.,minimum_hold_m=12.)
    assert _minimum_hold_transition_reduction(excessive) is None
    assert _minimum_hold_transition_reduction(ValueError('other')) is None


def test_parallel_reservation_uses_current_age_without_relaxing_threshold_or_bound():
    import numpy as np
    from edgenode_planning.vehicle_geometry import sonata_geometry
    track=dict(center_xy=(35.,0.),velocity_xy_mps=(2.4,0.),
        vehicle_length_model_m=4.93,vehicle_width_model_m=2.12,
        heading_rad=0.,road_motion_conditioned=True,
        covariance=np.diag([.01,.01,.005,.005]).tolist())
    shifted=clearance_pair(pair(),.5)
    fresh=parallel_clearance(shifted,track,sonata_geometry(),.1)
    bound=parallel_clearance(shifted,track,sonata_geometry())
    assert fresh['minimum_gap_m']>bound['minimum_gap_m']
    assert fresh['required_gap_m']==bound['required_gap_m']==.7
    assert fresh['selection_required_gap_m']==bound['selection_required_gap_m']==.85
    assert fresh['repeated_view_evolution_reserve_m']==.35
    assert fresh['preferred_repeatable_offset_m']==.5
    assert fresh['candidate_selection_required_gap_m']==1.2
    assert fresh['live_prediction_repeatability_reserve_m']==.35
    assert fresh['subpreferred_offset_reserve_m']==0.
    assert fresh['selection_ready'] == (
        fresh['minimum_gap_m']>=fresh['candidate_selection_required_gap_m'])
    assert fresh['live_collision_and_tracking_margin_m']==.4
    assert fresh['source_age_s']==.1 and fresh['source_age_bound_s']==.6
    with pytest.raises(ValueError):parallel_clearance(
        shifted,track,sonata_geometry(),.600001)


def test_same_source_two_axis_body_prior_sweeps_current_center_before_credit():
    import numpy as np
    from edgenode_planning.vehicle_geometry import sonata_geometry
    track=dict(id=7,center_xy=(35.,0.),velocity_xy_mps=(2.4,0.),
        vehicle_length_model_m=4.93,vehicle_width_model_m=2.12,
        heading_rad=0.,road_motion_conditioned=True,
        covariance=np.diag([.01,.01,.005,.005]).tolist())
    shifted=clearance_pair(pair(),.5)
    ordinary=parallel_clearance(shifted,track,sonata_geometry(),.1)
    proof=dict(basis='SAME_SOURCE_FULLY_OBSERVED_BODY_PRIOR_V1',
        source_ns=123,track_id=7,center_xy=[35.,.08],heading_rad=0.,
        all_current_raw_support_contained=True,observed_position_axes=2,
        length_m=4.93,width_m=2.12,prior_expansion_m=0.)
    observed=parallel_clearance(shifted,track,sonata_geometry(),.1,
        source_body_priors=(proof,),source_stamp_ns=123)
    assert observed['minimum_gap_m']<ordinary['minimum_gap_m']
    assert observed['required_gap_m']==.7
    assert observed['candidate_selection_required_gap_m']==pytest.approx(1.05)
    assert observed['selection_ready']
    assert observed['live_prediction_repeatability_reserve_m']==.2
    assert observed['repeated_view_evolution_reserve_m']==.35
    assert observed['source_body_prior_repeatability_credit_m']==pytest.approx(.15)
    assert observed['source_body_prior_repeatability_ready']
    assert observed['source_body_prior_filter_center_swept']


def test_stale_or_incomplete_body_prior_never_changes_repeatability_reserve():
    import numpy as np
    from edgenode_planning.vehicle_geometry import sonata_geometry
    track=dict(id=7,center_xy=(35.,0.),velocity_xy_mps=(2.4,0.),
        vehicle_length_model_m=4.93,vehicle_width_model_m=2.12,
        heading_rad=0.,road_motion_conditioned=True,
        covariance=np.diag([.01,.01,.005,.005]).tolist())
    proof=dict(basis='SAME_SOURCE_FULLY_OBSERVED_BODY_PRIOR_V1',
        source_ns=122,track_id=7,center_xy=[35.,.08],heading_rad=0.,
        all_current_raw_support_contained=True,observed_position_axes=2,
        length_m=4.93,width_m=2.12,prior_expansion_m=0.)
    result=parallel_clearance(clearance_pair(pair(),.5),track,
        sonata_geometry(),.1,source_body_priors=(proof,),
        source_stamp_ns=123)
    assert result['candidate_selection_required_gap_m']==1.2
    assert result['live_prediction_repeatability_reserve_m']==.35
    assert not result['source_body_prior_repeatability_ready']


def test_sub_half_metre_candidate_compensates_missing_offset_with_extra_gap():
    import numpy as np
    from edgenode_planning.vehicle_geometry import sonata_geometry
    track=dict(center_xy=(35.,.1),velocity_xy_mps=(2.4,0.),
        vehicle_length_model_m=4.93,vehicle_width_model_m=2.12,
        heading_rad=0.,road_motion_conditioned=True,
        covariance=np.diag([.01,.01,.005,.005]).tolist())
    narrow=parallel_clearance(clearance_pair(pair(),.35),track,
        sonata_geometry(),.1)
    assert narrow['proven']
    assert not narrow['selection_ready']
    assert narrow['offset_m']==.35
    assert narrow['candidate_selection_required_gap_m']==pytest.approx(1.35)
    assert narrow['live_prediction_repeatability_reserve_m']==pytest.approx(.35)
    assert narrow['subpreferred_offset_reserve_m']==pytest.approx(.15)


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
