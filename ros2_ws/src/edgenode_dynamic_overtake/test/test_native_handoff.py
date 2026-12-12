"""The complete preview survives; lateral permission stops at the original pair."""
import numpy as np
import pytest
from edgenode_dynamic_overtake.native_handoff import with_native_handoff
from edgenode_dynamic_overtake.trajectory import maneuver,ManeuverInfeasible
from edgenode_dynamic_overtake.completion_space import current_completion_space
from edgenode_planning.lane_geometry import LanePair,arc
from edgenode_planning.vehicle_geometry import sonata_geometry


def scene():
    original=[(float(i),0.,0.) for i in range(144)]
    pair=LanePair(original,[(float(i),4.6,0.) for i in range(144)],[('a','b')],'left',[143.])
    reference=original+[(float(i),0.,0.) for i in range(144,181)]
    lead=dict(center_xy=(37.,0.),velocity_xy_mps=(10/3.6,0.),vehicle_length_model_m=4.93,
              vehicle_width_model_m=2.12,motion_sigma_mps=.1,covariance=np.diag([.01,.01,.005,.005]).tolist())
    return pair,reference,lead


def test_exact_successor_support_does_not_extend_or_mutate_lateral_permission():
    pair,reference,lead=scene();extended=with_native_handoff(pair,reference,8.)
    assert extended.original is pair.original and extended.adjacent is pair.adjacent
    assert extended.length==pair.length==143. and extended.ids==pair.ids
    assert arc(extended.native_handoff_reference)[-1]==pytest.approx(151.)
    assert not hasattr(pair,'native_handoff_reference')
    assert extended.native_handoff_evidence['no_lateral_permission_beyond_pair']


def test_return_fits_pair_and_full_native_preview_can_follow_the_exact_global_route():
    pair,reference,lead=scene();body=sonata_geometry();args=((5.,0.,0.),0.,20.,lead,body)
    with pytest.raises(ManeuverInfeasible,match='D_RETURN_SPACE_UNPROVEN'):
        maneuver(pair,*args,initial_speed_kmh=20.,entry_speed_kmh=18.,approach_m=6.)
    extended=with_native_handoff(pair,reference,8.)
    plan=maneuver(extended,*args,initial_speed_kmh=20.,entry_speed_kmh=18.,approach_m=6.)
    assert plan['return_end_s']<pair.length
    assert plan['return_end_s']+plan['native_handoff_tail_m']>pair.length
    assert plan['native_handoff_tail_m']>=20/3.6*(2.)+3.
    assert plan['required_return_gap_m']==8.
    assert plan['points'][-1][0]<=151. and plan['points'][-1][1]==0.


def test_map_only_preparation_still_needs_current_speed_space_and_live_return_permission():
    pair,reference,lead=scene();pair=with_native_handoff(pair,reference,8.);body=sonata_geometry()
    plan=maneuver(pair,(5.,0.,0.),0.,20.,lead,body,initial_speed_kmh=2.,entry_speed_kmh=18.,approach_m=6.,geometry_only=True)
    assert plan['preparation_kinematic_permission'] is False
    assert plan['return_end_s']<pair.length
    assert plan['return_end_s']+plan['native_handoff_tail_m']==pytest.approx(150.5)
    proof=current_completion_space(plan,pair,(5.,0.,0.),lead,body,20.,20.,18.)
    assert proof['proven'] and proof['no_live_motion_or_return_permission']
    beyond=dict(plan,return_end_s=pair.length+.01)
    assert not current_completion_space(beyond,pair,(5.,0.,0.),lead,body,20.,20.,18.)['proven']


@pytest.mark.parametrize('case',['missing','ambiguous','no_successor'])
def test_unproved_endpoint_or_direction_never_gets_a_nearby_snap(case):
    pair,reference,lead=scene()
    if case=='missing':reference=[(x,y+.01,z) for x,y,z in reference]
    if case=='ambiguous':reference=reference+[pair.original[-1],(182.,0.,0.)]
    if case=='no_successor':reference=pair.original
    with pytest.raises(ValueError,match='UNPROVEN'):with_native_handoff(pair,reference,8.)


@pytest.mark.parametrize('distance',[0.,-1.,16.001,float('nan'),float('inf')])
def test_extension_search_remains_finite_and_explicit(distance):
    pair,reference,lead=scene()
    with pytest.raises(ValueError):with_native_handoff(pair,reference,distance)


def test_larger_normal_preview_still_finishes_return_with_the_whole_front_body_inside_pair():
    pair,reference,lead=scene();body=sonata_geometry();pair=with_native_handoff(pair,reference,12.)
    plan=maneuver(pair,(5.,0.,0.),0.,20.,lead,body,geometry_only=True)
    assert arc(pair.native_handoff_reference)[-1]==pytest.approx(155.)
    assert plan['return_end_s']+body.wheelbase_m+body.front_overhang_m+.5<pair.length
    assert plan['native_paired_return_limit_s']<pair.length
    assert plan['return_end_s']+plan['native_handoff_tail_m']<=155.
    bad=dict(plan,return_end_s=plan['native_paired_return_limit_s']+.01)
    assert not current_completion_space(bad,pair,(5.,0.,0.),lead,body,20.,20.,18.)['proven']


def test_phase_f_longer_native_preview_still_never_extends_lateral_permission():
    pair,reference,lead=scene();extended=with_native_handoff(pair,reference,16.)
    assert extended.original is pair.original
    assert extended.adjacent is pair.adjacent
    assert extended.length==pair.length
    assert extended.native_handoff_evidence['no_lateral_permission_beyond_pair']
    assert extended.native_handoff_evidence['extension_m']==pytest.approx(16.)
    assert arc(extended.native_handoff_reference)[-1]==pytest.approx(159.)
