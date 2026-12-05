"""Map preparation cannot substitute for fresh passing/return permission."""
from concurrent.futures import Future
from types import SimpleNamespace
import numpy as np
import pytest
from edgenode_dynamic_overtake.trajectory import maneuver,ManeuverInfeasible
from edgenode_dynamic_overtake.completion_space import current_completion_space
from edgenode_dynamic_overtake.planner import DynamicPlanner
from edgenode_planning.lane_geometry import LanePair
from edgenode_planning.vehicle_geometry import sonata_geometry


def scene(length=143.):
    pair=LanePair([(0.,0.,0.),(length,0.,0.)],[(0.,4.6,0.),(length,4.6,0.)],[('native','adjacent')],'left',[length])
    lead=dict(center_xy=(30.,0.),velocity_xy_mps=(3.1,0.),vehicle_length_model_m=4.93,
              vehicle_width_model_m=2.12,motion_sigma_mps=.25,covariance=np.diag([.01,.01,.005,.005]).tolist())
    return pair,lead,sonata_geometry()


def test_slow_warmup_can_prepare_geometry_but_still_has_no_passing_permission():
    pair,lead,body=scene()
    with pytest.raises(ManeuverInfeasible,match='D_RETURN_SPACE_UNPROVEN'):
        maneuver(pair,(5.,0.,0.),0.,20.,lead,body,initial_speed_kmh=2.,entry_speed_kmh=18.,approach_m=6.)
    plan=maneuver(pair,(5.,0.,0.),0.,20.,lead,body,initial_speed_kmh=2.,entry_speed_kmh=18.,approach_m=6.,geometry_only=True)
    assert plan['preparation_kinematic_permission'] is False and not plan['snapshot_kinematic_feasible']
    assert plan['return_end_s']+plan['native_handoff_tail_m']==pytest.approx(pair.length-.5)
    proof=current_completion_space(plan,pair,(5.,0.,0.),lead,body,2.,20.,18.)
    assert not proof['proven'] and proof['no_live_motion_or_return_permission']


def test_latest_complete_speed_and_lead_are_rechecked_against_the_same_fixed_return():
    pair,lead,body=scene();plan=maneuver(pair,(5.,0.,0.),0.,20.,lead,body,initial_speed_kmh=2.,entry_speed_kmh=18.,approach_m=6.,geometry_only=True)
    observed=dict(lead,center_xy=(25.,0.),velocity_xy_mps=(10/3.6,0.),motion_sigma_mps=.1)
    proof=current_completion_space(plan,pair,(5.,0.,0.),observed,body,20.,20.,18.)
    assert proof['proven'] and proof['fixed_return_start_s']==plan['return_start_s']
    assert plan['required_return_gap_m']==proof['required_return_gap_m']==8.
    assert proof['no_live_motion_or_return_permission']
    too_far=dict(observed,center_xy=(80.,0.))
    assert not current_completion_space(plan,pair,(5.,0.,0.),too_far,body,20.,20.,18.)['proven']


def test_geometry_itself_still_needs_entry_hold_return_and_the_full_native_tail():
    pair,lead,body=scene(65.)
    with pytest.raises(ManeuverInfeasible,match='D_GEOMETRY_HOLD_SPACE_UNPROVEN'):
        maneuver(pair,(5.,0.,0.),0.,20.,lead,body,geometry_only=True)


def test_async_geometry_from_the_section_just_left_is_safely_rejected():
    pair,lead,body=scene()
    with pytest.raises(ManeuverInfeasible,
            match='D_CURRENT_NATIVE_SECTION_UNPROVEN') as caught:
        maneuver(pair,(pair.length+1.,0.,0.),0.,20.,lead,body,
            geometry_only=True)
    assert caught.value.context['origin_s']>pair.length
    assert caught.value.context['available_finish_s']==pair.length


def test_current_uncertainty_and_speed_cannot_be_replaced_by_the_prepared_snapshot():
    pair,lead,body=scene();plan=maneuver(pair,(5.,0.,0.),0.,20.,lead,body,geometry_only=True)
    fast=dict(lead,velocity_xy_mps=(20/3.6,0.))
    assert not current_completion_space(plan,pair,(5.,0.,0.),fast,body,20.,20.,18.)['proven']
    missing_tail=dict(plan,native_handoff_tail_m=pair.length)
    assert not current_completion_space(missing_tail,pair,(5.,0.,0.),lead,body,20.,20.,18.)['proven']


@pytest.mark.parametrize('consumed',[False,True])
def test_warmup_preparation_never_admits_and_replaces_only_consumed_or_invalid_geometry(consumed):
    pair,lead,body=scene();future=Future();future.set_result(dict(accepted_geometry=True,
        dynamic=dict(approach_end_s=11.),pair=pair,generation=3,tracker_session='s',lead_id=1))
    calls=[];planner=DynamicPlanner.__new__(DynamicPlanner);planner._proposal_future=future;planner._proposal_generation=3
    planner.dynamic_debug={};planner._refresh_normal_bank=lambda kwargs:None
    planner._prepare_proposal_if_idle=lambda *args:calls.append(planner._proposal_future)
    pose=(9.,0.,0.) if consumed else (5.,0.,0.)
    planner._prepare_during_warmup(None,None,pose,dict(track=dict(id=1)),dict(tracker_session_id='s'),{})
    assert calls==[None if consumed else future]
    assert planner.dynamic_debug['warmup_geometry_grants_no_permission']


def test_phase_f_warmup_retains_pair_but_rebuilds_consumed_owner_path():
    pair,lead,body=scene();proposal=dict(accepted_geometry=True,
        dynamic=dict(approach_end_s=11.),pair=pair,generation=3,
        tracker_session='s',lead_id=1,owner_regenerated_path=True,
        command_ready_owner_path=True,command_ready_compaction=True,
        owner_live_path_key='old',owner_path_corridor_wkb=b'old',
        owner_path_obstacle_certificate_wkb=(b'old',))
    future=Future();future.set_result(proposal)
    calls=[];planner=DynamicPlanner.__new__(DynamicPlanner)
    planner._proposal_future=future;planner._proposal_generation=3
    planner._owner_regeneration_future=None
    planner._owner_regeneration_context=None
    planner.mixed_traffic_normal_enabled=True;planner.dynamic_debug={}
    planner._refresh_normal_bank=lambda kwargs:None
    planner._prepare_proposal_if_idle=lambda *args:calls.append(
        planner._proposal_future)

    planner._prepare_during_warmup(None,None,(9.,0.,0.),
        dict(track=dict(id=1)),dict(tracker_session_id='s'),{})

    assert calls==[future]
    assert proposal['regenerate_from_current_owner'] is True
    assert proposal['owner_regenerated_path'] is False
    assert proposal['command_ready_owner_path'] is False
    assert proposal['command_ready_compaction'] is False
    assert 'owner_path_corridor_wkb' not in proposal
    assert planner.dynamic_debug[
        'warmup_immutable_pair_retained_for_owner_rebuild'] is True
