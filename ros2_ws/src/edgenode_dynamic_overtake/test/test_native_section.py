from types import SimpleNamespace
import numpy as np
import pytest
from edgenode_planning.lane_geometry import LanePair
from edgenode_planning.vehicle_geometry import sonata_geometry
from edgenode_dynamic_overtake.native_section import (
    first_native_section,with_paired_native_handoff)
from edgenode_dynamic_overtake.native_handoff import with_native_handoff
from edgenode_dynamic_overtake.planner import (
    DynamicPlanner,PHASE_F_PAIRED_NATIVE_HANDOFF_M)
from edgenode_dynamic_overtake.trajectory import maneuver
from edgenode_dynamic_overtake.completion_space import current_completion_space


def scene():
    original=[(float(i),0.,0.)for i in range(261)]
    adjacent=[(float(i),4.6,0.)for i in range(261)]
    pair=LanePair(original,adjacent,[('a','b'),('c','d')],'left',[164.,260.])
    pair.bank_crossings=(('a','b'),('c','d'));pair.bank_lane_id='b'
    network=SimpleNamespace(links={
        'a':{'points':original[:165],'from_node_idx':'n0','to_node_idx':'n1'},
        'b':{'points':adjacent[:165],'from_node_idx':'m0','to_node_idx':'m1'},
        'c':{'points':original[164:],'from_node_idx':'n1','to_node_idx':'n2'},
        'd':{'points':adjacent[164:],'from_node_idx':'m1','to_node_idx':'m2'}},
        neighbor=lambda identifier,side:{
            ('a','left'):'b',('b','right'):'a',
            ('c','left'):'d',('d','right'):'c'}.get((identifier,side)))
    return pair,network,original


def test_goal_ending_pair_reproduction_and_certified_first_section_handoff():
    pair,network,reference=scene()
    with pytest.raises(ValueError,match='ENDPOINT_UNPROVEN'):
        with_native_handoff(pair,reference,12.)
    limited=first_native_section(pair,network)
    extended=with_native_handoff(limited,reference,12.)
    assert limited.length==164. and limited.ids==(('a','b'),)
    assert limited.bank_crossings==(('a','b'),) and limited.bank_lane_id=='b'
    assert extended.native_handoff_reference[-1]==(176.,0.,0.)
    assert extended.native_handoff_evidence['no_lateral_permission_beyond_pair']
    assert pair.length==260. and len(pair.ids)==2 and not hasattr(pair,'native_handoff_reference')


def test_full_body_return_and_tail_stay_inside_first_section_and_exact_successor():
    pair,network,reference=scene();pair=with_native_handoff(first_native_section(pair,network),reference,12.)
    body=sonata_geometry();lead=dict(center_xy=(37.,0.),velocity_xy_mps=(9./3.6,0.),
        vehicle_length_model_m=4.93,vehicle_width_model_m=2.12,motion_sigma_mps=.1,
        covariance=np.diag([.01,.01,.005,.005]).tolist())
    plan=maneuver(pair,(6.,0.,0.),0.,20.,lead,body,initial_speed_kmh=20.,
                  entry_speed_kmh=18.,geometry_only=True)
    assert plan['return_end_s']+body.wheelbase_m+body.front_overhang_m+.5<164.
    assert plan['return_end_s']+plan['native_handoff_tail_m']<=176.
    assert plan['required_return_gap_m']==8.
    assert current_completion_space(plan,pair,(6.,0.,0.),lead,body,20.,20.,18.)['proven']


def test_phase_f_uses_only_a_bounded_exact_paired_successor_prefix():
    pair,network,reference=scene()
    extended=with_paired_native_handoff(pair,network,16.)
    assert extended.ids==(('a','b'),('c','d'))
    assert extended.section_ends==(164.,180.)
    assert extended.length==180.
    assert extended.original[-1]==(180.,0.,0.)
    assert extended.adjacent[-1]==(180.,4.6,0.)
    proof=extended.native_paired_handoff_evidence
    assert proof['original_link_ids']==('a','c')
    assert proof['adjacent_link_ids']==('b','d')
    assert proof['extension_m']==16.
    assert proof['no_permission_beyond_bounded_pair']
    preview=with_native_handoff(extended,reference,16.)
    assert preview.native_handoff_reference[-1]==(196.,0.,0.)
    assert pair.length==260. and not hasattr(
        pair,'native_paired_handoff_evidence')


def test_phase_f_keeps_paired_return_inside_full_normal_handoff_preview():
    pair,network,reference=scene();planner=DynamicPlanner.__new__(DynamicPlanner)
    planner.network=network;planner.mixed_traffic_normal_enabled=True
    planner.native_global_handoff_m=16.

    lateral=planner._native_entry_section(pair)
    normal=with_native_handoff(lateral,reference,
        planner.native_global_handoff_m)

    assert PHASE_F_PAIRED_NATIVE_HANDOFF_M==15.
    assert lateral.length==179.
    assert lateral.native_paired_handoff_evidence['extension_m']==15.
    assert normal.native_handoff_reference[-1]==(195.,0.,0.)
    assert normal.native_handoff_evidence['extension_m']==16.


def test_independent_d_uses_only_proven_bounded_paired_successor():
    pair,network,reference=scene();planner=DynamicPlanner.__new__(DynamicPlanner)
    planner.network=network;planner.mixed_traffic_normal_enabled=False
    planner.independent_warmup_geometry=True
    planner.native_global_handoff_m=12.

    lateral=planner._native_entry_section(pair)
    assert lateral.length==176.
    assert lateral.native_paired_handoff_evidence['extension_m']==12.

    # D keeps its original first-section contract when either reciprocal
    # successor cannot be proved exactly; nearby lanes are never inferred.
    network.neighbor=lambda identifier,side:{
        ('a','left'):'b',('b','right'):'a',
        ('c','left'):'d'}.get((identifier,side))
    fallback=planner._native_entry_section(pair)
    assert fallback.length==164.
    assert not hasattr(fallback,'native_paired_handoff_evidence')


def test_single_section_is_the_identical_existing_pair():
    pair,network,reference=scene();pair.ids=pair.ids[:1]
    assert first_native_section(pair,network)is pair


@pytest.mark.parametrize('case',['missing','original_prefix','adjacent_prefix','section_length'])
def test_no_nearby_snap_or_invented_native_prefix(case):
    pair,network,reference=scene()
    if case=='missing':del network.links['b']
    if case=='original_prefix':network.links['a']['points']=[(x,y+.01,z)for x,y,z in network.links['a']['points']]
    if case=='adjacent_prefix':network.links['b']['points']=[(x,y+.01,z)for x,y,z in network.links['b']['points']]
    if case=='section_length':pair.section_ends[0]=164.01
    with pytest.raises(ValueError,match='D_FIRST_NATIVE_SECTION_UNPROVEN'):
        first_native_section(pair,network)
