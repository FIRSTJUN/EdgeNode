"""Prepared map geometry cannot cache transient traffic clearance permission."""
from concurrent.futures import Future
from types import SimpleNamespace
import math
import time
import numpy as np
import pytest
from edgenode_dynamic_overtake.planner import (DynamicPlanner,
    phase_f_longitudinal_staging_gap,phase_f_staging_follow_speed_kmh,
    phase_f_preparation_reservation_speed_kmh,
    phase_f_prepared_link_continuation)
from edgenode_dynamic_overtake.preparation import prepare
from edgenode_dynamic_overtake.lane_clearance import parallel_clearance
from edgenode_planning.lane_geometry import LanePair
from edgenode_planning.vehicle_geometry import sonata_geometry


def scene():
    path=[(0.,0.,0.),(200.,0.,0.)]
    pair=LanePair(path,[(0.,4.6,0.),(200.,4.6,0.)],[('native','adjacent')],'left',[200.])
    track=dict(id=1,center_xy=(35.,0.),velocity_xy_mps=(2.4,0.),vehicle_length_model_m=4.93,
               vehicle_width_model_m=2.12,heading_rad=0.,road_motion_conditioned=True,
               covariance=np.diag([.01,.01,.005,.005]).tolist(),
               motion_sigma_mps=.1)
    return path,pair,track


def test_phase_f_prepared_link_continuation_is_forward_and_pair_bounded():
    pair=SimpleNamespace(ids=[('a','left-a'),('b','left-b'),
        ('c','left-c')])
    assert phase_f_prepared_link_continuation(pair,'a','b',True)
    assert phase_f_prepared_link_continuation(pair,'a','c',True)
    assert not phase_f_prepared_link_continuation(pair,'b','a',True)
    assert not phase_f_prepared_link_continuation(pair,'a','outside',True)
    assert not phase_f_prepared_link_continuation(pair,'a','b',False)


def test_independent_d_adopts_exact_forward_paired_link_before_rebuild():
    p,proposal,path,track,value,kwargs=owner()
    proposal['pair'].ids=[('old','left-old'),('new','left-new')]
    proposal['current_link']='old';kwargs['current_link_id']='new'
    p.independent_warmup_geometry=True
    p.mixed_traffic_normal_enabled=False
    regenerated=[]
    def rebuild(*args):
        regenerated.append(args)
        return dict(proposal['dynamic'],approach_end_s=0.),object()
    p._regenerate_phase_f_owner_plan=rebuild

    assert not p._admit_proposal(
        proposal,path,(),(5.,0.,0.),dict(track=track),value,kwargs)
    assert len(regenerated)==1
    assert proposal['owner_regenerated_path'] is True
    proof=p.dynamic_debug['prepared_link_forward_continuation']
    assert proof['prepared_link']=='old' and proof['current_link']=='new'
    assert proof['current_pose_regeneration_required'] is True


def owner():
    path,pair,track=scene();p=DynamicPlanner.__new__(DynamicPlanner)
    p.body=sonata_geometry();p.dynamic=None;p.state='NORMAL';p.dynamic_debug={};p._proposal_generation=3
    p.config=SimpleNamespace(tracking_limit_m=.15)
    p._rear_proof=lambda *args:dict(proven=False)
    proposal=dict(executable=False,accepted_geometry=True,parallel_clearance_deferred_to_owner=True,
                  generation=3,current_link='native',tracker_session='s',lead_id=1,
                  dynamic=dict(points=path,approach_end_s=13.),pair=pair)
    value=dict(tracker_session_id='s',source_stamp_ns=time.time_ns());kwargs=dict(current_link_id='native',speed_kmh=18.)
    return p,proposal,path,track,value,kwargs


def test_phase_f_executable_path_is_regenerated_from_current_owner_pose():
    p,proposal,path,track,value,kwargs=owner()
    p.config.avoid_speed_kmh=20.0
    p.dynamic_avoid_speed_kmh=30.0
    p.entry_speed_kmh=30.0
    p.entry_command_speed_kmh=30.0
    p._rollout_distance=lambda _speed:25.0
    proposal['prepared_source_ns']=value['source_stamp_ns']-200_000_000
    kwargs.update(actual_curvature=0.0,speed_kmh=60.0)
    pose=(20.0,0.0,0.0)
    track=dict(track,center_xy=(80.0,0.0))

    dynamic,selected=p._regenerate_phase_f_owner_plan(
        proposal,pose,dict(track=track),value,kwargs)

    assert dynamic['approach_m']==pytest.approx(17.5)
    assert dynamic['approach_end_s']==pytest.approx(37.5)
    assert dynamic['approach_end_s']!=proposal['dynamic']['approach_end_s']
    assert selected.points is dynamic['points']
    assert dynamic['lead_id']==1
    proof=p.dynamic_debug['owner_regenerated_geometry']
    assert proof['prepared_horizon_m']==pytest.approx(30.)
    assert proof['measured_source_travel_reserve_m']==pytest.approx(10.)
    assert proof['entry_source_travel_reserve_m']==pytest.approx(5.)
    assert proof['prevalidation_travel_reserve_m']==0.
    assert proof['worker_path_grants_no_permission'] is True
    assert proof['all_owner_safety_proofs_pending'] is True


def test_phase_f_low_speed_owner_path_reserves_prevalidation_turns():
    p,proposal,path,track,value,kwargs=owner()
    p.config.avoid_speed_kmh=20.0
    p.dynamic_avoid_speed_kmh=30.0
    p.entry_speed_kmh=30.0
    p.entry_command_speed_kmh=30.0
    p.speed_recovery_acceleration_mps2=2.0
    p._rollout_distance=lambda _speed:25.0
    proposal['prepared_source_ns']=value['source_stamp_ns']-200_000_000
    kwargs.update(actual_curvature=0.0,speed_kmh=10.0)
    track=dict(track,center_xy=(70.0,0.0))

    dynamic,_=p._regenerate_phase_f_owner_plan(
        proposal,(20.0,0.0,0.0),dict(track=track),value,kwargs)

    proof=p.dynamic_debug['owner_regenerated_geometry']
    assert proof['prevalidation_travel_reserve_m']==pytest.approx(
        30./3.6*.2)
    assert dynamic['approach_m']>=sum(proof[key] for key in (
        'acceleration_distance_m','measured_source_travel_reserve_m',
        'entry_source_travel_reserve_m',
        'prevalidation_travel_reserve_m','terminal_reserve_m'))
    assert proof['worker_path_grants_no_permission'] is True


def test_phase_f_command_ready_path_keeps_active_reserve_without_old_ramp():
    p,proposal,path,track,value,kwargs=owner()
    p.config.avoid_speed_kmh=20.0
    p.dynamic_avoid_speed_kmh=30.0
    p.entry_speed_kmh=30.0
    p.entry_command_speed_kmh=30.0
    p.active_source_reserve_s=.4
    p._rollout_distance=lambda _speed:25.0
    proposal.update(prepared_source_ns=value['source_stamp_ns']-200_000_000,
        command_ready_compaction=True)
    kwargs.update(actual_curvature=0.0,speed_kmh=30.0)
    pose=(20.0,0.0,0.0)
    track=dict(track,center_xy=(80.0,0.0))

    dynamic,_=p._regenerate_phase_f_owner_plan(
        proposal,pose,dict(track=track),value,kwargs)

    assert dynamic['approach_m']==pytest.approx(12.5)
    assert dynamic['command_ready_owner_path'] is True
    proof=p.dynamic_debug['owner_regenerated_geometry']
    assert proof['command_ready_compaction'] is True
    assert proof['active_source_reserve_s']==pytest.approx(.4)
    assert proof['approach_m']>=30./3.6*1.2+2.5
    assert proof['command_source_retry_reserve_s']==pytest.approx(.6)


def test_phase_f_command_ready_path_does_not_freeze_stale_acceleration_ramp():
    p,proposal,path,track,value,kwargs=owner()
    p.config.avoid_speed_kmh=20.0
    p.dynamic_avoid_speed_kmh=30.0
    p.entry_speed_kmh=30.0
    p.entry_command_speed_kmh=30.0
    p.active_source_reserve_s=.4
    p.speed_recovery_acceleration_mps2=2.0
    p._rollout_distance=lambda _speed:25.0
    proposal.update(prepared_source_ns=value['source_stamp_ns']-200_000_000,
        command_ready_compaction=True)
    kwargs.update(actual_curvature=0.0,speed_kmh=28.5)
    track=dict(track,center_xy=(80.0,0.0))

    dynamic,_=p._regenerate_phase_f_owner_plan(
        proposal,(20.0,0.0,0.0),dict(track=track),value,kwargs)

    assert dynamic['approach_m']==pytest.approx(12.5)
    proof=p.dynamic_debug['owner_regenerated_geometry']
    assert proof['acceleration_distance_m']>0.
    assert proof['approach_m']>=30./3.6*1.2+2.5


def test_owner_regeneration_is_frozen_across_rear_source_only_retries():
    p,proposal,path,track,value,kwargs=owner()
    frozen=dict(proposal['dynamic'],approach_end_s=0.)
    selected=object();calls=[]
    def regenerate(*args):
        calls.append(args)
        return frozen,selected
    p._regenerate_phase_f_owner_plan=regenerate
    proposal['regenerate_from_current_owner']=True

    assert not p._admit_proposal(
        proposal,path,(),(5.,0.,0.),dict(track=track),value,kwargs)
    assert len(calls)==1
    assert proposal['dynamic'] is frozen
    assert proposal['selected'] is selected
    assert proposal['regenerate_from_current_owner'] is False
    assert proposal['owner_regenerated_path'] is True

    p.dynamic_debug={}
    p._regenerate_phase_f_owner_plan=lambda *args:pytest.fail(
        'a source-only rear retry must reuse the frozen owner trajectory')
    assert not p._admit_proposal(
        proposal,path,(),(5.,0.,0.),dict(track=track),value,kwargs)
    assert p.dynamic_debug['proposal_rejected']=='D_PREPARED_APPROACH_CONSUMED'


def test_owner_path_becomes_command_ready_without_replacing_live_path():
    p,proposal,path,track,value,kwargs=owner()
    p.speed_recovery_acceleration_mps2=2.
    p.active_source_reserve_s=.4
    proposal.update(owner_regenerated_path=True,
        command_ready_owner_path=False,selected=object())

    assert not p._retain_command_ready_owner_continuation(
        proposal,proposal['dynamic'],8.,28.5,30.)
    assert proposal['command_ready_owner_path'] is False
    assert not p._retain_command_ready_owner_continuation(
        proposal,proposal['dynamic'],15.,28.5,30.)
    assert proposal['command_ready_owner_path'] is False
    assert p._retain_command_ready_owner_continuation(
        proposal,proposal['dynamic'],14.,28.5,30.)
    assert proposal['command_ready_owner_path'] is True
    assert proposal['dynamic']['command_ready_owner_path'] is True
    assert proposal.get('command_ready_compaction') is not True
    assert p.dynamic is None and p.state=='NORMAL'
    proof=p.dynamic_debug['command_ready_owner_continuation']
    assert proof['remaining_approach_m']==14.
    assert proof['required_approach_m']<14.
    assert proof['compact_command_ready_approach_m']==12.5
    assert proof['maximum_extra_prefix_m']==2.
    assert proof['rear_proof_grid_step_m']==2.
    assert proof['active_source_reserve_s']==.4
    assert proof['command_source_retry_reserve_s']==.6
    assert not proof['motion_permission'] and not proof['entry_permission']
    assert proof['current_source_revalidation_required'] is True


def test_owner_path_compacts_only_once_after_measured_entry_command():
    p,proposal,path,track,value,kwargs=owner()
    p.config.avoid_speed_kmh=20.0
    p.dynamic_avoid_speed_kmh=30.0
    p.entry_speed_kmh=30.0
    p.entry_command_speed_kmh=30.0
    p.mixed_traffic_normal_enabled=True
    proposal.update(owner_regenerated_path=True,
        command_ready_owner_path=False,selected=object())
    compact=dict(proposal['dynamic'],approach_end_s=0.,
        command_ready_owner_path=True)
    selected=object();calls=[]
    p._phase_f_owner_plan=lambda *args:(calls.append(args) or
        (compact,selected))
    kwargs['speed_kmh']=28.5

    assert not p._admit_proposal(
        proposal,path,(),(5.,0.,0.),dict(track=track),value,kwargs)
    assert len(calls)==1
    assert proposal['dynamic'] is compact
    assert proposal['selected'] is selected
    assert proposal['command_ready_compaction'] is True
    assert proposal['command_ready_owner_path'] is True

    p.dynamic_debug={}
    p._phase_f_owner_plan=lambda *args:pytest.fail(
        'a command-ready path must stay frozen across source retries')
    assert not p._admit_proposal(
        proposal,path,(),(5.,0.,0.),dict(track=track),value,kwargs)
    assert p.dynamic_debug['proposal_rejected']==\
        'D_PREPARED_APPROACH_CONSUMED'


def test_owner_regeneration_runs_off_owner_and_collects_without_source_renewal():
    p,proposal,path,track,value,kwargs=owner()
    future=Future();submissions=[]
    p._geometry_executor=SimpleNamespace(
        submit=lambda *args,**kw:submissions.append((args,kw)) or future)
    p._owner_regeneration_future=None
    p._owner_regeneration_context=None
    kwargs.update(actual_curvature=0.,speed_kmh=30.)
    pose=(5.,0.,0.)

    assert p._phase_f_owner_plan(
        proposal,pose,dict(track=track),value,kwargs) is None
    assert len(submissions)==1
    assert p.dynamic_debug['proposal_rejected']==\
        'D_OWNER_REGENERATION_PENDING'
    selected=object();dynamic=dict(points=path,approach_end_s=30.)
    future.set_result(((dynamic,selected),dict(
        owner_regenerated_geometry={'approach_m':30.})))
    value=dict(value,source_stamp_ns=value['source_stamp_ns']+100_000_000)
    assert p._phase_f_owner_plan(
        proposal,pose,dict(track=track),value,kwargs)==(dynamic,selected)
    assert len(submissions)==1
    assert p._owner_regeneration_future is None
    proof=p.dynamic_debug['owner_regeneration_collected']
    assert proof['source_clocks_renewed'] is False
    assert proof['motion_permission'] is False


def test_parallel_selection_reserve_warms_owner_path_without_permission(
        monkeypatch):
    p,proposal,path,track,value,kwargs=owner()
    p.config.avoid_speed_kmh=20.
    p.mixed_traffic_normal_enabled=True
    p.dynamic_avoid_speed_kmh=30.
    future=Future();submissions=[]
    p._geometry_executor=SimpleNamespace(
        submit=lambda *args,**options:
            submissions.append((args,options)) or future)
    p._owner_regeneration_future=None
    p._owner_regeneration_context=None
    proposal.update(regenerate_from_current_owner=True,
        prepared_source_ns=value['source_stamp_ns']-100_000_000)
    kwargs.update(actual_curvature=0.)
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.parallel_clearance',
        lambda *args,**options:dict(proven=True,selection_ready=False,
            minimum_gap_m=1.1,required_gap_m=.7,
            selection_required_gap_m=.85,
            candidate_selection_required_gap_m=1.2,
            source_age_bound_s=.6,prediction_s=2.))

    assert not p._admit_proposal(
        proposal,path,(),(5.,0.,0.),dict(track=track),value,kwargs)
    assert len(submissions)==1
    assert p._owner_regeneration_future is future
    assert proposal['regenerate_from_current_owner'] is True
    assert proposal.get('owner_regenerated_path') is not True
    assert p.dynamic is None and p.state=='NORMAL'
    assert p.dynamic_debug['proposal_rejected']==\
        'D_CURRENT_PARALLEL_SELECTION_RESERVE_UNPROVEN'
    proof=p.dynamic_debug['owner_regeneration_warmed_during_parallel_reserve']
    assert proof['pending'] and not proof['motion_permission']
    assert not proof['entry_permission']


def test_phase_f_native_staging_reserves_acceleration_closure_without_stop_go():
    short=phase_f_longitudinal_staging_gap(
        10.,5./3.6,.1,5.,30.,2.,25.)
    assert not short['proven']
    assert short['required_gap_m']>25.
    assert 0.<phase_f_staging_follow_speed_kmh(
        short['current_gap_m'],5.,short['required_gap_m'])<5.

    ready=phase_f_longitudinal_staging_gap(
        40.,5./3.6,.1,5.,30.,2.,25.)
    assert ready['proven']
    assert phase_f_staging_follow_speed_kmh(
        ready['current_gap_m'],5.,ready['required_gap_m'])==pytest.approx(5.)
    reserved=phase_f_preparation_reservation_speed_kmh(
        ready['current_gap_m'],5.,ready['required_gap_m'],30.)
    assert 5.<reserved<30.


def test_phase_f_parallel_selection_requires_repeatable_internal_offset_only():
    p=DynamicPlanner.__new__(DynamicPlanner)
    p.mixed_traffic_normal_enabled=True
    p.dynamic_avoid_speed_kmh=30.
    p.config=SimpleNamespace(avoid_speed_kmh=20.)
    marginal=dict(selection_ready=True,minimum_gap_m=1.3,
        candidate_selection_required_gap_m=1.2,
        lane_internal_offset_applied=True,offset_m=.9)

    assert not p._parallel_selection_ready(marginal)
    assert marginal['phase_f_minimum_parallel_offset_m']==pytest.approx(.95)
    assert marginal['phase_f_maximum_parallel_offset_m']==pytest.approx(.95)
    assert marginal['original_selection_ready_unchanged'] is True

    repeatable=dict(selection_ready=True,minimum_gap_m=1.3,
        candidate_selection_required_gap_m=1.2,
        lane_internal_offset_applied=True,offset_m=.95)
    assert p._parallel_selection_ready(repeatable)
    assert repeatable['phase_f_selection_ready'] is True

    native_marginal=dict(selection_ready=True,minimum_gap_m=1.1,
        selection_required_gap_m=.85,
        repeated_view_evolution_reserve_m=.35,
        lane_internal_offset_applied=False,offset_m=0.)
    assert not p._parallel_selection_ready(native_marginal)
    assert native_marginal[
        'phase_f_native_candidate_selection_required_gap_m']==pytest.approx(1.2)
    native_wide=dict(native_marginal,minimum_gap_m=1.21)
    assert p._parallel_selection_ready(native_wide)

    too_wide=dict(repeatable,offset_m=1.0)
    assert not p._parallel_selection_ready(too_wide)

    p.mixed_traffic_normal_enabled=False
    original=dict(proven=True,selection_ready=True,minimum_gap_m=1.2,
        candidate_selection_required_gap_m=1.2,
        selection_required_gap_m=.85,
        lane_internal_offset_applied=True,offset_m=.5)
    assert p._parallel_selection_ready(original)
    assert 'phase_f_minimum_parallel_offset_m' not in original

    completed_d=dict(proven=True,selection_ready=False,
        minimum_gap_m=.90,required_gap_m=.7,
        selection_required_gap_m=.85,
        candidate_selection_required_gap_m=1.2,
        lane_internal_offset_applied=True,offset_m=.5)
    assert not p._parallel_selection_ready(completed_d)
    completed_d['minimum_gap_m']=.84
    assert not p._parallel_selection_ready(completed_d)


def test_owner_rejects_current_unsafe_covariance_even_when_prepared_geometry_was_accepted():
    p,proposal,path,track,value,kwargs=owner()
    track['covariance']=np.diag([.01,4.,.005,4.]).tolist()
    assert not p._admit_proposal(proposal,path,(),(5.,0.,0.),dict(track=track),value,kwargs)
    proof=p.dynamic_debug['current_parallel_reservation']
    assert not proof['proven'] and proof['required_gap_m']==.7
    assert proof['source_age_bound_s']==.6 and proof['prediction_s']==2.
    assert proof['live_collision_and_tracking_margin_m']==.4
    assert p.dynamic_debug['proposal_rejected']=='D_CURRENT_PARALLEL_CLEARANCE_UNPROVEN'
    assert p.dynamic is None and p.state=='NORMAL'


def test_current_parallel_pass_is_never_rear_or_motion_permission():
    p,proposal,path,track,value,kwargs=owner()
    assert parallel_clearance(proposal['pair'],track,p.body)['proven']
    assert not p._admit_proposal(proposal,path,(),(5.,0.,0.),dict(track=track),value,kwargs)
    assert p.dynamic_debug['current_parallel_reservation']['proven']
    assert not p.dynamic_debug['latest_rear']['proven']
    assert p.dynamic is None and p.state=='NORMAL'


def test_f_entry_speed_completion_cannot_skip_acceleration_distance(monkeypatch):
    p, proposal, path, track, value, kwargs = owner()
    p.independent_warmup_geometry = True
    p.mixed_traffic_normal_enabled = True
    p._dynamic_speed = lambda: 30.0
    p._entry_speed = lambda: 30.0
    p._rear_proof = lambda *args: dict(proven=True)
    kwargs['speed_kmh'] = 5.0
    observed = []

    def completion(plan, pair, pose, lead, body, current, cruise, entry):
        observed.append(current)
        return dict(
            proven=current >= 30.0,
            reason=('D_CURRENT_COMPLETION_SPACE_PROVEN'
                    if current >= 30.0 else
                    'D_FRESH_PASSING_SPACE_UNPROVEN'))

    monkeypatch.setattr(
        'edgenode_dynamic_overtake.completion_space.current_completion_space',
        completion)

    assert not p._admit_proposal(
        proposal, path, (), (5., 0., 0.), dict(track=track), value, kwargs)
    assert observed == [5.0, 30.0]
    assert p.dynamic_debug['proposal_rejected'] == \
        'D_FRESH_PASSING_SPACE_UNPROVEN'
    assert p.dynamic_debug[
        'command_speed_completion_grants_no_recovery'] is True
    assert 'proposal_kinematic_recovery' not in p.dynamic_debug
    assert 'latest_rear' not in p.dynamic_debug
    assert getattr(p,'_phase_f_longitudinal_recovery',None) is None


def test_f_command_speed_recovery_is_native_only_until_fresh_entry_rear(
        monkeypatch):
    p, proposal, path, track, value, kwargs = owner()
    proposal['prepared_path_owner_adoptable']=True
    p.independent_warmup_geometry = True
    p.mixed_traffic_normal_enabled = True
    p.speed_recovery_acceleration_mps2 = 2.0
    p._dynamic_speed = lambda: 30.0
    p._entry_speed = lambda: 30.0
    p.entry_command_speed_kmh = 20.0
    proposal['dynamic']['approach_end_s'] = 30.0
    proposal['dynamic']['entry_end_s'] = 50.0
    kwargs['speed_kmh'] = 5.0
    completion_calls = []

    def completion(plan, pair, pose, lead, body, current, cruise, entry):
        completion_calls.append((current, cruise, entry))
        return dict(
            proven=current >= 20.0,
            reason=('D_CURRENT_COMPLETION_SPACE_PROVEN'
                    if current >= 20.0 else
                    'D_FRESH_PASSING_SPACE_UNPROVEN'))

    monkeypatch.setattr(
        'edgenode_dynamic_overtake.completion_space.current_completion_space',
        completion)
    rear_observed = []
    p._rear_proof = lambda *args: (
        rear_observed.append(args[3]) or dict(
            proven=True, reason='TEST_RECOVERY_REAR_WINDOW_PROVEN'))

    assert not p._admit_proposal(
        proposal, path, (), (5., 0., 0.),
        dict(track=track,gap_m=40.,forward_speed_mps=2.4),value,kwargs)
    assert completion_calls == [(5.0, 30.0, 20.0),
                                (20.0, 30.0, 20.0)]
    assert rear_observed == []
    assert not p.dynamic_debug['phase_f_recovery_rear_window'][
        'lateral_permission']
    assert p.dynamic_debug['phase_f_recovery_rear_window'][
        'physical_rear_sweep_deferred_to_final_entry'] is True
    distance = p.dynamic_debug['prepared_approach_recovery_distance']
    assert distance['remaining_m'] >= distance['required_m']
    recovery = p.dynamic_debug['proposal_kinematic_recovery']
    assert recovery['basis'] == \
        'PHYSICAL_APPROACH_PLUS_COMMAND_COMPLETION_NATIVE_ONLY'
    assert recovery['speed_cap_kmh'] == 20.0
    assert recovery['command_speed_completion_proven'] is True
    assert recovery['physical_acceleration_distance_proven'] is True
    assert recovery['rear_permission_deferred_to_entry'] is True
    assert not recovery['lateral_permission'] and not recovery['entry_permission']
    assert p.dynamic_debug['proposal_rejected'] == \
        'D_FRESH_PASSING_SPACE_UNPROVEN'
    assert p.dynamic is None and p.state == 'NORMAL'


def test_f_rebuilds_geometry_when_entry_speed_recovery_distance_is_missing(
        monkeypatch):
    p, proposal, path, track, value, kwargs = owner()
    p.independent_warmup_geometry = True
    p.mixed_traffic_normal_enabled = True
    p.speed_recovery_acceleration_mps2 = 2.0
    p._entry_speed = lambda: 30.0
    p._phase_f_longitudinal_recovery = dict(ready=True)
    kwargs['speed_kmh'] = 5.0
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.completion_space.current_completion_space',
        lambda *args, **kwargs: pytest.fail(
            'insufficient approach must rebuild before live admission'))

    assert not p._admit_proposal(
        proposal, path, (), (5., 0., 0.), dict(track=track), value, kwargs)
    distance = p.dynamic_debug['prepared_approach_recovery_distance']
    assert distance['remaining_m'] == pytest.approx(8.0)
    assert distance['validation_window_s'] == .6
    assert distance['validation_travel_reserve_m'] == pytest.approx(5./3.6*.6)
    assert distance['required_m'] > distance['remaining_m']
    assert p.dynamic_debug['proposal_rejected'] == \
        'D_PREPARED_APPROACH_RECOVERY_DISTANCE_UNPROVEN'
    assert p._phase_f_longitudinal_recovery is None


def test_command_ready_collection_keeps_point_four_second_active_reserve(
        monkeypatch):
    p, proposal, path, track, value, kwargs = owner()
    p.independent_warmup_geometry = True
    p.mixed_traffic_normal_enabled = True
    p.active_source_reserve_s = .4
    p.speed_recovery_acceleration_mps2 = 2.0
    p._dynamic_speed = lambda: 30.0
    p._entry_speed = lambda: 30.0
    p.entry_command_speed_kmh = 30.0
    proposal['command_ready_owner_path'] = True
    proposal['dynamic']['approach_end_s'] = 13.0
    kwargs['speed_kmh'] = 29.0
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.completion_space.current_completion_space',
        lambda *args, **kwargs: dict(
            proven=False, reason='D_FRESH_PASSING_SPACE_UNPROVEN'))

    assert not p._admit_proposal(
        proposal, path, (), (5., 0., 0.), dict(track=track), value, kwargs)
    distance = p.dynamic_debug['prepared_approach_recovery_distance']
    assert distance['validation_window_s'] == .4
    assert distance['command_ready_active_reserve'] is True
    assert distance['remaining_m'] >= distance['required_m']


def test_f_measured_completion_allows_only_native_recovery_before_rear(monkeypatch):
    p, proposal, path, track, value, kwargs = owner()
    p.mixed_traffic_normal_enabled = True
    p.independent_warmup_geometry = True
    p._dynamic_speed = lambda: 30.0
    p.maximum_rear_traffic_speed_kmh = 60.0
    p._entry_speed = lambda: 30.0
    p.entry_command_speed_kmh = 20.0
    p.speed_recovery_acceleration_mps2 = 2.0
    proposal['dynamic']['approach_end_s'] = 30.0
    proposal['dynamic']['entry_end_s'] = 50.0
    kwargs['speed_kmh'] = 5.0
    observed = []
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.completion_space.current_completion_space',
        lambda *args, **kwargs: dict(
            proven=True, reason='D_CURRENT_COMPLETION_SPACE_PROVEN'))

    def rear(pair, pose, source, speed, *args):
        observed.append(speed)
        return dict(proven=speed >= 20.0,
                    reason='TEST_CURRENT_SPEED_REAR_COVERAGE')

    p._rear_proof = rear

    assert not p._admit_proposal(
        proposal, path, (), (5., 0., 0.),
        dict(track=track,gap_m=40.,forward_speed_mps=2.4),value,kwargs)
    assert observed == []
    assert p.dynamic_debug['phase_f_recovery_rear_window'][
        'final_measured_speed_rear_recheck_required'] is True
    assert p.dynamic_debug['proposal_rejected'] == \
        'D_ENTRY_COMMAND_SPEED_PENDING'
    assert p.dynamic_debug['entry_command_speed_pending'][
        'rear_permission_deferred_to_entry'] is True
    recovery = p.dynamic_debug['proposal_kinematic_recovery']
    assert recovery['ready'] and recovery['speed_cap_kmh'] == 20.0
    assert recovery['basis'] == \
        'CURRENT_COMPLETION_NATIVE_ONLY'
    assert recovery['measured_speed_completion_proven'] is True
    assert recovery['rear_permission_deferred_to_entry'] is True
    assert recovery['certified_geometry_speed_kmh'] == 30.0
    assert not recovery['lateral_permission'] and not recovery['entry_permission']
    assert p.dynamic is None and p.state == 'NORMAL'
    assert p._phase_f_longitudinal_recovery['lead_id'] == track['id']


def test_f_aligned_completion_waits_for_command_speed_before_fresh_rear_proof(
        monkeypatch):
    p, proposal, path, track, value, kwargs = owner()
    p.independent_warmup_geometry = True
    p.mixed_traffic_normal_enabled = True
    p._dynamic_speed = lambda: 30.0
    p._entry_speed = lambda: 30.0
    p.entry_command_speed_kmh = 20.0
    kwargs['speed_kmh'] = 5.0
    p._rear_proof = lambda *args: pytest.fail(
        'rear permission belongs to the final fresh ENTRY transaction')
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.completion_space.current_completion_space',
        lambda *args, **kwargs: dict(
            proven=True, reason='D_CURRENT_COMPLETION_SPACE_PROVEN'))

    assert not p._admit_proposal(
        proposal, path, (), (5.0, 0.0, 0.0), dict(track=track),
        value, kwargs)

    assert 'proposal_kinematic_recovery' not in p.dynamic_debug
    assert p.dynamic_debug['proposal_rejected'] == \
        'D_ENTRY_COMMAND_SPEED_PENDING'
    assert p.dynamic_debug['entry_command_speed_pending'][
        'normal_guard_unchanged'] is True
    assert getattr(p,'_phase_f_longitudinal_recovery',None) is None
    assert p.dynamic is None and p.state == 'NORMAL'


def test_f_owner_regenerated_nominal_entry_recovers_speed_before_rear_proof(
        monkeypatch):
    p, proposal, path, track, value, kwargs = owner()
    p.independent_warmup_geometry = True
    p.mixed_traffic_normal_enabled = True
    p._dynamic_speed = lambda: 30.0
    p._entry_speed = lambda: 30.0
    p.entry_command_speed_kmh = 30.0
    p.speed_recovery_acceleration_mps2 = 2.0
    proposal['owner_regenerated_path'] = True
    proposal['dynamic']['approach_end_s'] = 30.0
    proposal['dynamic']['entry_end_s'] = 50.0
    kwargs['speed_kmh'] = 5.0
    p._rear_proof = lambda *args: pytest.fail(
        'crawl-speed rear coverage must wait for proved native recovery')
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.completion_space.current_completion_space',
        lambda *args, **kwargs: dict(
            proven=True, reason='D_CURRENT_COMPLETION_SPACE_PROVEN'))

    assert not p._admit_proposal(
        proposal, path, (), (5.0, 0.0, 0.0),
        dict(track=track, gap_m=40.0, forward_speed_mps=2.4),
        value, kwargs)

    assert p.dynamic_debug['proposal_rejected'] == \
        'D_ENTRY_COMMAND_SPEED_PENDING'
    pending = p.dynamic_debug['entry_command_speed_pending']
    assert pending['required_speed_kmh'] == pytest.approx(28.5)
    assert pending['nominal_command_speed_kmh'] == 30.0
    recovery = p.dynamic_debug['proposal_kinematic_recovery']
    assert recovery['ready'] and recovery['speed_cap_kmh'] == 30.0
    assert recovery['basis'] == 'NOMINAL_COMMAND_COMPLETION_NATIVE_ONLY'
    assert recovery['physical_acceleration_distance_proven'] is True
    assert not recovery['lateral_permission'] and not recovery['entry_permission']
    assert p._phase_f_staging_gap is None
    assert p.dynamic is None and p.state == 'NORMAL'


def test_owner_requires_selection_reserve_and_refreshes_ranked_offset_without_permission(monkeypatch):
    p,proposal,path,track,value,kwargs=owner();future=Future();future.set_result(dict(proposal,checks=[]))
    p._proposal_future=future;p._proposal_map_context='map';p.lateral_admission_allowed=True
    p._refresh_normal_bank=lambda kwargs:None
    p._prepare_proposal_if_idle=lambda *args:pytest.fail('Transient selection reserve must retain immutable geometry')
    refreshed=[]
    p._prepare_refresh_proposal_if_idle=lambda *args,**kw:refreshed.append(
        (args[2],kw))
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.parallel_clearance',
        lambda *args,**kwargs:dict(proven=True,selection_ready=False,
            minimum_gap_m=.78,required_gap_m=.7,
            selection_required_gap_m=.85,
            live_collision_and_tracking_margin_m=.4,
            repeated_view_evolution_reserve_m=.15,source_age_bound_s=.6,
            prediction_s=2.))
    assert not p._try_entry(path,(),(5.,0.,0.),dict(track=track),value,kwargs)
    proof=p.dynamic_debug['current_parallel_reservation']
    assert proof['proven'] and not proof['selection_ready']
    assert p.dynamic_debug['proposal_rejected']=='D_CURRENT_PARALLEL_SELECTION_RESERVE_UNPROVEN'
    assert p.dynamic_debug['prepared_geometry_retained_for_current_parallel_selection_reserve']
    assert p.dynamic_debug['prepared_geometry_refresh_for_current_parallel_selection_reserve']
    assert refreshed==[((5.,0.,0.),{
        'clearance_offset_exclusive_floor_m':0.})]
    assert p._proposal_future is future and p.dynamic is None and p.state=='NORMAL'


def test_same_immutable_geometry_rechecks_changed_current_input_without_rebuilding():
    p,proposal,path,track,value,kwargs=owner();future=Future();future.set_result(dict(proposal,checks=[]))
    p._proposal_future=future;p._proposal_map_context='map';p.lateral_admission_allowed=True
    p._refresh_normal_bank=lambda kwargs:None
    p._prepare_proposal_if_idle=lambda *args:pytest.fail('Unsafe current traffic must not rebuild identical map geometry')
    unsafe=dict(track,covariance=np.diag([.01,4.,.005,4.]).tolist())
    assert not p._try_entry(path,(),(5.,0.,0.),dict(track=unsafe),value,kwargs)
    assert p._proposal_future is future and p.dynamic is None
    assert p.dynamic_debug['prepared_geometry_retained_for_current_parallel_proof']
    # On a NEW original source the old rejection does not substitute for a
    # current check. The following rear check still refuses motion.
    p.dynamic_debug={};p._rear_proof=lambda *args:dict(proven=False)
    assert not p._admit_proposal(future.result(),path,(),(5.,0.,0.),dict(track=track),dict(value,source_stamp_ns=value['source_stamp_ns']+1),kwargs)
    assert p.dynamic_debug['current_parallel_reservation']['proven'] and p.dynamic is None


def test_phase_f_current_parallel_failure_refreshes_candidate_off_owner():
    p, proposal, path, track, value, kwargs = owner()
    future = Future(); future.set_result(dict(proposal, checks=[]))
    p._proposal_future = future; p._proposal_map_context = 'map'
    p.lateral_admission_allowed = True
    p.mixed_traffic_normal_enabled = True
    p._refresh_normal_bank = lambda kwargs: None
    refreshed = []
    p._prepare_refresh_proposal_if_idle = \
        lambda *args: refreshed.append(args[2])
    def reject(*args):
        p.dynamic_debug['proposal_rejected'] = \
            'D_CURRENT_PARALLEL_CLEARANCE_UNPROVEN'
        return False
    p._admit_proposal = reject

    assert not p._try_entry(path, (), (5., 0., 0.), dict(track=track),
                            value, kwargs)
    assert p._proposal_future is future
    assert refreshed == [(5., 0., 0.)]
    assert p.dynamic_debug[
        'prepared_geometry_refresh_for_current_parallel_proof'] is True
    assert p.dynamic is None and p.state == 'NORMAL'


@pytest.mark.parametrize('reason',[
    'D_ADAPTIVE_ENTRY_SPEED_PENDING','D_PREDICTED_TRAFFIC_CONFLICT'])
def test_phase_f_transient_entry_conflict_retains_nonexecuting_geometry(
        reason):
    p, proposal, path, track, value, kwargs = owner()
    future = Future(); future.set_result(dict(proposal, checks=[]))
    p._proposal_future = future; p._proposal_map_context = 'map'
    p.lateral_admission_allowed = True
    p.mixed_traffic_normal_enabled = True
    p._refresh_normal_bank = lambda kwargs: None
    p._prepare_proposal_if_idle = lambda *args: pytest.fail(
        'Transient speed/traffic proof must not rerun immutable geometry')
    def reject(*args):
        p.dynamic_debug['proposal_rejected'] = reason
        return False
    p._admit_proposal = reject

    assert not p._try_entry(
        path, (), (5., 0., 0.), dict(track=track), value, kwargs)
    assert p._proposal_future is future
    assert p.dynamic is None and p.state == 'NORMAL'


def test_missing_rear_coverage_retains_geometry_until_fresh_checks_or_consumed_approach():
    p, proposal, path, track, value, kwargs = owner()
    future = Future()
    future.set_result(dict(proposal, checks=[]))
    p._proposal_future = future
    p._proposal_map_context = 'map'
    p.lateral_admission_allowed = True
    p._refresh_normal_bank = lambda kwargs: None
    observed_sources = []
    rebuilds = []
    p._prepare_proposal_if_idle = lambda *args: rebuilds.append(args[2])

    def unproven_rear(pair, pose, current, speed):
        observed_sources.append(current['source_stamp_ns'])
        return dict(proven=False, targets=96, supported=87, unproven=9)

    p._rear_proof = unproven_rear
    # A distinct newer source must still be a physically current timestamp;
    # do not synthesize a source 100 ms in the future now that admission uses
    # its measured age for the unchanged projection.
    next_source = dict(value, source_stamp_ns=value['source_stamp_ns'] + 1)
    lead = dict(track=track)
    for source in (value, next_source):
        p.dynamic_debug = {}
        assert not p._try_entry(path, (), (5., 0., 0.), lead, source, kwargs)
        assert p._proposal_future is future
        assert p.dynamic_debug['proposal_rejected'] == 'D_CURRENT_REAR_COVERAGE_UNPROVEN'
        assert p.dynamic_debug['prepared_geometry_retained_for_current_rear_proof']
        assert p.dynamic is None and p.state == 'NORMAL'
    assert observed_sources == [value['source_stamp_ns'], next_source['source_stamp_ns']]
    assert rebuilds == []

    p.dynamic_debug = {}
    assert not p._try_entry(path, (), (12., 0., 0.), lead, next_source, kwargs)
    assert p.dynamic_debug['proposal_rejected'] == 'D_PREPARED_APPROACH_CONSUMED'
    assert p._proposal_future is None and len(rebuilds) == 1


def test_phase_f_consumed_owner_path_retains_only_pair_for_current_pose_rebuild():
    p, proposal, path, track, value, kwargs = owner()
    proposal.update(owner_regenerated_path=True,
        command_ready_owner_path=True, command_ready_compaction=True,
        owner_live_path_key='old', owner_path_corridor_wkb=b'old',
        owner_path_obstacle_certificate_wkb=(b'old',))
    future = Future(); future.set_result(dict(proposal, checks=[]))
    retained = future.result()
    p._proposal_future = future; p._proposal_map_context = 'map'
    p.lateral_admission_allowed = True
    p.independent_warmup_geometry = True
    p.mixed_traffic_normal_enabled = True
    p.config.avoid_speed_kmh = 20.
    p.dynamic_avoid_speed_kmh = 30.
    p.entry_speed_kmh = 30.
    p.entry_command_speed_kmh = 30.
    p._entry_command_speed = lambda: 30.
    p._owner_regeneration_future = None
    p._owner_regeneration_context = None
    p._refresh_normal_bank = lambda kwargs: None
    p._prepare_proposal_if_idle = lambda *args: pytest.fail(
        'Phase F must reuse the map-proved pair, not rerun geometry search')

    assert not p._try_entry(path, (), (12., 0., 0.),
        dict(track=track), value, kwargs)
    assert p.dynamic_debug['proposal_rejected'] == \
        'D_PREPARED_APPROACH_CONSUMED'
    assert p._proposal_future is future
    assert retained['regenerate_from_current_owner'] is True
    assert retained['owner_regenerated_path'] is False
    assert retained['command_ready_owner_path'] is False
    assert retained['command_ready_compaction'] is False
    assert 'owner_path_corridor_wkb' not in retained
    assert p.dynamic_debug[
        'prepared_pair_retained_for_consumed_owner_rebuild'] is True


def test_independent_d_consumed_path_retains_pair_for_current_pose_rebuild():
    p, proposal, path, track, value, kwargs = owner()
    proposal.update(owner_regenerated_path=False,
        owner_live_path_key='old', owner_path_corridor_wkb=b'old',
        owner_path_obstacle_certificate_wkb=(b'old',))
    future = Future(); future.set_result(dict(proposal, checks=[]))
    retained = future.result()
    p._proposal_future = future; p._proposal_map_context = 'map'
    p.lateral_admission_allowed = True
    p.independent_warmup_geometry = True
    p.mixed_traffic_normal_enabled = False
    p._owner_regeneration_future = None
    p._owner_regeneration_context = None
    p._refresh_normal_bank = lambda kwargs: None
    p._prepare_proposal_if_idle = lambda *args: pytest.fail(
        'Independent D must reuse the map-proved pair, not rerun search')

    assert not p._try_entry(path, (), (12., 0., 0.),
        dict(track=track), value, kwargs)
    assert p.dynamic_debug['proposal_rejected'] == \
        'D_PREPARED_APPROACH_CONSUMED'
    assert p._proposal_future is future
    assert retained['regenerate_from_current_owner'] is True
    assert retained['owner_regenerated_path'] is False
    assert 'owner_path_corridor_wkb' not in retained
    assert p.dynamic_debug[
        'prepared_pair_retained_for_consumed_owner_rebuild'] is True


def test_phase_f_entry_speed_recovery_retains_fixed_geometry_until_speed():
    p, proposal, path, track, value, kwargs = owner()
    future = Future()
    future.set_result(dict(proposal, checks=[]))
    p._proposal_future = future
    p._proposal_map_context = 'map'
    p.lateral_admission_allowed = True
    p.mixed_traffic_normal_enabled = True
    p.maximum_rear_traffic_speed_kmh = 60.
    p._entry_speed = lambda: 30.
    p.entry_command_speed_kmh = 20.
    kwargs['speed_kmh'] = 5.
    p._refresh_normal_bank = lambda kwargs: None
    p._rear_proof = lambda *args: dict(proven=False)
    p._phase_f_longitudinal_recovery = dict(
        ready=True, lateral_permission=False, entry_permission=False)
    refreshed = []
    p._prepare_refresh_proposal_if_idle = \
        lambda *args: refreshed.append(args[2])

    assert not p._try_entry(
        path, (), (5., 0., 0.), dict(track=track), value, kwargs)
    assert p._proposal_future is future
    assert refreshed == []
    assert p.dynamic_debug[
        'prepared_geometry_retained_until_entry_speed'] is True
    assert 'prepared_geometry_refresh_during_entry_speed_recovery' not in \
        p.dynamic_debug
    assert p._phase_f_longitudinal_recovery['ready'] is True
    assert p.dynamic is None and p.state == 'NORMAL'


def test_phase_f_speed_recovery_warms_live_validation_only_once():
    p, proposal, path, track, value, kwargs = owner()
    proposal['owner_regenerated_path'] = True
    proposal['dynamic'].update(
        approach=path, entry=path, back=path, return_end_s=20.)
    p.config.observation_padding_m = 0.
    p.normal_guard = SimpleNamespace(occupancy=SimpleNamespace(
        static=SimpleNamespace(tracks=[])))
    p._dynamic_speed = lambda: 30.
    p._control_horizon_m = 30.
    p._inflate = lambda polygon, _margin: polygon
    kwargs['actual_curvature'] = 0.
    future = Future(); submissions = []
    p._live_validation_executor = SimpleNamespace(
        submit=lambda *args, **options:
            submissions.append((args, options)) or future)

    assert p._schedule_phase_f_speed_recovery_validation(
        proposal, proposal['dynamic'], proposal['pair'], (5., 0., 0.),
        (), value, kwargs, True)
    assert len(submissions) == 1
    assert proposal['_live_validation_pending']['future'] is future
    proof = p.dynamic_debug['speed_recovery_live_validation']
    assert proof['pending'] and not proof['motion_permission']

    assert p._schedule_phase_f_speed_recovery_validation(
        proposal, proposal['dynamic'], proposal['pair'], (6., 0., 0.),
        (), value, kwargs, True)
    assert len(submissions) == 1


def test_completed_refresh_atomically_replaces_current_proposal():
    p = DynamicPlanner.__new__(DynamicPlanner)
    current = Future(); current.set_result({'name': 'current'})
    refreshed = Future(); refreshed.set_result({'name': 'latest'})
    p._proposal_future = current
    p._proposal_map_context = 'old-map'
    p._proposal_refresh_future = refreshed
    p._proposal_refresh_map_context = 'latest-map'
    p.dynamic_debug = {}

    assert p._promote_refreshed_proposal()
    assert p._proposal_future is refreshed
    assert p._proposal_map_context == 'latest-map'
    assert p._proposal_refresh_future is None
    assert p._proposal_refresh_map_context is None
    assert p.dynamic_debug['refreshed_geometry_promoted'] is True


def test_final_rear_expiry_keeps_fast_path_and_warms_fresh_owner_cycle():
    p, proposal, path, track, value, kwargs = owner()
    prepared=dict(proposal, checks=[], owner_regenerated_path=True,
        command_ready_owner_path=True, command_ready_compaction=True)
    future = Future(); future.set_result(prepared)
    p._proposal_future = future; p._proposal_map_context = 'map'
    p.lateral_admission_allowed = True
    p.mixed_traffic_normal_enabled = True
    p._refresh_normal_bank = lambda kwargs: None
    p._prepare_proposal_if_idle = lambda *args: pytest.fail(
        'Expired live rear evidence must not rebuild immutable geometry')
    warmed=Future()
    def warm(*args):
        p._owner_regeneration_future=warmed
        p._owner_regeneration_context=('rear-coverage',)
        return warmed
    p._schedule_phase_f_owner_plan=warm

    def expire_at_commit(*args):
        p.dynamic_debug['proposal_rejected'] = \
            'D_FINAL_REAR_COVERAGE_UNPROVEN'
        return False

    p._admit_proposal = expire_at_commit
    assert not p._try_entry(path, (), (5., 0., 0.), dict(track=track),
                            value, kwargs)
    assert p._proposal_future is future
    assert p.dynamic_debug[
        'prepared_geometry_retained_for_final_rear_proof']
    assert prepared['owner_regenerated_path'] is True
    assert prepared['command_ready_owner_path'] is True
    assert prepared['command_ready_compaction'] is True
    assert prepared['_rear_retry_owner_rebuild_warmed'] is True
    assert p.dynamic_debug[
        'final_rear_coverage_owner_rebuild_warmed']['motion_permission'] is False
    assert p.dynamic is None and p.state == 'NORMAL'


def test_final_rear_source_budget_keeps_fast_path_then_uses_warmed_rebuild():
    p, proposal, path, track, value, kwargs = owner()
    prepared=dict(proposal,checks=[],owner_regenerated_path=True,
        command_ready_owner_path=True,command_ready_compaction=True)
    prepared['dynamic']=dict(prepared['dynamic'],
        command_ready_owner_path=True)
    future = Future(); future.set_result(prepared)
    p._proposal_future = future; p._proposal_map_context = 'map'
    p.lateral_admission_allowed = True
    p.mixed_traffic_normal_enabled = True
    p._refresh_normal_bank = lambda kwargs: None
    p._prepare_proposal_if_idle = lambda *args: pytest.fail(
        'Live rear budget must retry owner checks without rebuilding geometry')
    warmed=Future()
    def warm(*args):
        p._owner_regeneration_future=warmed
        p._owner_regeneration_context=('rear-source',)
        return warmed
    p._schedule_phase_f_owner_plan=warm
    def reject(*args):
        p.dynamic_debug['proposal_rejected'] = \
            'D_FINAL_REAR_SOURCE_BUDGET_UNPROVEN'
        return False
    p._admit_proposal = reject
    assert not p._try_entry(path, (), (5., 0., 0.), dict(track=track),
                            value, kwargs)
    assert p._proposal_future is future
    assert p.dynamic_debug[
        'prepared_geometry_retained_for_final_rear_source_budget']
    assert prepared['owner_regenerated_path'] is True
    assert prepared['command_ready_owner_path'] is True
    assert prepared['command_ready_compaction'] is True
    assert prepared['_rear_retry_owner_rebuild_warmed'] is True
    assert p.dynamic_debug[
        'final_rear_source_budget_owner_rebuild_warmed'][
            'entry_permission'] is False

    def consumed(*args):
        p.dynamic_debug['proposal_rejected'] = \
            'D_PREPARED_APPROACH_CONSUMED'
        return False
    p._admit_proposal = consumed
    assert not p._try_entry(path, (), (6., 0., 0.), dict(track=track),
                            value, kwargs)
    assert p._owner_regeneration_future is warmed
    assert prepared['regenerate_from_current_owner'] is True
    assert prepared['owner_regenerated_path'] is False
    assert prepared['command_ready_owner_path'] is False
    assert prepared['command_ready_compaction'] is False
    assert p.dynamic_debug['rear_retry_warmed_owner_rebuild_preserved']


def test_independent_d_current_rear_wait_warms_latest_pose_rebuild():
    p, proposal, path, track, value, kwargs = owner()
    prepared = dict(proposal, checks=[], owner_regenerated_path=True)
    future = Future(); future.set_result(prepared)
    p._proposal_future = future; p._proposal_map_context = 'map'
    p.lateral_admission_allowed = True
    p.independent_warmup_geometry = True
    p.mixed_traffic_normal_enabled = False
    p.config.avoid_speed_kmh = 20.
    p.entry_speed_kmh = 18.
    p.active_source_reserve_s = .4
    p._refresh_normal_bank = lambda kwargs: None
    p._prepare_proposal_if_idle = lambda *args: pytest.fail(
        'A live rear retry must not restart immutable geometry search')
    warmed = Future()
    def warm(*args):
        p._owner_regeneration_future = warmed
        p._owner_regeneration_context = ('d-current-rear',)
        return warmed
    p._schedule_phase_f_owner_plan = warm

    def reject_rear(*args):
        p.dynamic_debug['proposal_rejected'] = \
            'D_CURRENT_REAR_COVERAGE_UNPROVEN'
        return False
    p._admit_proposal = reject_rear
    assert not p._try_entry(path, (), (4., 0., 0.), dict(track=track),
                            value, kwargs)
    assert '_rear_retry_owner_rebuild_warmed' not in prepared
    deferred = p.dynamic_debug['current_rear_owner_rebuild_deferred']
    assert deferred['remaining_approach_m'] == pytest.approx(9.)
    assert deferred['warm_at_remaining_m'] == pytest.approx(7.5)

    p.dynamic_debug = {}
    assert not p._try_entry(path, (), (6., 0., 0.), dict(track=track),
                            value, kwargs)
    assert p._proposal_future is future
    assert prepared['_rear_retry_owner_rebuild_warmed'] is True
    proof = p.dynamic_debug[
        'current_rear_coverage_owner_rebuild_warmed']
    assert not proof['motion_permission'] and not proof['entry_permission']

    def consumed(*args):
        p.dynamic_debug['proposal_rejected'] = \
            'D_PREPARED_APPROACH_CONSUMED'
        return False
    p._admit_proposal = consumed
    assert not p._try_entry(path, (), (7., 0., 0.), dict(track=track),
                            value, kwargs)
    assert p._owner_regeneration_future is warmed
    assert prepared['regenerate_from_current_owner'] is True
    assert prepared['owner_regenerated_path'] is False
    assert p.dynamic_debug['rear_retry_warmed_owner_rebuild_preserved']


def test_independent_d_map_path_rebuilds_immediately_after_current_rear_wait():
    p, proposal, path, track, value, kwargs = owner()
    prepared = dict(proposal, checks=[], owner_regenerated_path=False)
    future = Future(); future.set_result(prepared)
    p._proposal_future = future; p._proposal_map_context = 'map'
    p.lateral_admission_allowed = True
    p.independent_warmup_geometry = True
    p.mixed_traffic_normal_enabled = False
    p._refresh_normal_bank = lambda kwargs: None
    p._prepare_proposal_if_idle = lambda *args: pytest.fail(
        'The retained map pair must use the current-owner rebuild')
    def reject_rear(*args):
        p.dynamic_debug['proposal_rejected'] = \
            'D_CURRENT_REAR_COVERAGE_UNPROVEN'
        return False
    p._admit_proposal = reject_rear

    assert not p._try_entry(path, (), (5., 0., 0.), dict(track=track),
                            value, kwargs)
    assert prepared['regenerate_from_current_owner'] is True
    proof = p.dynamic_debug[
        'current_rear_coverage_owner_rebuild_required']
    assert not proof['motion_permission'] and not proof['entry_permission']


def test_final_rear_refresh_budget_retains_geometry_for_source_wakeup():
    p, proposal, path, track, value, kwargs = owner()
    future = Future(); future.set_result(dict(proposal, checks=[]))
    p._proposal_future = future; p._proposal_map_context = 'map'
    p.lateral_admission_allowed = True
    p._refresh_normal_bank = lambda kwargs: None
    p._prepare_proposal_if_idle = lambda *args: pytest.fail(
        'Rear source wakeup must retry admission without rebuilding geometry')
    def reject(*args):
        p.dynamic_debug['proposal_rejected'] = \
            'D_FINAL_REAR_REFRESH_BUDGET_UNPROVEN'
        return False
    p._admit_proposal = reject
    assert not p._try_entry(path, (), (5., 0., 0.), dict(track=track),
                            value, kwargs)
    assert p._proposal_future is future
    assert p.dynamic_debug[
        'prepared_geometry_retained_for_final_rear_refresh']
    assert future.result()['regenerate_from_current_owner'] is True


def test_final_rear_refresh_budget_keeps_current_owner_path_for_source_wakeup():
    p, proposal, path, track, value, kwargs = owner()
    prepared=dict(proposal, checks=[], owner_regenerated_path=True,
        command_ready_owner_path=True, command_ready_compaction=True)
    future = Future(); future.set_result(prepared)
    p._proposal_future = future; p._proposal_map_context = 'map'
    p.lateral_admission_allowed = True
    p.mixed_traffic_normal_enabled = True
    p._refresh_normal_bank = lambda kwargs: None
    p._prepare_proposal_if_idle = lambda *args: pytest.fail(
        'Rear source wakeup must retry the current owner path immediately')
    warmed=Future()
    def warm(*args):
        p._owner_regeneration_future=warmed
        p._owner_regeneration_context=('rear-refresh',)
        return warmed
    p._schedule_phase_f_owner_plan=warm
    def reject(*args):
        p.dynamic_debug['proposal_rejected'] = \
            'D_FINAL_REAR_REFRESH_BUDGET_UNPROVEN'
        return False
    p._admit_proposal = reject
    assert not p._try_entry(path, (), (5., 0., 0.), dict(track=track),
                            value, kwargs)
    assert p._proposal_future is future
    assert prepared['owner_regenerated_path'] is True
    assert prepared['command_ready_owner_path'] is True
    assert prepared['command_ready_compaction'] is True
    assert 'regenerate_from_current_owner' not in prepared
    assert prepared['_rear_retry_owner_rebuild_warmed'] is True
    assert p._owner_regeneration_future is warmed


@pytest.mark.parametrize('reason',['BODY_COLLISION','REFERENCE_CLEARANCE'])
def test_live_obstacle_rejection_retains_only_immutable_geometry(reason):
    p, proposal, path, track, value, kwargs = owner()
    future = Future(); future.set_result(dict(proposal, checks=[]))
    p._proposal_future = future; p._proposal_map_context = 'map'
    p.lateral_admission_allowed = True
    p._refresh_normal_bank = lambda kwargs: None
    p._prepare_proposal_if_idle = lambda *args: pytest.fail(
        'A live obstacle must not rebuild identical immutable geometry')
    def reject(*args):
        p.dynamic_debug['proposal_rejected'] = reason
        return False
    p._admit_proposal = reject

    assert not p._try_entry(path, (), (5., 0., 0.), dict(track=track),
                            value, kwargs)
    assert p._proposal_future is future
    assert p.dynamic_debug[
        'prepared_geometry_retained_for_live_obstacle_revalidation']
    assert p.dynamic is None and p.state == 'NORMAL'


@pytest.mark.parametrize('geometry_only,independent,deferred',[(True,True,True),(True,False,False),(False,True,False)])
def test_only_nonexecutable_independent_geometry_can_defer_parallel_gate(monkeypatch,geometry_only,independent,deferred):
    path,pair,track=scene();p=DynamicPlanner.__new__(DynamicPlanner)
    p.body=sonata_geometry();p.dynamic=None;p.dynamic_debug={};p.independent_warmup_geometry=independent
    p._refresh_normal_bank=lambda kwargs:None
    option=SimpleNamespace(hops=1,pair=pair,exit_reason='',lane_id='adjacent',crossings=[])
    p._lane_snapshot=SimpleNamespace(options=[option]);p.lane_clearance_offsets_m=(0.,)
    p.network=SimpleNamespace(road_corridor=None);p.maximum_clearance_offset_m=.6
    monkeypatch.setattr('edgenode_dynamic_overtake.native_section.first_native_section',lambda pair,network:pair)
    unsafe=dict(track,covariance=np.diag([.01,4.,.005,4.]).tolist());reached=[]
    def path_geometry(*args,**kwargs):
        reached.append(True)
        raise ValueError('D_TEST_MAP_GEOMETRY_REJECTED')
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.maneuver',path_geometry)
    p.config=SimpleNamespace(avoid_speed_kmh=20.)
    p._rollout_distance=lambda speed:12.;p._entry_speed=lambda:18.
    p._rear_proof=lambda *args:pytest.fail('Unsafe snapshot must not grant live rear permission')
    assert not p._build_entry(path,(),(5.,0.,0.),dict(track=unsafe),{},dict(speed_kmh=18.,actual_curvature=0.),geometry_only=geometry_only)
    check=p.dynamic_debug['candidates'][0]
    assert bool(reached)==deferred
    assert check.get('parallel_clearance_deferred_to_owner',False)==deferred
    assert check['rejected']==('D_TEST_MAP_GEOMETRY_REJECTED'if deferred else'D_PARALLEL_CLEARANCE_RESERVATION_UNPROVEN')
    assert p.dynamic is None


@pytest.mark.parametrize('speed_kmh,rear_bound,mixed,expected_approach',[
    (17.99,30.,False,6.),(18.,30.,False,12.),
        (18.,60.,False,8.),(17.99,60.,True,30.)])
def test_geometry_worker_prioritizes_larger_current_gap_but_grants_no_permission(
        monkeypatch,speed_kmh,rear_bound,mixed,expected_approach):
    path,_,track=scene();p=DynamicPlanner.__new__(DynamicPlanner)
    lower=LanePair(path,[(0.,-4.8,0.),(200.,-4.8,0.)],
        [('native','lower')],'right',[200.])
    upper=LanePair(path,[(0.,4.8,0.),(200.,4.8,0.)],
        [('native','upper')],'left',[200.])
    p.body=sonata_geometry();p.dynamic=None;p.dynamic_debug={}
    p.independent_warmup_geometry=True;p._refresh_normal_bank=lambda kwargs:None
    p.approach_distance_m=6.
    p.maximum_rear_traffic_speed_kmh=rear_bound
    p.mixed_traffic_normal_enabled=mixed
    p._lane_snapshot=SimpleNamespace(options=[
        SimpleNamespace(hops=1,pair=upper,exit_reason='',lane_id='upper',crossings=[]),
        SimpleNamespace(hops=1,pair=lower,exit_reason='',lane_id='lower',crossings=[])])
    p.lane_clearance_offsets_m=(0.,);p.maximum_clearance_offset_m=.6
    p.network=SimpleNamespace(road_corridor=None)
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.native_section.first_native_section',
        lambda pair,network:pair)
    def clearance(pair,track,body,source_age_s=.6,**kwargs):
        gap=1.2 if pair.side=='right' else .8
        return dict(proven=True,minimum_gap_m=gap,required_gap_m=.7,
            live_collision_and_tracking_margin_m=.4,source_age_bound_s=.6,
            prediction_s=2.)
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.planner.parallel_clearance',clearance)
    order=[]
    def reject(pair,*args,**kwargs):
        order.append(pair.side)
        assert kwargs['geometry_only'] is True
        assert kwargs['approach_m'] == expected_approach
        assert kwargs['maximum_prepared_approach_m'] == (
            30. if mixed else 12.)
        assert kwargs['transition_reduction_m'] == (2. if mixed else 0.)
        raise ValueError('D_TEST_ORDER_ONLY')
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.maneuver',reject)
    p.config=SimpleNamespace(avoid_speed_kmh=20.)
    p._rollout_distance=lambda speed:12.;p._entry_speed=lambda:18.
    assert not p._build_entry(path,(),(5.,0.,0.),dict(track=track),{},
        dict(speed_kmh=speed_kmh,actual_curvature=0.),geometry_only=True)
    assert order==['right','left']
    assert [row['lane'] for row in p.dynamic_debug['candidates']] \
        == ['lower','upper']
    assert [row['parallel_clearance_priority_only']['minimum_gap_m']
            for row in p.dynamic_debug['candidates']] == [1.2,.8]
    assert all(row['parallel_clearance_priority_grants_no_permission'] is True
               and row['parallel_clearance_deferred_to_owner'] is True
               and row['rejected']=='D_TEST_ORDER_ONLY'
               for row in p.dynamic_debug['candidates'])


def test_geometry_worker_prefers_smallest_candidate_with_repeated_view_reserve(monkeypatch):
    path,pair,track=scene();p=DynamicPlanner.__new__(DynamicPlanner)
    p.body=sonata_geometry();p.dynamic=None;p.dynamic_debug={}
    p.independent_warmup_geometry=True;p._refresh_normal_bank=lambda kwargs:None
    p.approach_distance_m=6.
    p._lane_snapshot=SimpleNamespace(options=[
        SimpleNamespace(hops=1,pair=pair,exit_reason='',lane_id='adjacent',crossings=[])])
    p.lane_clearance_offsets_m=(.35,.5);p.maximum_clearance_offset_m=.6
    p.network=SimpleNamespace(road_corridor=None)
    monkeypatch.setattr('edgenode_dynamic_overtake.native_section.first_native_section',lambda pair,network:pair)
    def clearance(candidate,*args,**kwargs):
        gap={.35:.80,.5:.93}[candidate.clearance_offset_m]
        return dict(proven=True,selection_ready=candidate.clearance_offset_m==.5,
            minimum_gap_m=gap,
            required_gap_m=.7,selection_required_gap_m=.85,
            live_collision_and_tracking_margin_m=.4,source_age_bound_s=.6,
            prediction_s=2.)
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.parallel_clearance',clearance)
    order=[]
    def reject(candidate,*args,**kwargs):
        order.append(candidate.clearance_offset_m)
        raise ValueError('D_TEST_ORDER_ONLY')
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.maneuver',reject)
    p.config=SimpleNamespace(avoid_speed_kmh=20.)
    p._rollout_distance=lambda speed:12.;p._entry_speed=lambda:18.
    assert not p._build_entry(path,(),(5.,0.,0.),dict(track=track),{},
        dict(speed_kmh=18.,actual_curvature=0.),geometry_only=True)
    assert order==[.5,.35]
    assert [row['clearance_offset_m'] for row in p.dynamic_debug['candidates']]==[.5,.35]


def test_geometry_worker_fallback_prefers_smallest_repeatable_width(monkeypatch):
    path,pair,track=scene();p=DynamicPlanner.__new__(DynamicPlanner)
    p.body=sonata_geometry();p.dynamic=None;p.dynamic_debug={}
    p.independent_warmup_geometry=True;p._refresh_normal_bank=lambda kwargs:None
    p.approach_distance_m=6.
    p._lane_snapshot=SimpleNamespace(options=[
        SimpleNamespace(hops=1,pair=pair,exit_reason='',lane_id='adjacent',crossings=[])])
    p.lane_clearance_offsets_m=(.2,.35,.5,.6,.65)
    p.maximum_clearance_offset_m=1.
    p.network=SimpleNamespace(road_corridor=None)
    monkeypatch.setattr('edgenode_dynamic_overtake.native_section.first_native_section',lambda pair,network:pair)
    def clearance(candidate,*args,**kwargs):
        gap={.2:.72,.35:.76,.5:.80,.6:.82,.65:.84}[
            candidate.clearance_offset_m]
        return dict(proven=True,selection_ready=False,
            minimum_gap_m=gap,required_gap_m=.7,
            selection_required_gap_m=.85,
            preferred_repeatable_offset_m=.5,
            live_collision_and_tracking_margin_m=.4,
            source_age_bound_s=.6,prediction_s=2.)
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.parallel_clearance',clearance)
    order=[]
    def reject(candidate,*args,**kwargs):
        order.append(candidate.clearance_offset_m)
        raise ValueError('D_TEST_ORDER_ONLY')
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.maneuver',reject)
    p.config=SimpleNamespace(avoid_speed_kmh=20.)
    p._rollout_distance=lambda speed:12.;p._entry_speed=lambda:18.
    assert not p._build_entry(path,(),(5.,0.,0.),dict(track=track),{},
        dict(speed_kmh=18.,actual_curvature=0.,
            proposal_clearance_offset_exclusive_floor_m=.2),
        geometry_only=True)
    assert order==[.5,.6,.65,.35]
    assert [row['clearance_offset_m'] for row in
            p.dynamic_debug['candidates']]==[.5,.6,.65,.35]


def test_geometry_worker_defers_dense_transient_occupancy_to_live_owner(monkeypatch):
    path,pair,track=scene();p=DynamicPlanner.__new__(DynamicPlanner)
    p.body=sonata_geometry();p.dynamic=None;p.dynamic_debug={}
    p.state='NORMAL';p.entry_commits=0;p.dynamic_pose=None
    p.independent_warmup_geometry=True;p._refresh_normal_bank=lambda kwargs:None
    p.approach_distance_m=6.;p.native_global_handoff_m=0.
    p._lane_snapshot=SimpleNamespace(options=[SimpleNamespace(
        hops=1,pair=pair,exit_reason='',lane_id='adjacent',crossings=[])])
    p.lane_clearance_offsets_m=(.5,);p.maximum_clearance_offset_m=.6
    p.network=SimpleNamespace(road_corridor=None)
    p.normal_guard=SimpleNamespace(occupancy=SimpleNamespace(
        static=SimpleNamespace(tracks=[{'shape':'dense-current-history'}])))
    p.config=SimpleNamespace(avoid_speed_kmh=20.,observation_padding_m=.15)
    p._rollout_distance=lambda speed:12.;p._entry_speed=lambda:18.
    p._path_safety=lambda *args,**kwargs:None
    events=[]
    p._install_path_corridor=lambda points:events.append('corridor')
    def rollout(*args,**kwargs):
        assert events==['corridor']
    p._dynamic_rollout=rollout
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.native_section.first_native_section',
        lambda pair,network:pair)
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.planner.parallel_clearance',
        lambda *args,**kwargs:dict(proven=True,selection_ready=True,
            minimum_gap_m=1.,required_gap_m=.7,
            selection_required_gap_m=.85))
    plan=dict(points=path,approach=path,entry=path,hold=path,back=path,
        approach_end_s=12.,entry_end_s=20.,return_start_s=40.,
        return_end_s=60.,transition_m=8.)
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.maneuver',
        lambda *args,**kwargs:dict(plan))
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.obstacle_polygons',
        lambda groups:pytest.fail(
            'worker must not copy current raw occupancy'))
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.future_fixed_pieces',
        lambda *args,**kwargs:pytest.fail(
            'worker must not forecast current occupancy'))

    assert p._build_entry(path,('dense-current-groups',),(5.,0.,0.),
        dict(track=track),dict(tracker_session_id='s',published_ns=1),
        dict(speed_kmh=18.,actual_curvature=0.),geometry_only=True)
    check=p.dynamic_debug['candidates'][0]
    assert check['transient_occupancy_deferred_to_owner'] is True
    assert check['transient_occupancy_grants_no_permission'] is True
    assert check['immutable_map_corridor_reused_for_rollout'] is True


@pytest.mark.parametrize('mode',['equal','nan','malformed','shapely_error'])
def test_geometry_priority_fallback_is_stable_and_never_permission(monkeypatch,mode):
    from shapely.errors import TopologicalError
    path,_,track=scene();p=DynamicPlanner.__new__(DynamicPlanner)
    first=LanePair(path,[(0.,4.8,0.),(200.,4.8,0.)],
        [('native','first')],'left',[200.])
    second=LanePair(path,[(0.,-4.8,0.),(200.,-4.8,0.)],
        [('native','second')],'right',[200.])
    p.body=sonata_geometry();p.dynamic=None;p.dynamic_debug={}
    p.independent_warmup_geometry=True;p._refresh_normal_bank=lambda kwargs:None
    p._lane_snapshot=SimpleNamespace(options=[
        SimpleNamespace(hops=1,pair=first,exit_reason='',lane_id='first',
                        crossings=[]),
        SimpleNamespace(hops=1,pair=second,exit_reason='',lane_id='second',
                        crossings=[])])
    p.lane_clearance_offsets_m=(0.,);p.maximum_clearance_offset_m=.6
    p.network=SimpleNamespace(road_corridor=None)
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.native_section.first_native_section',
        lambda pair,network:pair)
    def clearance(*args,**kwargs):
        if mode=='shapely_error':
            raise TopologicalError('D_TEST_HINT_ONLY')
        gap={'equal':.9,'nan':math.nan,'malformed':'not-a-number'}[mode]
        return dict(proven=True,minimum_gap_m=gap,required_gap_m=.7,
            live_collision_and_tracking_margin_m=.4,source_age_bound_s=.6,
            prediction_s=2.)
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.planner.parallel_clearance',clearance)
    order=[]
    def reject(pair,*args,**kwargs):
        order.append(pair.side)
        raise ValueError('D_TEST_ORDER_ONLY')
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.maneuver',reject)
    p.config=SimpleNamespace(avoid_speed_kmh=20.)
    p._rollout_distance=lambda speed:12.;p._entry_speed=lambda:18.
    assert not p._build_entry(path,(),(5.,0.,0.),dict(track=track),{},
        dict(speed_kmh=18.,actual_curvature=0.),geometry_only=True)
    assert order==['left','right']
    assert [row['lane'] for row in p.dynamic_debug['candidates']] == [
        'first','second']
    assert all(row['parallel_clearance_deferred_to_owner'] is True
               and row['rejected']=='D_TEST_ORDER_ONLY'
               for row in p.dynamic_debug['candidates'])
    if mode=='equal':
        assert all(row['parallel_clearance_priority_grants_no_permission']
                   is True for row in p.dynamic_debug['candidates'])
    else:
        assert all('parallel_clearance_priority_only' not in row
                   if mode=='shapely_error' else
                   row['parallel_clearance_priority_grants_no_permission']
                   is True for row in p.dynamic_debug['candidates'])


@pytest.mark.parametrize('mixed_traffic',[False,True])
def test_worker_returns_explicit_nonexecutable_owner_proof_requirement(
        mixed_traffic):
    path,pair,track=scene()
    p=SimpleNamespace(independent_warmup_geometry=True,
        mixed_traffic_normal_enabled=mixed_traffic,_map_sweep_cache={},
        _fixed_sweep_cache={},config='config',body=sonata_geometry(),
        dynamic=None,pair=pair,selected=None,dynamic_debug={})
    def build(*args,**kwargs):
        assert kwargs['geometry_only'] is True
        p.dynamic=dict(points=path);return True
    p._build_entry=build
    result=prepare(p,(),path,(),(5.,0.,0.),dict(track=track),dict(tracker_session_id='s',source_stamp_ns=10),dict(current_link_id='native'),3)
    assert result['executable'] is False and result['parallel_clearance_deferred_to_owner']
    assert result['prepared_source_ns']==10 and result['accepted_geometry']
    assert result['prepared_path_owner_adoptable'] is True
    assert result['regenerate_from_current_owner'] is True


def test_r24_original_sources_have_two_current_opportunities_and_a_later_refusal():
    import json
    from pathlib import Path
    from edgenode_dynamic_overtake.reported_time import reported_time_view
    from edgenode_dynamic_overtake.lane_clearance import clearance_pair
    from edgenode_planning.lane_geometry import arc
    from edgenode_planning.vehicle_geometry import VerifiedVehicleGeometry
    fixture=json.loads((Path(__file__).parent/'data/d100-r24-current-parallel-opportunity.json').read_text())
    a,b=fixture['original_native_points'],fixture['adjacent_native_points']
    pair=clearance_pair(LanePair(a,b,[tuple(fixture['native_ids'])],'left',[arc(a)[-1]]),.8,maximum_offset_m=.8)
    body=VerifiedVehicleGeometry(**fixture['body']);results=[]
    for row in fixture['rows']:
        converted=reported_time_view(row['raw'])
        assert converted is not None
        proof=parallel_clearance(pair,converted['tracks'][0],body)
        assert proof['minimum_gap_m']==pytest.approx(row['expected_gap_m'],abs=1e-9)
        assert proof['required_gap_m']==.7 and proof['source_age_bound_s']==.6
        assert converted['source_stamp_ns']==row['raw']['source_stamp_ns']
        results.append(proof['proven'])
    assert results==[True,True,False]
