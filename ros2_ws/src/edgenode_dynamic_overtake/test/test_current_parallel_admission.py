"""Prepared map geometry cannot cache transient traffic clearance permission."""
from concurrent.futures import Future
from types import SimpleNamespace
import math
import time
import numpy as np
import pytest
from edgenode_dynamic_overtake.planner import DynamicPlanner
from edgenode_dynamic_overtake.preparation import prepare
from edgenode_dynamic_overtake.lane_clearance import parallel_clearance
from edgenode_planning.lane_geometry import LanePair
from edgenode_planning.vehicle_geometry import sonata_geometry


def scene():
    path=[(0.,0.,0.),(200.,0.,0.)]
    pair=LanePair(path,[(0.,4.6,0.),(200.,4.6,0.)],[('native','adjacent')],'left',[200.])
    track=dict(id=1,center_xy=(35.,0.),velocity_xy_mps=(2.4,0.),vehicle_length_model_m=4.93,
               vehicle_width_model_m=2.12,heading_rad=0.,road_motion_conditioned=True,
               covariance=np.diag([.01,.01,.005,.005]).tolist())
    return path,pair,track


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

    too_wide=dict(repeatable,offset_m=1.0)
    assert not p._parallel_selection_ready(too_wide)

    p.mixed_traffic_normal_enabled=False
    original=dict(selection_ready=True,minimum_gap_m=1.2,
        candidate_selection_required_gap_m=1.2,
        lane_internal_offset_applied=True,offset_m=.5)
    assert p._parallel_selection_ready(original)
    assert 'phase_f_minimum_parallel_offset_m' not in original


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


def test_f_completion_recovery_raises_only_longitudinal_cap(monkeypatch):
    p, proposal, path, track, value, kwargs = owner()
    p.independent_warmup_geometry = True
    p.mixed_traffic_normal_enabled = True
    p._dynamic_speed = lambda: 30.0
    p._entry_speed = lambda: 30.0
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
    recovery = p.dynamic_debug['proposal_kinematic_recovery']
    assert recovery['ready'] and recovery['speed_cap_kmh'] == 30.0
    assert not recovery['lateral_permission'] and not recovery['entry_permission']
    assert p._phase_f_longitudinal_recovery['lead_id'] == track['id']
    assert 'latest_rear' not in p.dynamic_debug


def test_f_rear_recovery_rechecks_actual_speed_before_entry():
    p, proposal, path, track, value, kwargs = owner()
    p.mixed_traffic_normal_enabled = True
    p.maximum_rear_traffic_speed_kmh = 60.0
    p._entry_speed = lambda: 30.0
    kwargs['speed_kmh'] = 5.0
    observed = []

    def rear(pair, pose, source, speed):
        observed.append(speed)
        return dict(proven=speed >= 30.0,
                    reason='TEST_CURRENT_SPEED_REAR_COVERAGE')

    p._rear_proof = rear

    assert not p._admit_proposal(
        proposal, path, (), (5., 0., 0.), dict(track=track), value, kwargs)
    assert observed == [5.0, 30.0]
    assert not p.dynamic_debug['latest_rear']['proven']
    assert p.dynamic_debug['entry_speed_rear_coverage']['proven']
    assert p.dynamic_debug['proposal_rejected'] == \
        'D_CURRENT_REAR_COVERAGE_UNPROVEN'
    recovery = p.dynamic_debug['proposal_kinematic_recovery']
    assert recovery['ready'] and recovery['speed_cap_kmh'] == 30.0
    assert recovery['actual_speed_rear_recheck_required'] is True
    assert not recovery['lateral_permission'] and not recovery['entry_permission']
    assert p.dynamic is None and p.state == 'NORMAL'
    assert p._phase_f_longitudinal_recovery['lead_id'] == track['id']


def test_f_aligned_completion_allows_only_current_lane_speed_recovery(
        monkeypatch):
    p, proposal, path, track, value, kwargs = owner()
    p.independent_warmup_geometry = True
    p.mixed_traffic_normal_enabled = True
    p._dynamic_speed = lambda: 30.0
    p._entry_speed = lambda: 30.0
    kwargs['speed_kmh'] = 5.0
    p._rear_proof = lambda *args: dict(
        proven=False, reason='TEST_REAR_PERMISSION_PENDING')
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.completion_space.current_completion_space',
        lambda *args, **kwargs: dict(
            proven=True, reason='D_CURRENT_COMPLETION_SPACE_PROVEN'))

    assert not p._admit_proposal(
        proposal, path, (), (5.0, 0.0, 0.0), dict(track=track),
        value, kwargs)

    recovery = p.dynamic_debug['proposal_kinematic_recovery']
    assert recovery['ready'] and recovery['speed_cap_kmh'] == 30.0
    assert recovery['basis'] == 'CURRENT_OWNER_ALIGNED_COMPLETION_SPACE'
    assert recovery['rear_permission_pending'] is True
    assert not recovery['lateral_permission']
    assert not recovery['entry_permission']
    assert p.dynamic_debug['proposal_rejected'] == \
        'D_CURRENT_REAR_COVERAGE_UNPROVEN'
    assert p.dynamic is None and p.state == 'NORMAL'


def test_owner_requires_repeated_view_selection_reserve_and_retains_geometry(monkeypatch):
    p,proposal,path,track,value,kwargs=owner();future=Future();future.set_result(dict(proposal,checks=[]))
    p._proposal_future=future;p._proposal_map_context='map';p.lateral_admission_allowed=True
    p._refresh_normal_bank=lambda kwargs:None
    p._prepare_proposal_if_idle=lambda *args:pytest.fail('Transient selection reserve must retain immutable geometry')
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
    (18.,60.,False,8.),(17.99,60.,True,25.)])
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
    def clearance(pair,track,body,source_age_s=.6):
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
            25. if mixed else 12.)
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
        gap={.35:.90,.5:.93}[candidate.clearance_offset_m]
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


def test_worker_returns_explicit_nonexecutable_owner_proof_requirement():
    path,pair,track=scene()
    p=SimpleNamespace(independent_warmup_geometry=True,_map_sweep_cache={},_fixed_sweep_cache={},config='config',body=sonata_geometry(),dynamic=None,pair=pair,selected=None,dynamic_debug={})
    def build(*args,**kwargs):
        assert kwargs['geometry_only'] is True
        p.dynamic=dict(points=path);return True
    p._build_entry=build
    result=prepare(p,(),path,(),(5.,0.,0.),dict(track=track),dict(tracker_session_id='s',source_stamp_ns=10),dict(current_link_id='native'),3)
    assert result['executable'] is False and result['parallel_clearance_deferred_to_owner']
    assert result['prepared_source_ns']==10 and result['accepted_geometry']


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
