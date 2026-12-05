"""Deferred validation rechecks fresh originals without renewing any command."""
from types import SimpleNamespace
import pytest
from edgenode_dynamic_overtake.source_retry import run_with_source_retry


def test_obstacle_worker_affinity_is_disjoint_and_keeps_owner_capacity():
    from edgenode_dynamic_overtake.node import (
        partition_obstacle_worker_affinity,split_obstacle_worker_affinity,
        split_maneuver_worker_affinity,split_rear_decode_affinity)
    owner,workers=partition_obstacle_worker_affinity((7,4,6,5))
    assert owner==(4,5) and workers==(6,7)
    assert set(owner).isdisjoint(workers)
    maneuver,proposal=split_obstacle_worker_affinity(workers)
    assert maneuver==(6,) and proposal==(7,)
    assert set(maneuver).isdisjoint(proposal)
    assert partition_obstacle_worker_affinity((4,5,6))==((4,5),(6,))
    assert split_rear_decode_affinity((4,5),(6,))==((4,),(5,))
    assert split_rear_decode_affinity((4,),(6,))==((4,),(6,))
    owner,workers=partition_obstacle_worker_affinity((2,3,4,5,6,7))
    assert owner==(2,3,4) and workers==(5,6,7)
    maneuver,proposal=split_obstacle_worker_affinity(workers)
    assert maneuver==(5,6) and proposal==(7,)
    geometry,live=split_maneuver_worker_affinity(maneuver)
    assert geometry==(5,) and live==(6,)
    assert set(geometry).isdisjoint(live)
    with pytest.raises(ValueError):partition_obstacle_worker_affinity((4,))


def test_source_ready_wait_includes_rear_commit_without_granting_permission():
    from edgenode_dynamic_overtake.node import \
        waiting_for_source_ready_validation
    owner=SimpleNamespace(_d_waiting_for_validation_source=False,
        _d_rear_commit_wait_after_source_ns=None)
    assert not waiting_for_source_ready_validation(owner)
    owner._d_rear_commit_wait_after_source_ns=123
    assert waiting_for_source_ready_validation(owner)
    owner._d_rear_commit_wait_after_source_ns=None
    owner._d_waiting_for_validation_source=True
    assert waiting_for_source_ready_validation(owner)


def test_source_ready_wait_includes_tracking_full_plan_validation():
    from edgenode_dynamic_overtake.node import \
        waiting_for_source_ready_validation
    hold=SimpleNamespace(validation_required=False)
    owner=SimpleNamespace(_d_waiting_for_validation_source=False,
        _d_rear_commit_wait_after_source_ns=None,_d_tracking_hold=hold)
    assert not waiting_for_source_ready_validation(owner)
    hold.validation_required=True
    assert waiting_for_source_ready_validation(owner)


def test_rear_commit_retry_requires_new_rear_and_original_generations():
    from edgenode_dynamic_overtake.node import rear_commit_sources_ready
    assert not rear_commit_sources_ready(100,101,200,200)
    assert not rear_commit_sources_ready(100,100,200,201)
    assert rear_commit_sources_ready(100,101,200,201)


def test_rear_decode_stays_current_for_dynamic_evidence_without_a_proposal():
    from edgenode_dynamic_overtake.node import \
        rear_decode_required_for_obstacle_work
    planner=SimpleNamespace(dynamic=None,_proposal_future=None,
        _proposal_refresh_future=None)
    assert not rear_decode_required_for_obstacle_work(
        planner,dict(tracks=[]))
    assert rear_decode_required_for_obstacle_work(
        planner,dict(tracks=[dict(motion='MOVING')]))
    assert rear_decode_required_for_obstacle_work(
        planner,dict(tracks=[dict(motion='UNKNOWN')]))
    assert not rear_decode_required_for_obstacle_work(
        planner,dict(tracks=[dict(motion='STATIC')]))


def test_owner_affinity_covers_existing_ros_and_dds_threads(monkeypatch):
    import edgenode_dynamic_overtake.node as module
    calls=[]
    monkeypatch.setattr(module.os,'listdir',lambda path:['101','102','103'])
    monkeypatch.setattr(module.os,'sched_setaffinity',
        lambda thread,cpus:calls.append((thread,set(cpus))))
    assert module.set_owner_thread_affinity((4,5))==3
    assert calls==[(101,{4,5}),(102,{4,5}),(103,{4,5})]


class Timer:
    def __init__(self):self.timer_period_ns=100_000_000;self.events=[]
    def cancel(self):self.events.append('cancel')
    def reset(self):self.events.append('reset')


def test_optimized_normal_budget_keeps_twenty_millisecond_measured_margin():
    from edgenode_dynamic_overtake.deadline import ValidationBudget
    budget=ValidationBudget(.18,.16)
    assert budget.estimate(10.)==pytest.approx(.20)
    budget.record(10.,.15)
    assert budget.estimate(11.)==pytest.approx(.17)
    assert budget.estimate(12.1)==pytest.approx(.20)


@pytest.mark.parametrize('waiting,expected',[(True,20_000_000),(False,90_000_000)])
def test_post_callback_result_selects_the_next_gap_without_an_inline_retry(monkeypatch,waiting,expected):
    import edgenode_dynamic_overtake.source_retry as module
    times=iter([1_000_000_000,1_010_000_000]);monkeypatch.setattr(module.time,'monotonic_ns',lambda:next(times))
    timer=Timer();state=dict(waiting=False);calls=[]
    def callback():calls.append('original_validation');state['waiting']=waiting;return 'unchanged_result'
    assert run_with_source_retry(timer,.1,.02,callback,lambda:state['waiting'])=='unchanged_result'
    assert calls==['original_validation'] and timer.events==['cancel','reset']
    assert timer.timer_period_ns==expected


def test_validation_exception_remains_an_exception_and_releases_the_timer():
    timer=Timer()
    def invalid():raise RuntimeError('original safety rejection')
    with pytest.raises(RuntimeError,match='original safety rejection'):
        run_with_source_retry(timer,.1,.02,invalid,lambda:False)
    assert timer.events==['cancel','reset'] and timer.timer_period_ns>=20_000_000


def test_real_owner_budget_deferral_then_new_original_admission_keeps_both_source_clocks(monkeypatch):
    import edgenode_dynamic_overtake.node as module
    from edgenode_dynamic_overtake.deadline import ValidationBudget
    now=10_000_000_000;old_source=now-500_000_000
    status=dict(source_stamp_ns=old_source,frame_received_ns=old_source,published_ns=now-10_000_000)
    guard=SimpleNamespace(max_age_ns=600_000_000,timeout_ns=600_000_000,
        matched=(status,[],now-100_000_000,now-100_000_000),status=status,steady_time_ns=lambda:now)
    planner=SimpleNamespace(dynamic=None,state='NORMAL',lateral_admission_allowed=True)
    n=SimpleNamespace(rear={},sensor_guard=guard,latest_pose_stamp_ns=now-20_000_000,
        traffic=dict(ready=True,source_stamp_ns=old_source,tracks=[dict(motion='MOVING')]),
        _sensor_pause=None,sensor_reason=lambda ns:'',avoidance_planner=planner,
        coverage=lambda:dict(auxiliary_ready=True,auxiliary_source_ns=n.traffic['source_stamp_ns'],
            evidence_published_ns=now-10_000_000,rear_sensors=[]),get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=now)),
        get_parameter=lambda name:SimpleNamespace(value=True),drain_d_inputs=lambda:None,
        _advance_rear_decode=lambda required:None,
        _d_deadline_deferrals=0,_d_deadline_state={},_d_plan_costs={key:ValidationBudget(initial,minimum)
            for key,initial,minimum in [('normal',.18,.16),('preparation',.18,.16),('admission',.18,.14),('active',.20,.22),('follow',.14,.12)]},
        _phase_b_plan_timer=Timer(),_phase_b_period_s=.1,_d_source_retry_period_s=.02)
    n.plan_with_deadline=lambda:module.DynamicPlanningNode.plan_with_deadline(n)
    calls=[]
    monkeypatch.setattr(module.PlanningNode,'drain_atomic_vehicle_state',lambda self:None)
    monkeypatch.setattr(module.PlanningNode,'drain_atomic_sensor',lambda self:None)
    monkeypatch.setattr(module.PlanningNode,'plan',lambda self:calls.append(guard.matched[0]['source_stamp_ns']))
    module.DynamicPlanningNode.plan(n)
    assert not calls and n._d_waiting_for_validation_source
    assert n._phase_b_plan_timer.timer_period_ns==20_000_000
    assert status['source_stamp_ns']==old_source
    # A new observation is actually installed before the second callback.
    new_source=now-100_000_000;new_status=dict(status,source_stamp_ns=new_source,frame_received_ns=new_source)
    guard.matched=(new_status,[],now-30_000_000,now-30_000_000);guard.status=new_status
    n.traffic=dict(n.traffic,source_stamp_ns=new_source)
    module.DynamicPlanningNode.plan(n)
    assert calls==[new_source] and not n._d_waiting_for_validation_source
    assert status['source_stamp_ns']==old_source and new_status['source_stamp_ns']==new_source
    assert n._phase_b_plan_timer.timer_period_ns>20_000_000


@pytest.mark.parametrize('source_age_s,expect_run',[(.19,True),(.25,False)])
def test_static_normal_uses_measured_full_budget_without_follow_substitution(
        monkeypatch,source_age_s,expect_run):
    """NORMAL uses its measured budget; FOLLOW never grants a cheaper pass."""
    import edgenode_dynamic_overtake.node as module
    from edgenode_dynamic_overtake.deadline import ValidationBudget
    now=10_000_000_000;source=now-int(source_age_s*1e9)
    status=dict(source_stamp_ns=source,frame_received_ns=source,
        published_ns=now-10_000_000)
    guard=SimpleNamespace(max_age_ns=600_000_000,timeout_ns=600_000_000,
        matched=(status,[],now-100_000_000,now-100_000_000),status=status,
        steady_time_ns=lambda:now)
    planner=SimpleNamespace(dynamic=None,state='NORMAL',
        lateral_admission_allowed=True)
    node=SimpleNamespace(rear={},sensor_guard=guard,
        latest_pose_stamp_ns=now-20_000_000,
        traffic=dict(ready=True,source_stamp_ns=source,tracks=[]),
        _sensor_pause=None,sensor_reason=lambda ns:'',avoidance_planner=planner,
        coverage=lambda:dict(auxiliary_ready=True,auxiliary_source_ns=source,
            evidence_published_ns=now-10_000_000,rear_sensors=[]),
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=now)),
        get_parameter=lambda name:SimpleNamespace(value=True),
            drain_d_inputs=lambda:None,_advance_rear_decode=lambda required:None,
            _d_deadline_deferrals=0,
        _d_deadline_state={},_d_plan_costs={
            key:ValidationBudget(initial,minimum)
            for key,initial,minimum in [('normal',.38,.38),
                ('active',.20,.22),('follow',.38,.38)]})
    calls=[]
    monkeypatch.setattr(module.PlanningNode,'drain_atomic_vehicle_state',
        lambda self:None)
    monkeypatch.setattr(module.PlanningNode,'drain_atomic_sensor',
        lambda self:None)
    monkeypatch.setattr(module.PlanningNode,'plan',
        lambda self:calls.append('FULL_NORMAL'))

    module.DynamicPlanningNode.plan_with_deadline(node)

    assert node._d_deadline_state['remaining_source_deadline_s']==pytest.approx(
        .6-source_age_s)
    assert calls==(['FULL_NORMAL'] if expect_run else [])
    assert node._d_waiting_for_validation_source is (not expect_run)
    assert node._d_deadline_state['deferred'] is (not expect_run)
    assert ('normal_waits_for_fresh_source' in node._d_deadline_state) is (
        not expect_run)
    assert planner.lateral_admission_allowed
