"""실제 D97 입력 도착 여유에서 계산을 시작하지 않는 D98 계약."""
from types import SimpleNamespace
import math
import time
import pytest
from edgenode_dynamic_overtake.deadline import (
    active_source_budget,deadline_basis_for_phase,should_defer,
    should_defer_admission,should_defer_raw,ValidationBudget)
from edgenode_dynamic_overtake.node import DynamicPlanningNode


def node_for_source(source,now):
    status=dict(source_stamp_ns=source,frame_received_ns=source+20_000_000,published_ns=source+50_000_000)
    guard=SimpleNamespace(matched=(status,[],now,10**9),max_age_ns=600_000_000,
                          timeout_ns=600_000_000,status=status,steady_time_ns=lambda:10**9)
    coverage=dict(auxiliary_ready=True,auxiliary_source_ns=source,evidence_published_ns=now-10_000_000,rear_sensors=[])
    return SimpleNamespace(sensor_guard=guard,sensor_reason=lambda stamp:None,_sensor_pause=None,
        latest_pose_stamp_ns=now-20_000_000,traffic=dict(ready=True,source_stamp_ns=source),coverage=lambda:coverage)


def test_recorded_repeat_failure_source_is_deferred_before_any_validation_or_clock_refresh():
    source=1795356147606000000;hold=1795356148206274981
    receipt=hold-round(.371465372*1e9);node=node_for_source(source,receipt)
    old,remaining=should_defer(node,receipt,active_source_budget('active',.265,0.))
    new,same=should_defer(node,receipt,active_source_budget('active',.265,.4))
    assert not old and new and remaining==same
    assert remaining==pytest.approx(.371190391,abs=1e-9)
    assert node.sensor_guard.matched[0]['source_stamp_ns']==source
    assert node.sensor_guard.max_age_ns==node.sensor_guard.timeout_ns==600_000_000


def test_fresh_complete_original_frame_still_gets_the_full_validation_turn():
    source=10**12;now=source+140_000_000;node=node_for_source(source,now)
    assert should_defer(node,now,active_source_budget('active',.28,.4))==(False,pytest.approx(.46))


def test_raw_normal_deadline_does_not_wait_for_lateral_sources():
    now=10**12
    raw=now-150_000_000
    node=node_for_source(raw,now)
    node.traffic=dict(ready=True,source_stamp_ns=now-413_000_000)
    node.coverage=lambda:dict(auxiliary_ready=True,
        auxiliary_source_ns=now-564_000_000,
        evidence_published_ns=now-10_000_000,rear_sensors=[])
    assert should_defer(node,now,.19)==(True,pytest.approx(.036))
    assert should_defer_raw(node,now,.19)==(False,pytest.approx(.45))


def test_admission_reserves_raw_and_tracking_but_reacquires_rear_at_commit():
    now=10**12;source=now-150_000_000;node=node_for_source(source,now)
    node.coverage=lambda:dict(auxiliary_ready=True,
        auxiliary_source_ns=now-570_000_000,
        evidence_published_ns=now-10_000_000,rear_sensors=[])
    assert should_defer(node,now,.25)==(True,pytest.approx(.03))
    assert should_defer_admission(node,now,.25)==(
        False,pytest.approx(.35))


def test_admission_never_outlives_unchanged_half_second_tracking_gate():
    now=10**12;source=now-410_000_000;node=node_for_source(source,now)
    assert should_defer_admission(node,now,.25)==(
        True,pytest.approx(.09))


def test_forced_follow_uses_raw_deadline_even_with_completed_admission():
    assert deadline_basis_for_phase('admission',True)=='raw'
    assert deadline_basis_for_phase('admission',False)=='admission'


def test_final_rear_commit_requires_same_proved_epoch_and_active_reserve():
    source=1_000_000_000;now=1_150_000_000
    ray=SimpleNamespace(source_ns=source)
    coverage=dict(auxiliary_ready=True,auxiliary_source_ns=source,
        evidence_published_ns=source,
        rear_sensors=[dict(name='rear',ray=ray)])
    proof=dict(rear_evidence_sources=[('rear',source)],
        auxiliary_source_ns=source,evidence_published_ns=source)
    planner=SimpleNamespace(_rear_commit_proof=proof)
    node=SimpleNamespace(_advance_rear_decode=lambda required:None,
        coverage=lambda:coverage,avoidance_planner=planner,
        get_clock=lambda:SimpleNamespace(
            now=lambda:SimpleNamespace(nanoseconds=now)),
        sensor_guard=SimpleNamespace(max_age_ns=600_000_000,
            timeout_ns=600_000_000),
        _d_active_minimum_source_slack_s=.4)
    assert DynamicPlanningNode._commit_rear_ready(node)
    coverage['auxiliary_source_ns']=source+1
    assert not DynamicPlanningNode._commit_rear_ready(node)
    coverage['auxiliary_source_ns']=source
    node.get_clock=lambda:SimpleNamespace(
        now=lambda:SimpleNamespace(nanoseconds=source+250_000_000))
    assert not DynamicPlanningNode._commit_rear_ready(node)
    assert node._d_rear_commit_wait_after_source_ns==source
    assert node._d_rear_decode_required


def test_final_rear_commit_pins_proved_epoch_until_reserve_check():
    source=1_000_000_000;now=1_150_000_000
    ray=SimpleNamespace(source_ns=source)
    coverage=dict(auxiliary_ready=True,auxiliary_source_ns=source,
        evidence_published_ns=source,
        rear_sensors=[dict(name='rear',ray=ray)])
    proof=dict(rear_evidence_sources=[('rear',source)],
        auxiliary_source_ns=source,evidence_published_ns=source)
    advanced=[]
    def advance(required):
        advanced.append(required)
        coverage['auxiliary_source_ns']=source+1
    node=SimpleNamespace(_advance_rear_decode=advance,
        coverage=lambda **kwargs:coverage,
        avoidance_planner=SimpleNamespace(_rear_commit_proof=proof),
        get_clock=lambda:SimpleNamespace(
            now=lambda:SimpleNamespace(nanoseconds=now)),
        sensor_guard=SimpleNamespace(max_age_ns=600_000_000,
            timeout_ns=600_000_000),
        _d_active_minimum_source_slack_s=.4)

    assert DynamicPlanningNode._commit_rear_ready(node)
    assert advanced==[]
    assert coverage['auxiliary_source_ns']==source


def test_final_rear_proof_starts_only_with_cost_plus_active_reserve():
    source=1_000_000_000;now=[source+180_000_000]
    ray=SimpleNamespace(source_ns=source)
    coverage=dict(auxiliary_ready=True,auxiliary_source_ns=source,
        evidence_published_ns=source,
        rear_sensors=[dict(name='rear',ray=ray)])
    budget=ValidationBudget(.01,.01);budget.record(time.monotonic(),.01)
    node=SimpleNamespace(
        rear=dict(evidence_published_ns=source),
        _d_final_rear_cost=budget,
        _d_active_minimum_source_slack_s=.4,
        _d_rear_commit_wait_after_source_ns=None,
        _d_rear_decode_required=False,
        _advance_rear_decode=lambda required:None,
        _await_rear_decode_for_commit=lambda:False,
        _await_fresher_rear_epoch_for_commit=lambda value:False,
        coverage=lambda **kwargs:coverage,
        sensor_guard=SimpleNamespace(max_age_ns=600_000_000,
            timeout_ns=600_000_000),
        get_clock=lambda:SimpleNamespace(
            now=lambda:SimpleNamespace(nanoseconds=now[0])))
    rejected=DynamicPlanningNode._refresh_rear_for_final_proof(node)
    assert rejected['ready_for_physical_proof'] is False
    assert rejected['available_source_reserve_s']==pytest.approx(.42)
    assert rejected['required_source_reserve_s']==pytest.approx(.43)
    assert node._d_rear_commit_wait_after_source_ns==source
    now[0]=source+150_000_000
    admitted=DynamicPlanningNode._refresh_rear_for_final_proof(node)
    assert admitted['ready_for_physical_proof'] is True
    assert admitted['available_source_reserve_s']==pytest.approx(.45)
    DynamicPlanningNode._record_final_rear_proof_cost(node,.012)
    assert len(node._d_final_rear_cost.costs)==2


def test_unmeasured_rear_proof_bootstraps_without_guessing_physical_cost():
    source=1_000_000_000;now=source+177_000_000
    ray=SimpleNamespace(source_ns=source)
    coverage=dict(auxiliary_ready=True,auxiliary_source_ns=source,
        evidence_published_ns=source,
        rear_sensors=[dict(name='rear',ray=ray)])
    node=SimpleNamespace(rear=coverage,
        _d_final_rear_cost=ValidationBudget(0.,0.),
        _d_active_minimum_source_slack_s=.4,
        _d_rear_commit_wait_after_source_ns=None,
        _d_rear_decode_required=False,
        _advance_rear_decode=lambda required:None,
        _await_rear_decode_for_commit=lambda:False,
        _await_fresher_rear_epoch_for_commit=lambda value:False,
        coverage=lambda **kwargs:coverage,
        sensor_guard=SimpleNamespace(max_age_ns=600_000_000,
            timeout_ns=600_000_000),
        get_clock=lambda:SimpleNamespace(
            now=lambda:SimpleNamespace(nanoseconds=now)))
    attempt=DynamicPlanningNode._refresh_rear_for_final_proof(node)
    assert attempt['ready_for_physical_proof'] is True
    assert attempt['available_source_reserve_s']==pytest.approx(.423)
    assert attempt['required_source_reserve_s']==pytest.approx(.4)
    assert attempt['physical_cost_measured'] is False
    # This only starts the proof. The separate exact commit contract still
    # requires 0.4 s on that same source after all measured work completes.


def test_final_rear_refresh_never_waits_for_a_future_sensor_epoch():
    now=1_400_000_000;source=[1_000_000_000]
    ray=SimpleNamespace(source_ns=source[0])
    coverage=dict(auxiliary_ready=True,auxiliary_source_ns=source[0],
        evidence_published_ns=source[0],
        rear_sensors=[dict(name='rear',ray=ray)])
    epochs=iter((1_150_000_000,1_300_000_000));waited=[]
    def wait(value):
        try:new=next(epochs)
        except StopIteration:return False
        source[0]=new;coverage['auxiliary_source_ns']=new
        coverage['evidence_published_ns']=new;ray.source_ns=new
        waited.append(new);return True
    node=SimpleNamespace(rear=coverage,
        _d_final_rear_cost=ValidationBudget(0.,0.),
        _d_active_minimum_source_slack_s=.4,
        _d_rear_commit_wait_after_source_ns=None,
        _d_rear_decode_required=False,
        _advance_rear_decode=lambda required:None,
        _await_rear_decode_for_commit=lambda:False,
        _await_fresher_rear_epoch_for_commit=wait,
        coverage=lambda **kwargs:coverage,
        sensor_guard=SimpleNamespace(max_age_ns=600_000_000,
            timeout_ns=600_000_000),
        get_clock=lambda:SimpleNamespace(
            now=lambda:SimpleNamespace(nanoseconds=now)))
    result=DynamicPlanningNode._refresh_rear_for_final_proof(node)
    assert result['ready_for_physical_proof'] is False
    assert result['available_source_reserve_s']==pytest.approx(.2)
    assert result['bounded_wait'] is False
    assert waited==[]
    assert node._d_rear_commit_wait_after_source_ns==source[0]


def test_final_rear_refresh_adopts_only_an_inflight_bounded_decode():
    source=1_000_000_000;now=1_400_000_000
    ray=SimpleNamespace(source_ns=source)
    coverage=dict(auxiliary_ready=True,auxiliary_source_ns=source,
        evidence_published_ns=source,
        rear_sensors=[dict(name='rear',ray=ray)])
    rear=dict(coverage);advanced=[];joined=[]
    def join():
        joined.append(True)
        fresh=now-50_000_000
        coverage['auxiliary_source_ns']=fresh
        coverage['evidence_published_ns']=fresh
        ray.source_ns=fresh
        rear['evidence_published_ns']=fresh
        return True
    node=SimpleNamespace(rear=rear,
        _d_final_rear_cost=ValidationBudget(0.,0.),
        _d_active_minimum_source_slack_s=.4,
        _d_rear_commit_wait_after_source_ns=None,
        _d_rear_decode_required=True,
        _advance_rear_decode=lambda required:advanced.append(required),
        _await_rear_decode_for_commit=join,
        coverage=lambda **kwargs:coverage,
        sensor_guard=SimpleNamespace(max_age_ns=600_000_000,
            timeout_ns=600_000_000),
        get_clock=lambda:SimpleNamespace(
            now=lambda:SimpleNamespace(nanoseconds=now)))
    result=DynamicPlanningNode._refresh_rear_for_final_proof(node)
    assert result['ready_for_physical_proof'] is True
    assert result['bounded_wait'] is True
    assert result['adopted_newer_epoch'] is True
    assert result['available_source_reserve_s']==pytest.approx(.55)
    assert joined==[True] and advanced==[True,True]


def test_final_rear_commit_wait_watermark_never_renews_source_time():
    node=SimpleNamespace(_d_rear_commit_wait_after_source_ns=None,
        _d_rear_commit_wait_after_original_source_ns=None,
        sensor_guard=SimpleNamespace(
            matched=[dict(source_stamp_ns=456)]),
        _d_rear_decode_required=False)
    first=dict(evidence_published_ns=500,auxiliary_source_ns=123,
        rear_sensors=[dict(name='rear',ray=SimpleNamespace(source_ns=123))])
    assert not DynamicPlanningNode._wait_for_fresher_rear_commit(node,first)
    assert node._d_rear_commit_wait_after_source_ns==123
    assert node._d_rear_commit_wait_after_original_source_ns==456
    assert not DynamicPlanningNode._wait_for_fresher_rear_commit(
        node,dict(evidence_published_ns=501,auxiliary_source_ns=123,
            rear_sensors=[dict(name='rear',
                ray=SimpleNamespace(source_ns=123))]))
    assert node._d_rear_commit_wait_after_source_ns==123
    assert node._d_rear_commit_wait_after_original_source_ns==456
    assert not DynamicPlanningNode._wait_for_fresher_rear_commit(
        node,dict(evidence_published_ns=502,auxiliary_source_ns=124,
            rear_sensors=[dict(name='rear',
                ray=SimpleNamespace(source_ns=124))]))
    assert node._d_rear_commit_wait_after_source_ns==124
    assert node._d_rear_commit_wait_after_original_source_ns==456


def test_commit_join_is_bounded_by_existing_source_retry_window():
    source=1_000_000_000;now=1_100_000_000
    node=node_for_source(source,now)
    node.get_clock=lambda:SimpleNamespace(
        now=lambda:SimpleNamespace(nanoseconds=now))
    node._d_source_retry_period_s=.02
    observed=[]
    class Pending:
        def done(self):return False
        def result(self,timeout=None):observed.append(timeout);return {}
    node._d_rear_decode_future=Pending()
    assert DynamicPlanningNode._await_rear_decode_for_commit(node)
    assert len(observed)==1 and 0.<observed[0]<=.02


def test_commit_join_does_not_wait_past_original_input_deadline():
    source=1_000_000_000;now=1_499_000_000
    node=node_for_source(source,now)
    node.get_clock=lambda:SimpleNamespace(
        now=lambda:SimpleNamespace(nanoseconds=now))
    node._d_source_retry_period_s=.02
    class Pending:
        def done(self):return False
        def result(self,timeout=None):pytest.fail(
            'expired original input must not wait for optional rear work')
    node._d_rear_decode_future=Pending()
    assert not DynamicPlanningNode._await_rear_decode_for_commit(node)


def test_final_commit_accepts_only_strictly_newer_decoded_epoch_with_input_time():
    source=1_000_000_000;now=1_100_000_000
    node=node_for_source(source,now)
    node.get_clock=lambda:SimpleNamespace(
        now=lambda:SimpleNamespace(nanoseconds=now))
    node._phase_b_period_s=.1
    node._d_rear_decode_condition=None
    node._d_rear_decoded_inbox=dict(evidence_published_ns=now-5_000_000,
        auxiliary_source_ns=source+1,
        rear_sensors=[dict(name='rear',
            ray=SimpleNamespace(source_ns=source+1))])
    old=dict(evidence_published_ns=now-10_000_000,
        auxiliary_source_ns=source,
        rear_sensors=[dict(name='rear',
            ray=SimpleNamespace(source_ns=source))])
    assert DynamicPlanningNode._await_fresher_rear_epoch_for_commit(node,old)
    assert node._d_rear_decode_required
    assert not DynamicPlanningNode._await_fresher_rear_epoch_for_commit(
        node,dict(evidence_published_ns=now,auxiliary_source_ns=source+2,
            rear_sensors=[dict(name='rear',
                ray=SimpleNamespace(source_ns=source+2))]))


def test_final_commit_never_waits_past_unchanged_tracking_deadline():
    now=1_500_000_000;source=now-490_000_000
    node=node_for_source(source,now)
    node.get_clock=lambda:SimpleNamespace(
        now=lambda:SimpleNamespace(nanoseconds=now))
    node._phase_b_period_s=.1
    node._d_rear_decode_condition=None
    node._d_rear_decoded_inbox=dict(evidence_published_ns=now,
        auxiliary_source_ns=source+1,
        rear_sensors=[dict(name='rear',
            ray=SimpleNamespace(source_ns=source+1))])
    assert not DynamicPlanningNode._await_fresher_rear_epoch_for_commit(
        node,dict(evidence_published_ns=now-1,
            auxiliary_source_ns=source,
            rear_sensors=[dict(name='rear',
                ray=SimpleNamespace(source_ns=source))]))


def test_final_commit_wait_uses_input_deadline_not_planning_period():
    source=1_000_000_000;now=1_100_000_000
    node=node_for_source(source,now)
    node.get_clock=lambda:SimpleNamespace(
        now=lambda:SimpleNamespace(nanoseconds=now))
    node._phase_b_period_s=.1
    node._d_rear_decoded_inbox=None
    observed=[]
    class Condition:
        def __enter__(self):return self
        def __exit__(self,*args):return False
        def wait_for(self,predicate,timeout=None):
            observed.append(timeout);return False
    node._d_rear_decode_condition=Condition()
    old=dict(evidence_published_ns=now-10_000_000,
        auxiliary_source_ns=source,
        rear_sensors=[dict(name='rear',
            ray=SimpleNamespace(source_ns=source))])
    assert not DynamicPlanningNode._await_fresher_rear_epoch_for_commit(
        node,old)
    assert observed==[pytest.approx(.35)]
    assert node._d_rear_decode_required


def test_rear_source_wakeup_ignores_new_heartbeat_over_unchanged_rays():
    calls=[]
    history=SimpleNamespace(update=lambda *args:None)
    node=SimpleNamespace(rear={},rear_history=history,
        get_clock=lambda:SimpleNamespace(
            now=lambda:SimpleNamespace(nanoseconds=1_000)),
        traffic=dict(tracker_session_id='session'),
        _d_rear_decode_completed=0,
        _d_rear_commit_wait_after_source_ns=123,
        _d_source_wakeup=SimpleNamespace(
            notify=lambda source,channel:calls.append((source,channel))))
    same=dict(evidence_published_ns=500,auxiliary_source_ns=123,
        rear_sensors=[dict(name='rear',
            ray=SimpleNamespace(source_ns=123))])
    newer=dict(evidence_published_ns=501,auxiliary_source_ns=124,
        rear_sensors=[dict(name='rear',
            ray=SimpleNamespace(source_ns=124))])
    assert DynamicPlanningNode._adopt_rear_decoded_unlocked(node,same)
    assert calls==[]
    assert DynamicPlanningNode._adopt_rear_decoded_unlocked(node,newer)
    assert calls==[(124,'rear')]


def test_active_rear_decode_handoff_waits_only_for_pairable_queued_evidence():
    now=2_000_000_000;source=now-150_000_000
    planner=SimpleNamespace(dynamic={'points':[(0.,0.),(1.,0.)]},
        state='AVOID_ENTRY')
    wire=dict(published_ns=now-20_000_000,auxiliary_ready=True,
        auxiliary_source_ns=source,fixed_sensor_faults={},sensors=[
            dict(name='d_roof_hdl64',source_ns=source)])
    node=SimpleNamespace(avoidance_planner=planner,
        _d_rear_handoff_lease=dict(deadline_ns=now+50_000_000,
            tracker_session_id='session-a'),
        _d_rear_decode_future=object(),_sensor_pause=None,
        sensor_reason=lambda stamp:'',traffic=dict(ready=True,
            source_stamp_ns=source,tracker_session_id='session-a'),
        coverage=lambda:dict(auxiliary_ready=False),_d_rear_wire=wire)
    assert DynamicPlanningNode._rear_decode_handoff_pending(node,now)
    wire['fixed_sensor_faults']={'roof':'fault'}
    assert not DynamicPlanningNode._rear_decode_handoff_pending(node,now)
    wire['fixed_sensor_faults']={};wire['auxiliary_source_ns']=source-201_000_000
    assert not DynamicPlanningNode._rear_decode_handoff_pending(node,now)
    wire['auxiliary_source_ns']=source
    assert not DynamicPlanningNode._rear_decode_handoff_pending(
        node,now+50_000_000)


@pytest.mark.parametrize('phase',['normal','follow','admission','active'])
def test_default_option_preserves_estimated_budget_and_never_reduces_a_larger_budget(phase):
    assert active_source_budget(phase,.265)==.265
    assert active_source_budget(phase,.43,.4)==.43
    if phase=='active':
        assert active_source_budget(phase,.265,.4)==.4
    else:
        assert active_source_budget(phase,.265,.4)==.265


def test_actual_fault_or_expired_source_still_reaches_stop_without_waiting_for_slack():
    node=node_for_source(10**12,10**12+610_000_000)
    node.sensor_reason=lambda now:'SENSOR_SOURCE_STALE'
    assert should_defer(node,10**12+610_000_000,.4)==(False,None)
    node.sensor_reason=lambda now:None;node._sensor_pause=dict(reason='SENSOR_SOURCE_STALE')
    assert should_defer(node,10**12+610_000_000,.4)==(False,None)


@pytest.mark.parametrize('value',[-1.,.1,.46,float('nan'),float('inf')])
def test_invalid_slack_is_rejected_instead_of_mutating_source_limits(value):
    with pytest.raises(ValueError,match='D_ACTIVE_SOURCE_SLACK_INVALID'):
        active_source_budget('active',.28,value)
