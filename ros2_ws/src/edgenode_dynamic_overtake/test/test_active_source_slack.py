"""실제 D97 입력 도착 여유에서 계산을 시작하지 않는 D98 계약."""
from types import SimpleNamespace
import math
import pytest
from edgenode_dynamic_overtake.deadline import (
    active_source_budget,should_defer,should_defer_raw)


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


@pytest.mark.parametrize('phase',['normal','follow','admission','active'])
def test_default_option_preserves_estimated_budget_and_never_reduces_a_larger_budget(phase):
    assert active_source_budget(phase,.265)==.265
    assert active_source_budget(phase,.43,.4)==.43
    if phase!='active':assert active_source_budget(phase,.265,.4)==.265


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
