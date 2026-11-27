"""A current negative motion-time gate bypasses only CPU waiting, never safety."""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
import json
import pytest
from edgenode_dynamic_overtake.active_rejection import active_time_rejection
from edgenode_dynamic_overtake.node import DynamicPlanningNode
from edgenode_dynamic_overtake.planner import DynamicPlanner
from edgenode_planning.planning_node import PlanningNode
from test_reported_time import fixture


def actual_failure():
    return json.loads((Path(__file__).parent/'data/d100-hold-negative-time-budget-20261124.json').read_text())


def planner():
    return SimpleNamespace(dynamic={'lead_id':1},reported_time_enabled=True,state='AVOID_HOLD')


def test_actual_unavailable_time_gate_is_same_original_refusal_without_mutation():
    data=actual_failure();value=data['original_tracking_value'];before=deepcopy(value)
    assert data['recorded_time_model_rejection']['rate_std']==pytest.approx(.217446669596525)
    assert value['kinematic_time'] is None
    assert active_time_rejection(planner(),value,value['source_stamp_ns'])=='D_KINEMATIC_TIME_UNPROVEN_DURING_MANEUVER'
    assert value==before


@pytest.mark.parametrize('kind',['warmup','source_mismatch','disabled_time_mode','unready'])
def test_early_negative_check_cannot_reclassify_an_unrelated_input_fault(kind):
    p=planner();v=deepcopy(actual_failure()['original_tracking_value']);source=v['source_stamp_ns']
    if kind=='warmup':p.dynamic=None
    elif kind=='source_mismatch':source-=1
    elif kind=='disabled_time_mode':p.reported_time_enabled=False
    else:v['ready']=False
    assert not active_time_rejection(p,v,source)


def test_valid_motion_time_keeps_original_full_positive_validation():
    value=fixture(.8,.1);before=deepcopy(value)
    assert not active_time_rejection(planner(),value,value['source_stamp_ns'])
    assert value==before


def test_owner_zero_holds_actual_negative_before_even_requesting_cpu_budget(monkeypatch):
    data=actual_failure();value=data['original_tracking_value'];events=[]
    p=planner()
    class Budget:
        def estimate(self,now):pytest.fail('Known negative safety gate cannot wait for expensive positive work')
        def record(self,now,elapsed):pass
    p.begin_time_uncertainty_hold=lambda reason,source,session:events.append(
        ('hold',reason,source,session))or True
    p.time_uncertainty_hold_snapshot=lambda:dict(active=True)
    p._time_uncertainty_hold_active=False
    owner=SimpleNamespace(
        traffic=value,avoidance_planner=p,_d_plan_costs={'active':Budget()},
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=value['source_stamp_ns']+200_000_000)),
        get_parameter=lambda name:SimpleNamespace(value=True),
        sensor_guard=SimpleNamespace(matched=(dict(source_stamp_ns=value['source_stamp_ns']),[],0,0)),
        sensor_reason=lambda ns:'',_sensor_pause=None,drain_d_inputs=lambda:None,
        target_speed_pub=SimpleNamespace(
            publish=lambda value:events.append(('speed',value.data))),
        latest_pose_stamp_ns=value['source_stamp_ns'],rear={})
    monkeypatch.setattr(PlanningNode,'drain_atomic_vehicle_state',lambda self:None)
    monkeypatch.setattr(PlanningNode,'drain_atomic_sensor',lambda self:None)
    monkeypatch.setattr(PlanningNode,'plan',lambda self:events.append(('plan','zero_hold')))
    DynamicPlanningNode.plan_with_deadline(owner)
    assert events==[
        ('hold','D_KINEMATIC_TIME_UNPROVEN_DURING_MANEUVER',
         value['source_stamp_ns'],value['tracker_session_id']),
        ('speed',0.),('plan','zero_hold')]
    assert owner._d_deadline_state['negative_time_gate_before_cpu_reservation']
    assert owner._d_deadline_state['no_positive_permission']


def test_recovery_requires_three_strictly_newer_valid_sources_in_same_session():
    p=object.__new__(DynamicPlanner)
    p.dynamic={'points':((0.,0.),(1.,0.))}
    p._time_uncertainty_hold_active=False
    p._time_uncertainty_hold_session=None
    p._time_uncertainty_hold_source_ns=None
    p._time_uncertainty_validation_sources=[]
    p._time_uncertainty_hold_events=[]
    assert p.begin_time_uncertainty_hold('D_KINEMATIC_TIME_UNPROVEN_DURING_MANEUVER',100,'session-a')
    assert not p.validate_time_uncertainty_recovery(101,'session-b')
    assert not p.validate_time_uncertainty_recovery(100,'session-a')
    assert not p.validate_time_uncertainty_recovery(101,'session-a')
    assert not p.validate_time_uncertainty_recovery(102,'session-a')
    assert p.validate_time_uncertainty_recovery(103,'session-a')
    assert not p.time_uncertainty_hold_snapshot()['active']


def test_new_invalid_source_resets_partial_recovery_without_relaxing_limit():
    p=object.__new__(DynamicPlanner)
    p.dynamic={'points':((0.,0.),(1.,0.))}
    p._time_uncertainty_hold_active=False
    p._time_uncertainty_hold_session=None
    p._time_uncertainty_hold_source_ns=None
    p._time_uncertainty_validation_sources=[]
    p._time_uncertainty_hold_events=[]
    p.begin_time_uncertainty_hold('D_KINEMATIC_TIME_UNPROVEN_DURING_MANEUVER',200,'session-a')
    assert not p.validate_time_uncertainty_recovery(201,'session-a')
    p.begin_time_uncertainty_hold('D_KINEMATIC_TIME_UNPROVEN_DURING_MANEUVER',202,'session-a')
    snapshot=p.time_uncertainty_hold_snapshot()
    assert snapshot['validation_sources']==[]
    assert snapshot['precision_limit_unchanged']==.15
    assert not p.validate_time_uncertainty_recovery(203,'session-a')
    assert not p.validate_time_uncertainty_recovery(204,'session-a')
    assert p.validate_time_uncertainty_recovery(205,'session-a')
