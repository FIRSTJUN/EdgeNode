"""A current negative motion-time gate bypasses only CPU waiting, never safety."""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
import json
import pytest
from edgenode_dynamic_overtake.active_rejection import active_time_rejection
from edgenode_dynamic_overtake.node import DynamicPlanningNode
from edgenode_dynamic_overtake.planner import (DynamicPlanner,
    TIME_HOLD_REACQUISITION_SPEED_KMH,
    TIME_HOLD_REACQUISITION_RELEASE_SPEED_KMH)
from edgenode_dynamic_overtake.kinematic_time import (
    BASIS,LONG_WINDOW,LOW_SPEED_CONTINUATION_MAX_SPEED_MPS)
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
        _advance_rear_decode=lambda required:None,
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
    assert owner._d_waiting_for_validation_source


def test_low_speed_continuation_runs_full_capped_plan_without_counting_as_native_recovery(
        monkeypatch):
    from edgenode_dynamic_overtake import node as node_module
    value=fixture(.8,.15)
    value['tracker_session_id']='session-a'
    value['kinematic_time']['low_speed_continuation']={'basis':'bounded'}
    events=[];p=planner();p._time_uncertainty_hold_active=True
    p.time_uncertainty_hold_snapshot=lambda:dict(active=True)
    p.validate_time_uncertainty_recovery=lambda *a,**k:pytest.fail(
        'Continuation must not count as an independent recovery source')
    class Budget:
        def estimate(self,now):return .01
        def record(self,now,elapsed):pass
    owner=SimpleNamespace(
        traffic=value,avoidance_planner=p,_d_plan_costs={'active':Budget()},
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(
            nanoseconds=value['source_stamp_ns']+100_000_000)),
        get_parameter=lambda name:SimpleNamespace(value=True),
        sensor_guard=SimpleNamespace(matched=(dict(
            source_stamp_ns=value['source_stamp_ns']),[],0,0)),
        sensor_reason=lambda ns:'',_sensor_pause=None,drain_d_inputs=lambda:None,
        _advance_rear_decode=lambda required:None,
        target_speed_pub=SimpleNamespace(
            publish=lambda value:events.append(('speed',value.data))),
        latest_pose_stamp_ns=value['source_stamp_ns'],rear={})
    monkeypatch.setattr(PlanningNode,'drain_atomic_vehicle_state',lambda self:None)
    monkeypatch.setattr(PlanningNode,'drain_atomic_sensor',lambda self:None)
    monkeypatch.setattr(PlanningNode,'plan',lambda self:events.append(('plan','capped')))
    monkeypatch.setattr(node_module,'active_time_rejection',lambda *a:'')
    monkeypatch.setattr(node_module,'should_defer',lambda *a:(False,.2))
    monkeypatch.setattr(DynamicPlanningNode,'_rear_decode_handoff_pending',
        staticmethod(lambda *a:False))
    DynamicPlanningNode.plan_with_deadline(owner)
    assert events==[('plan','capped')]
    assert not owner._d_waiting_for_validation_source
    assert owner._d_deadline_state['deadline_basis']=='ALL_DERIVED'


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
    snapshot=p.time_uncertainty_hold_snapshot()
    assert not snapshot['active'] and snapshot['steering_reacquisition_active']
    assert snapshot['current_time_gate_required']
    assert snapshot['precision_limit_unchanged']==.15
    assert snapshot['steering_reacquisition_speed_cap_kmh']==+        TIME_HOLD_REACQUISITION_SPEED_KMH


def test_committed_low_speed_continuation_starts_capped_reacquisition_without_hold():
    p=object.__new__(DynamicPlanner)
    p.dynamic={'points':((0.,0.),(1.,0.))}
    p._time_uncertainty_hold_active=False
    p._time_uncertainty_hold_session=None
    p._time_uncertainty_hold_source_ns=None
    p._time_uncertainty_validation_sources=[]
    p._time_uncertainty_hold_events=[]
    p._time_uncertainty_reacquisition_active=False

    assert p.begin_low_speed_time_reacquisition(101,'session-a')
    snapshot=p.time_uncertainty_hold_snapshot()
    assert not snapshot['active']
    assert snapshot['steering_reacquisition_active']
    assert snapshot['source_ns']==101 and snapshot['session']=='session-a'
    event=snapshot['events'][-1]
    assert event['kind']=='low_speed_continuation_reacquisition'
    assert not event['zero_speed_required']
    assert event['speed_cap_kmh']==TIME_HOLD_REACQUISITION_SPEED_KMH
    assert not event['continuation_counts_as_native_recovery']
    assert event['full_live_validation_required']
    assert p.begin_low_speed_time_reacquisition(102,'session-a')
    assert len(p._time_uncertainty_hold_events)==1


def test_actual_r11_current_valid_sources_release_before_stationary_deadlock():
    p=object.__new__(DynamicPlanner)
    p.dynamic={'points':((0.,0.),(1.,0.))}
    p.reported_time_enabled=True;p.state='AVOID_HOLD'
    p._time_uncertainty_hold_active=False
    p._time_uncertainty_hold_session=None
    p._time_uncertainty_hold_source_ns=None
    p._time_uncertainty_validation_sources=[]
    p._time_uncertainty_hold_events=[]
    p._time_uncertainty_reacquisition_active=False
    session='r11-session'
    p.begin_time_uncertainty_hold(
        'D_KINEMATIC_TIME_UNPROVEN_DURING_MANEUVER',
        1_795_816_533_585_000_000,session)
    # Exact r11 deceleration sources: all three passed the unchanged .15
    # current reported-time gate before the zero-speed estimator became
    # intentionally unobservable. Their non-stationary speeds prove that
    # waiting for a stationary time estimate is an impossible gate.
    rows=(
        (1_795_816_534_266_000_000,10.144,.9357536427879878,.14620663031927336),
        (1_795_816_534_368_000_000,5.833,.9061111975049766,.09795462612950875),
        (1_795_816_534_496_000_000,1.503,.9246909412427573,.13967273100616792),
    )
    for index,(source,speed,rate,std) in enumerate(rows):
        value=fixture(rate,std);value['source_stamp_ns']=source
        value['kinematic_time']['last_source_ns']=source
        value['tracker_session_id']=session
        assert speed>0.15
        assert not active_time_rejection(p,value,source)
        assert p.validate_time_uncertainty_recovery(source,session)==(index==2)
    snapshot=p.time_uncertainty_hold_snapshot()
    assert snapshot['events'][-1]['current_time_gate_passed']
    assert snapshot['events'][-1]['precision_limit_unchanged']==.15


def test_exact_ego_source_bundle_keeps_three_source_contract_without_lidar_wait():
    p=object.__new__(DynamicPlanner)
    p.dynamic={'points':((0.,0.),(1.,0.))}
    p._time_uncertainty_hold_active=False
    p._time_uncertainty_hold_session=None
    p._time_uncertainty_hold_source_ns=None
    p._time_uncertainty_validation_sources=[]
    p._time_uncertainty_hold_events=[]
    p._time_uncertainty_reacquisition_active=False
    p.begin_time_uncertainty_hold(
        'D_KINEMATIC_TIME_UNPROVEN_DURING_MANEUVER',1_000_000_000,'session-a')
    proof=[dict(source_ns=source,basis=BASIS,uncertainty_model=LONG_WINDOW,
                rate=.82,rate_std=.14)
           for source in (1_100_000_000,1_130_000_000,1_160_000_000)]
    assert p.validate_time_uncertainty_recovery(
        1_170_000_000,'session-a',proof,1_200_000_000)
    snapshot=p.time_uncertainty_hold_snapshot()
    assert not snapshot['active']
    assert snapshot['validation_sources']==[row['source_ns'] for row in proof]
    assert snapshot['events'][-1]['validation_basis']=='EXACT_EGO_SOURCE_BUNDLE'


@pytest.mark.parametrize('mutation',["stale","future","duplicate","model","precision","bool"])
def test_invalid_exact_ego_recovery_bundle_never_counts(mutation):
    p=object.__new__(DynamicPlanner)
    p.dynamic={'points':((0.,0.),(1.,0.))}
    p._time_uncertainty_hold_active=False
    p._time_uncertainty_hold_session=None
    p._time_uncertainty_hold_source_ns=None
    p._time_uncertainty_validation_sources=[]
    p._time_uncertainty_hold_events=[]
    p._time_uncertainty_reacquisition_active=False
    p.begin_time_uncertainty_hold(
        'D_KINEMATIC_TIME_UNPROVEN_DURING_MANEUVER',1_000_000_000,'session-a')
    proof=[dict(source_ns=source,basis=BASIS,uncertainty_model=LONG_WINDOW,
                rate=.82,rate_std=.14)
           for source in (1_100_000_000,1_130_000_000,1_160_000_000)]
    now=1_200_000_000;current=1_170_000_000
    if mutation=='stale':proof[0]['source_ns']=500_000_000
    elif mutation=='future':proof[-1]['source_ns']=1_180_000_000
    elif mutation=='duplicate':proof[1]['source_ns']=proof[0]['source_ns']
    elif mutation=='model':proof[1]['uncertainty_model']='RELAXED'
    elif mutation=='precision':proof[2]['rate_std']=.150000001
    else:proof[0]['source_ns']=True
    assert not p.validate_time_uncertainty_recovery(
        current,'session-a',proof,now)
    assert p.time_uncertainty_hold_snapshot()['validation_sources']==[]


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


def test_recovery_sources_are_current_strictly_increasing_and_session_bound():
    p=object.__new__(DynamicPlanner)
    p.dynamic={'points':((0.,0.),(1.,0.))}
    p._time_uncertainty_hold_active=False
    p._time_uncertainty_hold_session=None
    p._time_uncertainty_hold_source_ns=None
    p._time_uncertainty_validation_sources=[]
    p._time_uncertainty_hold_events=[]
    p.begin_time_uncertainty_hold(
        'D_KINEMATIC_TIME_UNPROVEN_DURING_MANEUVER',300,'session-a')
    assert not p.validate_time_uncertainty_recovery(301,'session-a')
    assert not p.validate_time_uncertainty_recovery(301,'session-a')
    assert not p.validate_time_uncertainty_recovery(302,'session-b')
    assert not p.validate_time_uncertainty_recovery(302,'session-a')
    assert p.validate_time_uncertainty_recovery(303,'session-a')


def test_post_hold_tracking_retry_is_capped_and_only_tracking_may_reacquire():
    p=object.__new__(DynamicPlanner)
    p.config=SimpleNamespace(avoid_speed_kmh=20.,tracking_limit_m=.15)
    p._time_uncertainty_reacquisition_active=True
    p._time_uncertainty_hold_events=[]
    p._time_uncertainty_hold_source_ns=103
    p._time_uncertainty_hold_session='session-a'
    p.dynamic_debug={};p._collision_context={}
    calls=[]
    def rollout(*args,validation_speed_floor_kmh=None):
        calls.append(validation_speed_floor_kmh)
        if validation_speed_floor_kmh is None:
            p._collision_context=dict(phase='D_DELAY_COMPENSATED_PP',
                tracking_error_m=.1636,limit_m=.15)
            return 'TRACKING_ERROR'
        return ''
    p._dynamic_rollout=rollout
    reason,cap=p._validate_live_rollout((),(),0.,0.,())
    assert not reason and cap==TIME_HOLD_REACQUISITION_SPEED_KMH
    assert calls==[None,TIME_HOLD_REACQUISITION_SPEED_KMH]
    proof=p.dynamic_debug['tracking_reacquisition']
    assert proof['full_speed_context']['tracking_error_m']==pytest.approx(.1636)
    assert proof['actual_tracking_limit_m']==.15
    assert p._time_uncertainty_reacquisition_active

    p._dynamic_rollout=lambda *a,**k:'BODY_COLLISION'
    assert p._validate_live_rollout((),(),0.,0.,())==('BODY_COLLISION',None)


def test_post_hold_low_speed_time_reacquisition_stays_capped_until_native_speed():
    p=object.__new__(DynamicPlanner)
    p.config=SimpleNamespace(avoid_speed_kmh=20.,tracking_limit_m=.15)
    p._time_uncertainty_reacquisition_active=True
    p._time_uncertainty_hold_events=[]
    p._time_uncertainty_hold_source_ns=103
    p._time_uncertainty_hold_session='session-a'
    p.dynamic_debug={};calls=[]
    p._dynamic_rollout=lambda *a,**k:calls.append(
        k.get('validation_speed_floor_kmh')) or ''
    reason,cap=p._validate_live_rollout(
        (),(),3.8,0.,(),force_reacquisition_cap=True)
    assert not reason and cap==TIME_HOLD_REACQUISITION_SPEED_KMH
    assert calls==[None,TIME_HOLD_REACQUISITION_SPEED_KMH]
    assert p._time_uncertainty_reacquisition_active
    proof=p.dynamic_debug['tracking_reacquisition']
    assert proof['low_speed_time_reacquisition']
    assert proof['precision_limit_unchanged']==.15


def test_reacquisition_command_preserves_continuation_overshoot_margin():
    assert TIME_HOLD_REACQUISITION_RELEASE_SPEED_KMH<+        TIME_HOLD_REACQUISITION_SPEED_KMH
    assert (LOW_SPEED_CONTINUATION_MAX_SPEED_MPS*3.6-
        TIME_HOLD_REACQUISITION_SPEED_KMH)>2.


def test_full_speed_rollout_waits_for_every_live_gate_before_release():
    p=object.__new__(DynamicPlanner)
    p.config=SimpleNamespace(avoid_speed_kmh=20.,tracking_limit_m=.15)
    p._time_uncertainty_reacquisition_active=True
    p._time_uncertainty_hold_events=[]
    p._time_uncertainty_hold_source_ns=103
    p._time_uncertainty_hold_session='session-a'
    p.dynamic_debug={};p._dynamic_rollout=lambda *a,**k:''
    assert p._validate_live_rollout((),(),0.,0.,())==('',None)
    assert p._time_uncertainty_reacquisition_active
    assert p.dynamic_debug['tracking_reacquisition'][
        'full_planning_validation_pending']
    p._complete_time_uncertainty_reacquisition()
    assert not p._time_uncertainty_reacquisition_active
    assert p._time_uncertainty_hold_events[-1]['kind']=='steering_reacquired'
    assert p._time_uncertainty_hold_events[-1]['full_planning_validation']


def test_post_hold_live_traffic_rejection_stops_without_terminal_block():
    p=object.__new__(DynamicPlanner)
    p.state='AVOID_HOLD';p.dynamic_debug={}
    p._time_uncertainty_hold_active=False
    p._time_uncertainty_hold_session='session-a'
    p._time_uncertainty_hold_source_ns=103
    p._time_uncertainty_validation_sources=[101,102,103]
    p._time_uncertainty_hold_events=[]
    p._time_uncertainty_reacquisition_active=True
    p._result=lambda points,speed_cap:{'points':points,'speed_cap':speed_cap}
    result=p._live_traffic_reacquisition_hold_result(
        ((0.,0.),(1.,0.)),{'ready':False,
            'reason':'D_PREDICTED_TRAFFIC_CONFLICT'})
    assert result['speed_cap']==0.
    assert result['reason']=='D_LIVE_TRAFFIC_REACQUISITION_HOLD'
    assert result['kinematic_time_hold']
    assert p.state=='AVOID_HOLD'
    assert p._time_uncertainty_reacquisition_active
    assert not p.dynamic_debug['tracking_reacquisition'][
        'live_prediction_ready']


def test_missed_track_stale_closes_motion_without_terminal_block():
    p=object.__new__(DynamicPlanner)
    p.state='AVOID_ENTRY';p.dynamic_debug={}
    p._result=lambda points,speed_cap:{'points':points,'speed_cap':speed_cap,
        'blocked':False,'state':p.state}
    path=((0.,0.),(1.,.2))
    result=p._live_traffic_stale_hold_result(path,dict(
        ready=False,reason='D_TRAFFIC_TRACK_STALE',track=3))
    assert result['speed_cap']==0. and result['points']==path
    assert not result['blocked'] and p.state=='AVOID_ENTRY'
    assert result['reason']=='D_LIVE_TRAFFIC_TRACK_STALE_HOLD'
    assert result['live_traffic_stale_hold']
    proof=p.dynamic_debug['traffic_stale_hold']
    assert proof['source_freshness_limit_unchanged_s']==.6
    assert proof['full_live_validation_required_for_release']


@pytest.mark.parametrize('state',['AVOID_ENTRY','AVOID_HOLD'])
def test_phase_f_lead_conflict_reproves_only_bounded_measured_speed(
        monkeypatch,state):
    p=object.__new__(DynamicPlanner)
    p.state=state;p.dynamic={'lead_id':2};p.dynamic_debug={}
    p.mixed_traffic_normal_enabled=True;p.body=object();calls=[]
    def ready(path,pose,speed,tracks,body,**options):
        calls.append((speed,options))
        return {'ready':True,'reason':'D_TIMED_WINDOW_CLEAR'}
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.assess',ready)
    risk={'ready':False,'reason':'D_PREDICTED_TRAFFIC_CONFLICT',
        'track':2,'time_s':1.9,'gap_m':0.}

    adapted,cap,hold=p._phase_f_adaptive_live_prediction(
        ((0.,0.),(30.,0.)),(0.,0.,0.),30.,[{'id':2}],
        {'now_ns':10,'source_ns':9,'minimum_speed_kmh':12.,
         'horizon_s':2.,'margin_m':.4},risk,12.)

    assert adapted['ready'] and cap==13.5 and not hold
    assert calls[0][0]==13.5
    assert calls[0][1]['minimum_speed_kmh']==12.
    proof=p.dynamic_debug['phase_f_live_lead_speed_adaptation']
    assert proof['same_source_and_horizon']
    assert proof['collision_margin_unchanged']


@pytest.mark.parametrize('state',['AVOID_ENTRY','AVOID_HOLD'])
def test_phase_f_unresolved_lead_conflict_holds_without_terminal_block(
        monkeypatch,state):
    p=object.__new__(DynamicPlanner)
    p.state=state;p.dynamic={'lead_id':2};p.dynamic_debug={}
    p.mixed_traffic_normal_enabled=True;p.body=object()
    p._result=lambda points,speed_cap:{'points':points,
        'speed_cap':speed_cap,'blocked':False,'state':p.state}
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.assess',
        lambda *args,**kwargs:{'ready':False,
            'reason':'D_PREDICTED_TRAFFIC_CONFLICT','track':2,
            'time_s':1.8,'gap_m':0.})
    risk={'ready':False,'reason':'D_PREDICTED_TRAFFIC_CONFLICT',
        'track':2,'time_s':1.9,'gap_m':0.}
    _,cap,hold=p._phase_f_adaptive_live_prediction(
        ((0.,0.),(30.,0.)),(0.,0.,0.),30.,[{'id':2}],
        {'now_ns':10,'source_ns':9,'minimum_speed_kmh':20.,
         'horizon_s':2.,'margin_m':.4},risk,20.)
    assert cap is None and hold
    result=p._live_traffic_conflict_hold_result(((0.,0.),(30.,0.)),risk)
    assert result['speed_cap']==0. and not result['blocked']
    assert result['live_traffic_conflict_hold']
    assert p.state==state
    proof=p.dynamic_debug['traffic_conflict_hold']
    assert proof['source_freshness_limit_unchanged_s']==.6
    assert proof['full_live_validation_required_for_release']


def test_phase_f_admission_selects_highest_proven_conflict_entry_cap(
        monkeypatch):
    p=object.__new__(DynamicPlanner)
    p.dynamic_debug={};p.mixed_traffic_normal_enabled=True;p.body=object()
    p._entry_speed=lambda:30.;p._phase_f_longitudinal_recovery=None
    captured=[]
    p._set_phase_f_longitudinal_recovery=lambda *args,**kwargs: \
        captured.append((args,kwargs))
    def assess_candidate(path,pose,speed,tracks,body,**options):
        return {'ready':speed<=25.,'reason':(
            'D_TIMED_WINDOW_CLEAR' if speed<=25. else
            'D_PREDICTED_TRAFFIC_CONFLICT')}
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.planner.assess',assess_candidate)
    proposal={};dynamic={'points':((0.,0.),(80.,0.))}
    lead={'track':{'id':2}}
    selected=p._phase_f_adaptive_entry_command(
        proposal,dynamic,(0.,0.,0.),[{'id':2}],
        {'now_ns':10,'source_ns':9,'minimum_speed_kmh':30.,
         'horizon_s':2.3,'margin_m':.4},
        {'ready':False,'reason':'D_PREDICTED_TRAFFIC_CONFLICT',
         'track':2},30.,lead,{'tracker_session_id':'s'})
    assert selected==25.
    assert proposal['adaptive_entry_command_speed_kmh']==25.
    assert dynamic['adaptive_entry_command_speed_kmh']==25.
    proof=p.dynamic_debug['phase_f_adaptive_entry_command']
    assert proof['selected_speed_kmh']==25.
    assert not proof['lateral_permission'] and not proof['entry_permission']
    assert captured[0][0][2]==25.


def test_non_recovery_tracking_error_keeps_original_terminal_result():
    p=object.__new__(DynamicPlanner)
    p.config=SimpleNamespace(avoid_speed_kmh=20.,tracking_limit_m=.15)
    p._time_uncertainty_reacquisition_active=False
    p._time_uncertainty_hold_events=[];p.dynamic_debug={}
    p._dynamic_rollout=lambda *a,**k:'TRACKING_ERROR'
    assert p._validate_live_rollout((),(),0.,0.,())==('TRACKING_ERROR',None)
