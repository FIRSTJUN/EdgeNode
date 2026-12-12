"""R8 identity ambiguity is an atomic STOP contract, never motion evidence."""
from copy import deepcopy
from pathlib import Path as FilePath
from types import MethodType,SimpleNamespace
import json
import sys
import threading
import time

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import pytest
from std_msgs.msg import Float32,String

from edgenode_dynamic_overtake.identity_hold import (
    BASIS,EVIDENCE_KIND,FLAG_KEY,IdentityHoldOutputs,IdentityHoldState,
    active_maneuver,derive_identity_flag,health_identity_matches,
    validate_identity_flag)
from edgenode_dynamic_overtake.node import DynamicPlanningNode
from edgenode_dynamic_overtake.paired_scene import pair_frame
from edgenode_dynamic_overtake.provenance import implementation_sha256
from edgenode_dynamic_overtake.queued_source import NormalOutputs
from edgenode_dynamic_overtake.stop_output import StopBeforeEmptyPathPublisher
from edgenode_dynamic_overtake.tracking_node import TaggedPublisher
from edgenode_planning.planning_node import PlanningNode


SOURCE=9_151_000_000


def _digest(number):
    return f'{number:064x}'


def _component(kind,count,start):
    return dict(sensor_kind=kind,frame_source_ns=SOURCE,
        frame_status_state='READY_OBSTACLES',
        frame_session_id='a'*32,frame_status_seq=91,frame_seq=51,
        frame_obstacle_digest=_digest(100 if kind=='main' else 200),
        object_index=0,footprint_indices=list(range(count)),piece_count=count,
        piece_sha256=[_digest(start+i) for i in range(count)])


def evidence():
    return dict(source_ns=SOURCE,kind=EVIDENCE_KIND,ambiguity_basis=BASIS,
        identity_ambiguous_stop_required=True,
        identity_ambiguity_is_not_motion_permission=True,
        previous_process_conditioned=True,
        current_prediction_conditioned=False,
        previous_conditioned_to_current_unconditioned_one_source_transition=True,
        current_prediction_covariance_used_without_modification=True,
        unique_mature_moving_owner=1,
        owner_metadata_remains_unowned=True,
        covariance_and_state_not_mutated_by_merge=True,
        covariance_update_count=1,
        all_raw_collision_parts_preserved=True,
        merged_model_dimensions_never_shrink_common_spans=True,
        exact_cross_sensor_provenance=dict(
            basis='D_EXACT_SOURCE_COMPONENT_PROVENANCE_V1',
            main_and_roof_sources_equal_tracking_source=True,
            component_cardinality=2,main_component_cardinality=1,
            roof_front_component_cardinality=1,
            roof_rear_component_cardinality=0,
            prejoined_or_mixed_component_cardinality=0,
            shared_exact_piece_count=0,total_raw_piece_count=7,
            components=[_component('main',3,1),
                        _component('roof_front',4,4)]))


def owner_track(source=SOURCE,identifier=1,motion='MOVING'):
    return dict(id=identifier,motion=motion,observed_ns=source,
        state_source_ns=source,missed=False,road_motion_conditioned=True,
        usable=True)


def ambiguous_snapshot():
    value=dict(source_stamp_ns=SOURCE,tracker_session_id='session',ready=True,
        published_ns=SOURCE+1,implementation_sha256=implementation_sha256(),
        tracks=[owner_track()],source_support_association=dict(
            basis='SOURCE_SUPPORT_ASSOCIATION_V1',merged_views=[evidence()],
            contained_parts=[],raw_collision_solids_unchanged=True))
    value[FLAG_KEY]=derive_identity_flag(value)
    return value


def clean_snapshot(source,tracks=None):
    return dict(source_stamp_ns=source,ready=True,
        tracks=[owner_track(source)] if tracks is None else tracks,
        source_support_association=dict(merged_views=[]))


def test_exact_evidence_generates_one_same_source_top_level_flag():
    value=ambiguous_snapshot();flag=validate_identity_flag(value,SOURCE)
    assert flag==dict(source_ns=SOURCE,basis=BASIS,stop_required=True,
        evidence_kind=EVIDENCE_KIND,source_association_evidence_index=0)
    assert flag is not value[FLAG_KEY]


def test_false_nonidentity_duplicate_marker_does_not_claim_identity_hold():
    value=clean_snapshot(SOURCE)
    value['source_support_association']['merged_views']=[dict(
        kind='UNIQUE_TEMPORALLY_OVERLAPPING_CURVED_CROSS_SENSOR_SURFACE_V1',
        identity_ambiguous_stop_required=False,
        all_raw_collision_parts_preserved=True)]
    assert derive_identity_flag(value) is None
    value['source_support_association']['merged_views'][0][
        'identity_ambiguous_stop_required']=True
    with pytest.raises(ValueError,match='D_IDENTITY_EVIDENCE_KIND'):
        derive_identity_flag(value)


@pytest.mark.parametrize('mutation',[
    'missing_flag','wrong_flag_source','conditioned','piece_overlap',
    'wrong_main_count','wrong_total','wrong_component_order','wrong_basis',
])
def test_malformed_or_mismatched_evidence_never_becomes_clean(mutation):
    value=ambiguous_snapshot()
    if mutation=='missing_flag':del value[FLAG_KEY]
    if mutation=='wrong_flag_source':value[FLAG_KEY]['source_ns']+=1
    if mutation=='conditioned':
        value['source_support_association']['merged_views'][0]['current_prediction_conditioned']=True
    provenance=value['source_support_association']['merged_views'][0]['exact_cross_sensor_provenance']
    if mutation=='piece_overlap':
        provenance['components'][1]['piece_sha256'][0]=provenance['components'][0]['piece_sha256'][0]
    if mutation=='wrong_main_count':provenance['components'][0]['piece_count']=4
    if mutation=='wrong_total':provenance['total_raw_piece_count']=8
    if mutation=='wrong_component_order':provenance['components'].reverse()
    if mutation=='wrong_basis':provenance['basis']='UNVERIFIED'
    with pytest.raises(ValueError):validate_identity_flag(value,SOURCE)


def test_health_is_an_exact_copy_not_a_second_source_of_identity_truth():
    snapshot=ambiguous_snapshot()
    health={FLAG_KEY:deepcopy(snapshot[FLAG_KEY])}
    assert health_identity_matches(snapshot,health)
    health[FLAG_KEY]['source_ns']+=1
    assert not health_identity_matches(snapshot,health)
    clean=dict(source_stamp_ns=SOURCE,ready=True,tracks=[])
    assert health_identity_matches(clean,{})
    assert not health_identity_matches(clean,{FLAG_KEY:snapshot[FLAG_KEY]})


def test_tagged_producer_copies_flag_to_tracking_health_and_atomic_pair():
    emitted=[];health=[];atomic=[]
    filter_value=SimpleNamespace(source_support_association=True,
        source_association_evidence=[evidence()],source_part_associations=[],
        rear_tracking_evidence=None,process_modes={1:False},tracks={})
    original=dict(status=dict(source_stamp_ns=SOURCE,state='READY_OBSTACLES',
        session_id='a'*32,status_seq=91,frame_seq=51,
        obstacle_digest=_digest(100)),points=[],frame_id='map')
    publisher=TaggedPublisher(SimpleNamespace(publish=emitted.append),
        lambda:filter_value,lambda:{},atomic_publisher=SimpleNamespace(
            publish=atomic.append),frame_provider=lambda:original,
        health_publisher=SimpleNamespace(publish=health.append))
    message=String(data=json.dumps(dict(source_stamp_ns=SOURCE,
        tracker_session_id='session',published_ns=SOURCE+1,ready=True,
        tracks=[dict(id=1)])))
    publisher.publish(message)
    tracking=json.loads(emitted[0].data);status=json.loads(health[0].data)
    paired=json.loads(atomic[0].data)['d_tracking_snapshot']
    assert tracking[FLAG_KEY]==status[FLAG_KEY]==paired[FLAG_KEY]
    assert tracking[FLAG_KEY]['source_ns']==SOURCE
    assert paired['source_stamp_ns']==original['status']['source_stamp_ns']


def _path(count):
    value=Path();value.header.frame_id='map'
    for index in range(count):
        pose=PoseStamped();pose.pose.position.x=float(index);pose.pose.orientation.w=1.
        value.poses.append(pose)
    return value


def test_outer_gate_blocks_late_path_and_clamps_every_nonzero_or_nonfinite_speed():
    state=IdentityHoldState();events=[]
    outputs=IdentityHoldOutputs(
        SimpleNamespace(publish=lambda value:events.append(('path',value))),
        SimpleNamespace(publish=lambda value:events.append(('speed',value.data))),state)
    ready=threading.Event();go=threading.Event()
    def late_plan():
        ready.set();assert go.wait(1.)
        outputs.path.publish(_path(3));outputs.speed.publish(Float32(data=18.))
    worker=threading.Thread(target=late_plan);worker.start();assert ready.wait(1.)
    state.activate(None,'test');go.set();worker.join(1.)
    outputs.speed.publish(Float32(data=-1.))
    outputs.speed.publish(Float32(data=float('nan')))
    assert not worker.is_alive()
    assert events==[('speed',0.),('speed',0.),('speed',0.)]
    assert state.suppressed_nonempty_paths==1
    assert state.clamped_positive_speeds==3


def test_stop_zero_precedes_empty_within_existing_final_audit_window():
    events=[];owner=SimpleNamespace(_d_normal_transaction=True)
    raw_path=SimpleNamespace(publish=lambda value:events.append(
        ('path',time.monotonic_ns(),value)))
    raw_speed=SimpleNamespace(publish=lambda value:events.append(
        ('speed',time.monotonic_ns(),value.data)))
    normal=NormalOutputs(StopBeforeEmptyPathPublisher(raw_path,raw_speed),
                         raw_speed,owner)
    state=IdentityHoldState();outer=IdentityHoldOutputs(normal.path,normal.speed,state)
    normal.path.publish(_path(3));state.activate(None,'test');normal.discard()
    outer.speed.publish(Float32(data=0.));outer.path.publish(_path(0))
    path_event=next(row for row in events if row[0]=='path')
    zero_events=[row for row in events if row[0]=='speed' and row[2]==0.]
    assert zero_events and zero_events[-1][1]<=path_event[1]
    assert path_event[1]-zero_events[-1][1]<=20_000_000
    sys.path.insert(0,str(FilePath(__file__).resolve().parents[4]/'tools'))
    from s4_final_mission_audit import unexpected_empty_stamps
    assert not unexpected_empty_stamps([(path_event[1],True)],
        [row[1] for row in zero_events])


def test_three_contiguous_clean_owner_sources_and_250ms_only_enter_validation():
    state=IdentityHoldState();state.activate(ambiguous_snapshot()[FLAG_KEY],
        'test',expected_owner_id=1)
    assert not state.observe_clean(SOURCE+100_000_000,
        clean_snapshot(SOURCE+100_000_000),stationary=True,steady_ns=0)
    assert not state.observe_clean(SOURCE+230_000_000,
        clean_snapshot(SOURCE+230_000_000),stationary=True,steady_ns=130_000_000)
    assert state.observe_clean(SOURCE+360_000_000,
        clean_snapshot(SOURCE+360_000_000),stationary=True,steady_ns=260_000_000)
    assert not state.active and state.validation_required
    assert state.publication_blocked
    assert state.finish_validation() and not state.publication_blocked


def test_first_clean_must_be_contiguous_with_the_ambiguity_source():
    state=IdentityHoldState();state.activate(ambiguous_snapshot()[FLAG_KEY],
        'test',expected_owner_id=1)
    source=SOURCE+500_000_000
    assert not state.observe_clean(source,clean_snapshot(source),
        stationary=True,steady_ns=100_000_000)
    assert state.active and state.terminal and state.restart_required
    assert state.clean_count==0


def test_id2_unknown_then_moving_is_restart_only_and_never_auto_validates():
    state=IdentityHoldState();state.activate(ambiguous_snapshot()[FLAG_KEY],
        'test',expected_owner_id=1)
    source=SOURCE+100_000_000
    split=[owner_track(source),owner_track(source,2,'UNKNOWN')]
    assert not state.observe_clean(source,clean_snapshot(source,split),
        stationary=True,steady_ns=0)
    assert state.terminal and state.restart_required and state.active
    for index in range(1,5):
        stamp=source+index*100_000_000
        tracks=([owner_track(stamp),owner_track(stamp,2,'MOVING')]
                if index==1 else [owner_track(stamp)])
        assert not state.observe_clean(stamp,clean_snapshot(stamp,tracks),
            stationary=True,steady_ns=index*100_000_000)
    assert state.active and state.clean_count==0
    assert not state.validation_required and not state.recovery_ready
    assert not state.release_terminal_for_reset() and not state.finish_validation()


@pytest.mark.parametrize('change',[
    dict(missed=True),dict(road_motion_conditioned=False),dict(usable=False),
    dict(motion='UNKNOWN'),dict(observed_ns=SOURCE),dict(state_source_ns=SOURCE),
])
def test_stale_unconditioned_missed_or_unknown_owner_is_not_clean(change):
    state=IdentityHoldState();state.activate(ambiguous_snapshot()[FLAG_KEY],
        'test',expected_owner_id=1)
    source=SOURCE+100_000_000
    track=owner_track(source);track.update(change)
    assert not state.observe_clean(source,clean_snapshot(source,[track]),
        stationary=True,steady_ns=100_000_000)
    assert state.active and state.clean_count==0


@pytest.mark.parametrize('planner_state,terminal',[
    ('NORMAL',False),('AVOID_ENTRY',True),('AVOID_HOLD',True),
    ('RETURN',True),('BLOCKED',True)])
def test_only_actual_active_fsm_states_are_terminal(planner_state,terminal):
    planner=SimpleNamespace(state=planner_state,dynamic=object())
    assert active_maneuver(planner) is terminal


class _Clock:
    def __init__(self,ns=SOURCE+10_000_000):self.ns=ns
    def now(self):
        ns=self.ns
        return SimpleNamespace(nanoseconds=ns,to_msg=lambda:Time(
            sec=ns//1_000_000_000,nanosec=ns%1_000_000_000))


def _fake_node(state='NORMAL'):
    events=[];diagnostics=[]
    node=SimpleNamespace(_d_identity_hold=IdentityHoldState(),
        _d_normal_transaction=True,_d_pending_original=object(),
        _d_follow_before_optional=True,_d_source_wakeup=None,
        _d_timing_trace=None,d_snapshot_wire_format='json',
        _coherent_snapshot={},traffic={},latest_speed_kmh=0.,
        latest_pose_stamp_ns=SOURCE,_sensor_resume_validation=False,
        _validation_pending_stamp_ns=None,_validation_fresh_stamps=set())
    planner=SimpleNamespace(state=state,dynamic=object(),reason='',
        _proposal_generation=0,_proposal_future=None,
        _clear_proposed_selection=lambda:None,
        _result=lambda:dict(state=state,stage=state,blocked=False,
            points=[(0.,0.,0.)],reason='',active=state!='NORMAL'))
    node.avoidance_planner=planner;node.get_clock=lambda:_Clock()
    node.publish_avoidance=diagnostics.append
    raw_path=SimpleNamespace(publish=lambda value:events.append(
        ('path',time.monotonic_ns(),value)))
    raw_speed=SimpleNamespace(publish=lambda value:events.append(
        ('speed',time.monotonic_ns(),value.data)))
    stop=StopBeforeEmptyPathPublisher(raw_path,raw_speed)
    normal=NormalOutputs(stop,raw_speed,node);node._d_normal_outputs=normal
    outer=IdentityHoldOutputs(normal.path,normal.speed,node._d_identity_hold)
    node.local_path_pub=outer.path;node.target_speed_pub=outer.speed
    node.stop_for_sensor=lambda reason:events.append(('sensor_stop',0,reason))
    def stop_for_safety(reason):
        planner.state='BLOCKED';planner.reason=reason
        node.target_speed_pub.publish(Float32(data=0.))
        node.local_path_pub.publish(_path(0))
        return dict(planner._result(),state='BLOCKED',stage='BLOCKED',
                    blocked=True,points=(),reason=reason)
    node.stop_for_safety=stop_for_safety
    for name in ('_cancel_identity_work_locked','_identity_hold_result_locked',
            '_activate_identity_hold','_repeat_identity_hold',
            '_advance_identity_recovery'):
        setattr(node,name,MethodType(getattr(DynamicPlanningNode,name),node))
    node._events=events;node._diagnostics=diagnostics
    return node


def _original_frame():
    return dict(status=dict(source_stamp_ns=SOURCE,state='READY_OBSTACLES',
        session_id='a'*32,status_seq=91,frame_seq=51,
        obstacle_digest=_digest(100)),points=[],frame_id='map')


def test_sensor_callback_installs_normal_hold_and_stop_before_base_admission(monkeypatch):
    node=_fake_node('NORMAL');pending=_path(3)
    node._d_normal_outputs.path.publish(pending)
    assert node._d_normal_outputs.pending is pending and not node._events
    original=_original_frame();selected=ambiguous_snapshot();admitted=[]
    def base_callback(owner,message):
        assert owner._d_identity_hold.active
        assert owner._d_normal_outputs.pending is None
        path_index=next(i for i,row in enumerate(owner._events) if row[0]=='path')
        assert any(row[0]=='speed' and row[2]==0.
                   for row in owner._events[:path_index])
        admitted.append(json.loads(message.data))
    monkeypatch.setattr(PlanningNode,'sensor_frame_callback',base_callback)
    DynamicPlanningNode.sensor_frame_callback(node,String(
        data=json.dumps(pair_frame(original,selected))))
    assert admitted==[original]
    # A prepared NORMAL target is still NORMAL, not a terminal active episode.
    assert node.avoidance_planner.state=='NORMAL'
    assert node._diagnostics[-1]['state']=='IDENTITY_HOLD'
    assert node._diagnostics[-1]['nonterminal_identity_hold'] is True


def test_malformed_atomic_flag_is_terminal_even_in_normal_and_late_output_stays_blocked(monkeypatch):
    node=_fake_node('NORMAL');selected=ambiguous_snapshot()
    selected[FLAG_KEY]['source_ns']+=1
    monkeypatch.setattr(PlanningNode,'sensor_frame_callback',lambda self,msg:None)
    DynamicPlanningNode.sensor_frame_callback(node,String(
        data=json.dumps(dict(_original_frame(),d_tracking_snapshot=selected))))
    assert node.avoidance_planner.state=='BLOCKED'
    assert node._d_identity_hold.restart_required
    before=len(node._events)
    node.local_path_pub.publish(_path(3))
    node.target_speed_pub.publish(Float32(data=18.))
    assert not any(row[0]=='path' and row[2].poses for row in node._events[before:])
    assert node._events[-1][0:3:2]==('speed',0.)


def test_identity_health_mismatch_is_terminal_in_normal():
    node=_fake_node('NORMAL');node._d_input_lock=threading.RLock()
    node._d_health_ns=0;node._coherent_snapshot=ambiguous_snapshot()
    node.traffic=node._coherent_snapshot
    status=_original_frame()['status']
    node.sensor_guard=SimpleNamespace(matched=[status])
    health=dict(source_stamp_ns=SOURCE,tracker_session_id='session',
        published_ns=SOURCE+2,ready=True,implementation_sha256=implementation_sha256(),
        main_observation_digest=status['obstacle_digest'],
        **{FLAG_KEY:dict(node._coherent_snapshot[FLAG_KEY],source_ns=SOURCE+1)})
    DynamicPlanningNode.tracks(node,String(data=json.dumps(health)))
    assert node.avoidance_planner.state=='BLOCKED'
    assert node._d_identity_hold.restart_required
    assert node._diagnostics[-1]['reason']=='D_IDENTITY_HEALTH_MISMATCH'


def test_newer_flagged_health_waits_for_its_cross_topic_atomic_snapshot():
    node=_fake_node('NORMAL');node._d_input_lock=threading.RLock()
    node._d_health_ns=0
    node._coherent_snapshot=dict(source_stamp_ns=SOURCE-100_000_000,
        tracker_session_id='session',ready=True,tracks=[])
    node.traffic=node._coherent_snapshot
    node.sensor_guard=SimpleNamespace(matched=[dict(
        source_stamp_ns=SOURCE-100_000_000,obstacle_digest=_digest(99))])
    health=dict(source_stamp_ns=SOURCE,tracker_session_id='session',
        published_ns=SOURCE+2,ready=True,implementation_sha256=implementation_sha256(),
        main_observation_digest=_digest(100),
        **{FLAG_KEY:ambiguous_snapshot()[FLAG_KEY]})
    DynamicPlanningNode.tracks(node,String(data=json.dumps(health)))
    assert node.avoidance_planner.state=='NORMAL'
    assert not node._d_identity_hold.active


@pytest.mark.parametrize('state',['AVOID_ENTRY','AVOID_HOLD','RETURN'])
def test_ambiguity_during_active_maneuver_uses_latched_safety_stop(state):
    node=_fake_node(state)
    node._activate_identity_hold(ambiguous_snapshot()[FLAG_KEY],'test',
                                 ambiguous_snapshot())
    assert node.avoidance_planner.state=='BLOCKED'
    assert node._d_identity_hold.active and node._d_identity_hold.terminal
    assert node._diagnostics[-1]['state']=='BLOCKED'


def test_repeated_normal_ambiguity_never_enters_or_blocks_the_planner_fsm():
    node=_fake_node('NORMAL')
    for _ in range(3):
        node._activate_identity_hold(ambiguous_snapshot()[FLAG_KEY],'test',
                                     ambiguous_snapshot())
    assert node.avoidance_planner.state=='NORMAL'
    assert node._d_identity_hold.active and not node._d_identity_hold.terminal
    assert {row['state'] for row in node._diagnostics}=={'IDENTITY_HOLD'}


def test_plan_repeats_hold_immediately_after_drains_before_any_cpu_defer(monkeypatch):
    node=SimpleNamespace(_d_waiting_for_validation_source=True,
        _d_identity_hold=IdentityHoldState(),drain_d_inputs=lambda:None,
        _repeat_identity_hold=lambda:'identity-stop')
    node._d_identity_hold.activate(None,'test')
    monkeypatch.setattr(PlanningNode,'drain_atomic_vehicle_state',lambda self:None)
    monkeypatch.setattr(PlanningNode,'drain_atomic_sensor',lambda self:None)
    assert DynamicPlanningNode.plan_with_deadline(node)=='identity-stop'
    assert node._d_waiting_for_validation_source is False


def test_recovery_requires_fresh_actual_ego_ack_not_a_stale_zero():
    node=_fake_node('NORMAL')
    node._d_identity_hold.activate(ambiguous_snapshot()[FLAG_KEY],'test',
                                   expected_owner_id=1)
    source=SOURCE+100_000_000;now=source+20_000_000
    node.get_clock=lambda:_Clock(now)
    node.sensor_guard=SimpleNamespace(matched=[dict(source_stamp_ns=source)],
        timeout_ns=600_000_000,reason=lambda stamp:'')
    node._use_ego_status=True;node.latest_speed_kmh=0.
    node._ego_status_received_ns=now-700_000_000
    node._advance_identity_recovery(clean_snapshot(source))
    assert node._d_identity_hold.clean_count==0
    node._ego_status_received_ns=now;node.latest_speed_kmh=1.
    node._advance_identity_recovery(clean_snapshot(source))
    assert node._d_identity_hold.clean_count==0
    node.latest_speed_kmh=.1
    node._advance_identity_recovery(clean_snapshot(source))
    assert node._d_identity_hold.clean_count==1


def test_extra_identity_during_recovery_immediately_latches_planner_blocked():
    node=_fake_node('NORMAL')
    node._d_identity_hold.activate(ambiguous_snapshot()[FLAG_KEY],'test',
                                   expected_owner_id=1)
    source=SOURCE+100_000_000;now=source+20_000_000
    node.get_clock=lambda:_Clock(now)
    node.sensor_guard=SimpleNamespace(matched=[dict(source_stamp_ns=source)],
        timeout_ns=600_000_000,reason=lambda stamp:'')
    tracks=[owner_track(source),owner_track(source,2,'UNKNOWN')]
    node._advance_identity_recovery(clean_snapshot(source,tracks))
    assert node.avoidance_planner.state=='BLOCKED'
    assert node._d_identity_hold.restart_required
    assert node._diagnostics[-1]['reason']=='D_IDENTITY_EXTRA_TRACK_LATCHED'
