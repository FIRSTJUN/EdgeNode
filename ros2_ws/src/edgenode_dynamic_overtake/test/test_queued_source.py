"""Expired work cannot borrow age, swallow faults, or renew a published path."""
import copy
import json
import threading
from types import SimpleNamespace
import pytest
from std_msgs.msg import String
from edgenode_dynamic_overtake.queued_source import (contiguous_original,
    original_identity,ObservedPathPublisher)
from edgenode_dynamic_overtake.node import DynamicPlanningNode
from edgenode_dynamic_overtake.deadline import PlanningTransactionDeferred
from edgenode_planning.planning_node import PlanningNode

OLD=9_390_000_000
NOW=10_000_000_000


def frame():
    return dict(schema_version=1,frame_id='map',points=[[0.,0.]]*8,
                status=dict(source_stamp_ns=9_520_000_000,session_id='session',
                           state='READY_OBSTACLES',frame_received_ns=9_650_000_000,
                           published_ns=9_700_000_000,cluster_count=1),
                d_tracking_snapshot=dict(ready=True,source_stamp_ns=9_520_000_000,implementation_sha256='fp'))


def eligible(value):
    return contiguous_original(String(data=json.dumps(value)),wire_format='json',source_ns=OLD,
                               session='session',now_ns=NOW,fingerprint='fp')


def test_contiguous_fresh_original_qualifies_only_for_cancellation_not_motion():
    value=frame();before=copy.deepcopy(value)
    assert eligible(value) and value==before


def test_original_ready_empty_is_supported_without_inventing_a_new_ready_state():
    value=frame();value['status']['state']='READY_EMPTY'
    value['status']['cluster_count']=0;value['points']=[]
    assert eligible(value)
    value['status']['state']='READY_CLEAR'
    assert not eligible(value)


def test_latest_fresh_source_can_skip_expired_history_for_cancellation_only():
    value=frame();new=9_991_000_000
    value['status']['source_stamp_ns']=new
    value['status']['frame_received_ns']=new
    value['status']['published_ns']=new
    value['d_tracking_snapshot']['source_stamp_ns']=new
    assert eligible(value)


def test_separate_latest_raw_frame_qualifies_without_tracking_permission():
    value=frame();del value['d_tracking_snapshot']
    assert eligible(value)


def test_original_identity_is_ordering_only_and_malformed_is_not_hidden():
    message=String(data=json.dumps(frame()))
    assert original_identity(message,wire_format='json')==(
        frame()['status']['source_stamp_ns'],'session')
    assert original_identity(String(data='{'),wire_format='json') is None


@pytest.mark.parametrize('case',['duplicate','out_of_order','old','future','producer','status','session','fault','tracking_fault','fingerprint','missing'])
def test_faults_stale_and_changed_identity_never_qualify(case):
    value=frame();status=value['status'];tracks=value['d_tracking_snapshot']
    if case=='duplicate':status['source_stamp_ns']=OLD;tracks['source_stamp_ns']=OLD
    if case=='out_of_order':status['source_stamp_ns']=OLD-1;tracks['source_stamp_ns']=OLD-1
    if case=='old':status['source_stamp_ns']=9_399_000_000;tracks['source_stamp_ns']=status['source_stamp_ns']
    if case=='future':status['source_stamp_ns']=NOW+1;tracks['source_stamp_ns']=status['source_stamp_ns']
    if case=='producer':status['frame_received_ns']=9_399_000_000
    if case=='status':status['published_ns']=9_399_000_000
    if case=='session':status['session_id']='different'
    if case=='fault':status['state']='PROCESSING_ERROR'
    if case=='tracking_fault':tracks['ready']=False
    if case=='fingerprint':tracks['implementation_sha256']='different'
    if case=='missing':del value['status']
    assert not eligible(value)


class Handle:
    def __init__(self,message):self.message=message;self.takes=0
    def __enter__(self):return self
    def __exit__(self,*args):return False
    def take_message(self,*args):self.takes+=1;return (self.message,{}) if self.message is not None else None


def owner(monkeypatch,message):
    monkeypatch.setattr(PlanningNode,'sensor_reason',lambda self,now:'SENSOR_SOURCE_STALE')
    monkeypatch.setattr('edgenode_dynamic_overtake.node.implementation_sha256',lambda:'fp')
    received=[];handle=Handle(message)
    value=SimpleNamespace(_d_cancel_queued_original=True,_d_normal_transaction=True,
                          _d_transaction_path_published=False,_d_pending_original=None,
                          avoidance_planner=SimpleNamespace(state='NORMAL',dynamic=None),
                          sensor_status_sub=SimpleNamespace(handle=handle,msg_type=String,raw=False),
                          sensor_guard=SimpleNamespace(matched=[dict(source_stamp_ns=OLD,session_id='session')]),
                          d_snapshot_wire_format='json',sensor_frame_callback=received.append,
                          stop_for_sensor=received.append,
                          get_clock=lambda:SimpleNamespace(
                              now=lambda:SimpleNamespace(nanoseconds=NOW)))
    value._take_latest_d_raw_sensor_frame=lambda:\
        DynamicPlanningNode._take_latest_d_raw_sensor_frame(value)
    return value,handle,received


def test_actual_adapter_discards_expired_result_before_queued_message_is_admitted(monkeypatch):
    message=String(data=json.dumps(frame()));value,handle,received=owner(monkeypatch,message)
    with pytest.raises(PlanningTransactionDeferred,match='D_EXPIRED_NORMAL_CANCEL_FOR_QUEUED_ORIGINAL'):
        DynamicPlanningNode.sensor_reason(value,NOW)
    assert value._d_pending_original is message and handle.takes==1 and received==[]


def test_transport_mailbox_keeps_latest_until_serialized_drain():
    first=String(data='first');latest=String(data='latest');received=[]
    value=SimpleNamespace(
        _d_raw_sensor_inbox_lock=threading.Lock(),
        _d_raw_sensor_inbox=None,
        _d_raw_sensor_inbox_received=0,
        _d_raw_sensor_inbox_replaced=0,
        _sensor_inbox_frames=0,
        get_clock=lambda:SimpleNamespace(
            now=lambda:SimpleNamespace(nanoseconds=NOW)),
        sensor_frame_callback=received.append,
        d_snapshot_wire_format='json',sensor_guard=None)
    value._take_d_raw_sensor_inbox=lambda:\
        DynamicPlanningNode._take_d_raw_sensor_inbox(value)
    value._take_latest_d_raw_sensor_frame=lambda:\
        DynamicPlanningNode._take_latest_d_raw_sensor_frame(value)
    DynamicPlanningNode._queue_raw_sensor_frame(value,first)
    DynamicPlanningNode._queue_raw_sensor_frame(value,latest)
    assert value._d_raw_sensor_inbox_received==2
    assert value._d_raw_sensor_inbox_replaced==1 and received==[]
    DynamicPlanningNode._drain_external_atomic_sensor_inbox(value)
    assert received==[latest] and value._sensor_inbox_frames==1
    assert value._d_raw_sensor_inbox is None


def test_serialized_drain_takes_dds_when_gil_delayed_mailbox():
    latest=String(data='latest');received=[];handle=Handle(latest)
    value=SimpleNamespace(
        _d_raw_sensor_inbox_lock=threading.Lock(),
        _d_raw_sensor_inbox=None,
        _sensor_inbox_frames=0,
        sensor_status_sub=SimpleNamespace(
            handle=handle,msg_type=String,raw=False),
        get_clock=lambda:SimpleNamespace(
            now=lambda:SimpleNamespace(nanoseconds=NOW)),
        sensor_frame_callback=received.append,
        stop_for_sensor=received.append,
        d_snapshot_wire_format='json',sensor_guard=None)
    value._take_d_raw_sensor_inbox=lambda:\
        DynamicPlanningNode._take_d_raw_sensor_inbox(value)
    value._take_latest_d_raw_sensor_frame=lambda:\
        DynamicPlanningNode._take_latest_d_raw_sensor_frame(value)
    DynamicPlanningNode._drain_external_atomic_sensor_inbox(value)
    assert received==[latest] and handle.takes==1
    assert value._sensor_inbox_frames==1


def test_latest_selector_prefers_newer_dds_over_delayed_mailbox():
    older=frame();newer=copy.deepcopy(older)
    new_source=9_800_000_000
    for key in ('source_stamp_ns','frame_received_ns','published_ns'):
        newer['status'][key]=new_source
    newer['d_tracking_snapshot']['source_stamp_ns']=new_source
    older_message=String(data=json.dumps(older))
    newer_message=String(data=json.dumps(newer));handle=Handle(newer_message)
    value=SimpleNamespace(
        _take_d_raw_sensor_inbox=lambda:(older_message,NOW),
        sensor_status_sub=SimpleNamespace(
            handle=handle,msg_type=String,raw=False),
        sensor_guard=SimpleNamespace(matched=[dict(
            source_stamp_ns=OLD,session_id='session')]),
        d_snapshot_wire_format='json')
    selected,error=DynamicPlanningNode._take_latest_d_raw_sensor_frame(value)
    assert not error and selected is newer_message and handle.takes==1


def test_latest_selector_drops_callback_row_superseded_by_current_guard():
    older=String(data=json.dumps(frame()));handle=Handle(None)
    value=SimpleNamespace(
        _take_d_raw_sensor_inbox=lambda:(older,NOW),
        sensor_status_sub=SimpleNamespace(
            handle=handle,msg_type=String,raw=False),
        sensor_guard=SimpleNamespace(matched=[dict(
            source_stamp_ns=9_800_000_000,session_id='session')]),
        d_snapshot_wire_format='json')
    selected,error=DynamicPlanningNode._take_latest_d_raw_sensor_frame(value)
    assert selected is None and not error and handle.takes==1


def test_expired_transaction_uses_mailbox_without_second_dds_take(monkeypatch):
    message=String(data=json.dumps(frame()));value,handle,received=owner(
        monkeypatch,None)
    queued=[(message,NOW)]
    value._take_d_raw_sensor_inbox=lambda:queued.pop() if queued else None
    with pytest.raises(PlanningTransactionDeferred,
            match='D_EXPIRED_NORMAL_CANCEL_FOR_QUEUED_ORIGINAL'):
        DynamicPlanningNode.sensor_reason(value,NOW)
    assert value._d_pending_original is message
    assert handle.takes==1 and received==[]


def test_expired_transaction_takes_dds_when_gil_delayed_mailbox(monkeypatch):
    message=String(data=json.dumps(frame()));value,handle,received=owner(
        monkeypatch,message)
    value._take_d_raw_sensor_inbox=lambda:None
    with pytest.raises(PlanningTransactionDeferred,
            match='D_EXPIRED_NORMAL_CANCEL_FOR_QUEUED_ORIGINAL'):
        DynamicPlanningNode.sensor_reason(value,NOW)
    assert value._d_pending_original is message
    assert handle.takes==1 and received==[]


def test_real_guard_input_timeout_precedes_source_stale_at_recorded_r6_boundary(monkeypatch):
    from edgenode_planning.sensor_readiness import SensorReadiness,footprint_digest
    now=1795372172679220478;source=1795372172025000000
    receipt=now-262761566;steady=[receipt]
    guard=SensorReadiness(steady_time_ns=lambda:steady[0])
    def status(stamp,seq,received,published):
        return dict(schema_version=1,clock='ros',session_id='a'*32,
                    status_seq=seq,frame_seq=seq,fault_seq=0,state='READY_EMPTY',
                    source_stamp_ns=stamp,frame_received_ns=received,published_ns=published,
                    cluster_count=0,obstacle_digest=footprint_digest('map',stamp,[]))
    original=status(source,1,now-619975912,now-528324453)
    assert not guard.frame(json.dumps(dict(schema_version=1,frame_id='map',status=original,points=[])),receipt)
    steady[0]=now
    assert guard.reason(now)=='SENSOR_INPUT_TIMEOUT'
    assert now-source>600_000_000 and now-receipt<600_000_000
    newer=1795372172293000000
    content=dict(schema_version=1,frame_id='map',points=[],
                 status=status(newer,2,newer+30_000_000,1795372172563640811),
                 d_tracking_snapshot=dict(ready=True,source_stamp_ns=newer,implementation_sha256='fp'))
    message=String(data=json.dumps(content));handle=Handle(message);received=[]
    value=SimpleNamespace(_d_cancel_queued_original=True,_d_normal_transaction=True,
        _d_transaction_path_published=False,_d_pending_original=None,
        avoidance_planner=SimpleNamespace(state='NORMAL',dynamic=None),
        sensor_status_sub=SimpleNamespace(handle=handle,msg_type=String,raw=False),
        sensor_guard=guard,d_snapshot_wire_format='json',sensor_frame_callback=received.append,
        stop_for_sensor=received.append)
    value._take_latest_d_raw_sensor_frame=lambda:\
        DynamicPlanningNode._take_latest_d_raw_sensor_frame(value)
    monkeypatch.setattr('edgenode_dynamic_overtake.node.implementation_sha256',lambda:'fp')
    with pytest.raises(PlanningTransactionDeferred,match='D_EXPIRED_NORMAL_CANCEL_FOR_QUEUED_ORIGINAL'):
        DynamicPlanningNode.sensor_reason(value,now)
    assert value._d_pending_original is message and received==[] and handle.takes==1
    # 취소만 했으므로 이전 가드의 age·프레임은 그대로다. 새 허가가 아니다.
    assert guard.reason(now)=='SENSOR_INPUT_TIMEOUT' and guard.matched[0]['source_stamp_ns']==source


@pytest.mark.parametrize('fault',['SENSOR_INPUT_TIMEOUT','SENSOR_STATUS_TIMEOUT','OBSTACLE_FRAME_TIMEOUT','INPUT_TIMEOUT'])
def test_input_timeout_without_queued_original_and_other_faults_keep_stop(monkeypatch,fault):
    value,handle,received=owner(monkeypatch,None)
    monkeypatch.setattr(PlanningNode,'sensor_reason',lambda self,now:fault)
    assert DynamicPlanningNode.sensor_reason(value,NOW)==fault
    assert value._d_pending_original is None and received==[]


@pytest.mark.parametrize('case',['fault','old','active','published'])
def test_input_timeout_never_cancels_for_fault_stale_or_committed_work(monkeypatch,case):
    content=frame()
    if case=='fault':content['status']['state']='INPUT_TIMEOUT'
    if case=='old':content['status']['source_stamp_ns']=9_399_000_000
    value,handle,received=owner(monkeypatch,String(data=json.dumps(content)))
    monkeypatch.setattr(PlanningNode,'sensor_reason',lambda self,now:'SENSOR_INPUT_TIMEOUT')
    if case=='active':value.avoidance_planner.dynamic=object()
    if case=='published':value._d_transaction_path_published=True
    assert DynamicPlanningNode.sensor_reason(value,NOW)=='SENSOR_INPUT_TIMEOUT'
    assert value._d_pending_original is None


@pytest.mark.parametrize('case',['disabled','active','published','blocked'])
def test_committed_published_or_default_work_keeps_original_stop_without_taking_frame(monkeypatch,case):
    value,handle,received=owner(monkeypatch,String(data=json.dumps(frame())))
    if case=='disabled':value._d_cancel_queued_original=False
    if case=='active':value.avoidance_planner.dynamic=object()
    if case=='published':value._d_transaction_path_published=True
    if case=='blocked':value.avoidance_planner.state='BLOCKED'
    assert DynamicPlanningNode.sensor_reason(value,NOW)=='SENSOR_SOURCE_STALE'
    assert handle.takes==0 and received==[] and value._d_pending_original is None


@pytest.mark.parametrize('case',['fault','out_of_order','missing'])
def test_taken_fault_or_out_of_order_is_delivered_and_original_stop_is_retained(monkeypatch,case):
    content=frame()
    if case=='fault':content['status']['state']='PROCESSING_ERROR'
    if case=='out_of_order':
        content['status']['source_stamp_ns']=OLD-1
        content['d_tracking_snapshot']['source_stamp_ns']=OLD-1
    if case=='missing':del content['status']
    message=String(data=json.dumps(content));value,handle,received=owner(monkeypatch,message)
    assert DynamicPlanningNode.sensor_reason(value,NOW)=='SENSOR_SOURCE_STALE'
    if case=='out_of_order':
        assert received==[]
    else:
        assert received==[message]
    assert handle.takes==1 and value._d_pending_original is None


def test_directly_admitted_fresh_frame_discards_expired_work_without_false_hold(monkeypatch):
    message=String(data=json.dumps(frame()));value,handle,received=owner(
        monkeypatch,message)
    admitted=[False]
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.queued_source.contiguous_original',
        lambda *args,**kwargs:False)
    monkeypatch.setattr(PlanningNode,'sensor_reason',
        lambda self,now:'' if admitted[0] else 'SENSOR_INPUT_TIMEOUT')
    def admit(actual):
        received.append(actual);admitted[0]=True
    value.sensor_frame_callback=admit
    with pytest.raises(PlanningTransactionDeferred,
            match='D_EXPIRED_NORMAL_CANCEL_AFTER_DIRECT_ADMISSION'):
        DynamicPlanningNode.sensor_reason(value,NOW)
    assert received==[message] and handle.takes==1
    assert value._d_pending_original is None


def test_empty_queue_still_stops_expired_source(monkeypatch):
    value,handle,received=owner(monkeypatch,None)
    assert DynamicPlanningNode.sensor_reason(value,NOW)=='SENSOR_SOURCE_STALE'
    assert received==[] and value._d_pending_original is None


def test_path_observer_forwards_every_stop_and_path_without_modification():
    received=[];value=SimpleNamespace(_d_normal_transaction=True,_d_transaction_path_published=False)
    publisher=ObservedPathPublisher(SimpleNamespace(publish=received.append),value)
    stop=SimpleNamespace(poses=[]);path=SimpleNamespace(poses=[object()])
    publisher.publish(stop);assert not value._d_transaction_path_published
    publisher.publish(path);assert value._d_transaction_path_published
    assert received==[stop,path]
