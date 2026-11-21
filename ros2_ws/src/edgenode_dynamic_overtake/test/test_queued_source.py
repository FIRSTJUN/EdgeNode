"""Expired work cannot borrow age, swallow faults, or renew a published path."""
import copy
import json
from types import SimpleNamespace
import pytest
from std_msgs.msg import String
from edgenode_dynamic_overtake.queued_source import contiguous_original,ObservedPathPublisher
from edgenode_dynamic_overtake.node import DynamicPlanningNode
from edgenode_dynamic_overtake.deadline import PlanningTransactionDeferred
from edgenode_planning.planning_node import PlanningNode

OLD=9_390_000_000
NOW=10_000_000_000


def frame():
    return dict(status=dict(source_stamp_ns=9_520_000_000,session_id='session',
                           state='READY_OBSTACLES',frame_received_ns=9_650_000_000,published_ns=9_700_000_000),
                d_tracking_snapshot=dict(ready=True,source_stamp_ns=9_520_000_000,implementation_sha256='fp'))


def eligible(value):
    return contiguous_original(String(data=json.dumps(value)),wire_format='json',source_ns=OLD,
                               session='session',now_ns=NOW,fingerprint='fp')


def test_contiguous_fresh_original_qualifies_only_for_cancellation_not_motion():
    value=frame();before=copy.deepcopy(value)
    assert eligible(value) and value==before


def test_original_ready_empty_is_supported_without_inventing_a_new_ready_state():
    value=frame();value['status']['state']='READY_EMPTY'
    assert eligible(value)
    value['status']['state']='READY_CLEAR'
    assert not eligible(value)


@pytest.mark.parametrize('case',['gap','duplicate','old','future','producer','status','session','fault','tracking_fault','fingerprint','missing'])
def test_real_gaps_faults_and_changed_identity_never_qualify(case):
    value=frame();status=value['status'];tracks=value['d_tracking_snapshot']
    if case=='gap':status['source_stamp_ns']=9_900_000_000;tracks['source_stamp_ns']=status['source_stamp_ns']
    if case=='duplicate':status['source_stamp_ns']=OLD;tracks['source_stamp_ns']=OLD
    if case=='old':status['source_stamp_ns']=9_490_000_000;tracks['source_stamp_ns']=status['source_stamp_ns']
    if case=='future':status['source_stamp_ns']=NOW+1;tracks['source_stamp_ns']=status['source_stamp_ns']
    if case=='producer':status['frame_received_ns']=9_400_000_000
    if case=='status':status['published_ns']=9_400_000_000
    if case=='session':status['session_id']='different'
    if case=='fault':status['state']='PROCESSING_ERROR'
    if case=='tracking_fault':tracks['ready']=False
    if case=='fingerprint':tracks['implementation_sha256']='different'
    if case=='missing':del value['d_tracking_snapshot']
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
                          stop_for_sensor=received.append)
    return value,handle,received


def test_actual_adapter_discards_expired_result_before_queued_message_is_admitted(monkeypatch):
    message=String(data=json.dumps(frame()));value,handle,received=owner(monkeypatch,message)
    with pytest.raises(PlanningTransactionDeferred,match='D_EXPIRED_NORMAL_CANCEL_FOR_QUEUED_ORIGINAL'):
        DynamicPlanningNode.sensor_reason(value,NOW)
    assert value._d_pending_original is message and handle.takes==1 and received==[]


@pytest.mark.parametrize('case',['disabled','active','published','blocked'])
def test_committed_published_or_default_work_keeps_original_stop_without_taking_frame(monkeypatch,case):
    value,handle,received=owner(monkeypatch,String(data=json.dumps(frame())))
    if case=='disabled':value._d_cancel_queued_original=False
    if case=='active':value.avoidance_planner.dynamic=object()
    if case=='published':value._d_transaction_path_published=True
    if case=='blocked':value.avoidance_planner.state='BLOCKED'
    assert DynamicPlanningNode.sensor_reason(value,NOW)=='SENSOR_SOURCE_STALE'
    assert handle.takes==0 and received==[] and value._d_pending_original is None


@pytest.mark.parametrize('case',['fault','gap','missing'])
def test_taken_fault_or_gap_is_delivered_and_original_stop_is_retained(monkeypatch,case):
    content=frame()
    if case=='fault':content['status']['state']='PROCESSING_ERROR'
    if case=='gap':content['status']['source_stamp_ns']=9_900_000_000
    if case=='missing':del content['d_tracking_snapshot']
    message=String(data=json.dumps(content));value,handle,received=owner(monkeypatch,message)
    assert DynamicPlanningNode.sensor_reason(value,NOW)=='SENSOR_SOURCE_STALE'
    assert received==[message] and handle.takes==1 and value._d_pending_original is None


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
