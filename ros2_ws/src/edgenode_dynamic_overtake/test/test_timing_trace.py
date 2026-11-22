"""진단은 동일 메시지·반환값·예외와 원본 source를 보존한다."""
import json
from types import SimpleNamespace
import pytest
from edgenode_dynamic_overtake.timing_trace import TimingTrace,PublisherTrace


def node():
    return SimpleNamespace(sensor_guard=SimpleNamespace(matched=({'source_stamp_ns':123},[],0,0)),
        traffic={'source_stamp_ns':123},latest_pose_stamp_ns=124,
        avoidance_planner=SimpleNamespace(state='NORMAL',dynamic=None),
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=200)))


def test_publisher_forwards_identical_object_without_extra_or_changed_commands(tmp_path):
    owner=node();trace=TimingTrace(owner,str(tmp_path/'trace.jsonl'));seen=[]
    publisher=SimpleNamespace(publish=lambda message:seen.append(message)or'ack',topic_name='/planning/target_speed')
    proxy=PublisherTrace(publisher,trace,'speed');message=SimpleNamespace(data=20.)
    assert proxy.publish(message)=='ack'and seen==[message]and seen[0]is message
    assert proxy.topic_name==publisher.topic_name
    trace.close();rows=[json.loads(l)for l in(tmp_path/'trace.jsonl').read_text().splitlines()]
    assert [r['event']for r in rows]==['trace_open','speed_begin','speed_end','trace_close']
    assert all(r['matched_source_ns']==123 and r['traffic_source_ns']==123 for r in rows)


def test_frame_receives_original_message_and_records_before_after_sources(tmp_path):
    owner=node();trace=TimingTrace(owner,str(tmp_path/'frames.jsonl'));message=SimpleNamespace(data='{"status":{"source_stamp_ns":150}}');seen=[]
    def consume(value):
        seen.append(value);owner.sensor_guard.matched=({'source_stamp_ns':150},[],0,0);return 7
    assert trace.frame_callback(consume)(message)==7 and seen[0]is message
    trace.close();rows=[json.loads(l)for l in(tmp_path/'frames.jsonl').read_text().splitlines()]
    assert rows[1]['message_source_ns']==150 and rows[1]['matched_source_ns']==123
    assert rows[2]['matched_source_ns']==150


def test_cancellation_and_fault_are_never_swallowed_or_relabelled(tmp_path):
    from edgenode_dynamic_overtake.deadline import PlanningTransactionDeferred
    trace=TimingTrace(node(),str(tmp_path/'errors.jsonl'));fault=PlanningTransactionDeferred('원본 취소')
    def cancel():raise fault
    with pytest.raises(PlanningTransactionDeferred)as result:trace.wrap('plan',cancel)()
    assert result.value is fault
    trace.close()


def test_sensor_reason_still_stops_on_the_same_original_age(tmp_path):
    trace=TimingTrace(node(),str(tmp_path/'reason.jsonl'));calls=[]
    def reason(now):calls.append(now);return'SENSOR_SOURCE_STALE'
    assert trace.reason(reason)(800)=='SENSOR_SOURCE_STALE'and calls==[800]
    trace.close();rows=[json.loads(l)for l in(tmp_path/'reason.jsonl').read_text().splitlines()]
    assert rows[1]['checked_ros_ns']==800 and rows[1]['reason']=='SENSOR_SOURCE_STALE'


def test_trace_never_overwrites_an_existing_result(tmp_path):
    p=tmp_path/'kept.jsonl';p.write_text('원본 보존')
    with pytest.raises(FileExistsError):TimingTrace(node(),str(p))
    assert p.read_text()=='원본 보존'


def test_zero_and_empty_stop_are_forwarded_before_diagnostic_snapshot():
    events=[];trace=SimpleNamespace(mark=lambda *args,**kwargs:events.append('trace'))
    publisher=SimpleNamespace(publish=lambda message:events.append('stop')or'ack')
    for message in [SimpleNamespace(data=0.),SimpleNamespace(poses=[])]:
        events.clear();assert PublisherTrace(publisher,trace,'target').publish(message)=='ack'
        assert events==['stop','trace']
