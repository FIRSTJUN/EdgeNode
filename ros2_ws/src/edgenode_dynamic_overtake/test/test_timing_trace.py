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


def test_encoded_frame_records_original_source_and_forwards_identical_wire(tmp_path):
    from edgenode_dynamic_overtake.snapshot_wire import encode_snapshot
    trace=TimingTrace(node(),str(tmp_path/'encoded.jsonl'))
    message=SimpleNamespace(data=encode_snapshot('{"status":{"source_stamp_ns":150}}'));seen=[]
    assert trace.frame_callback(lambda msg:seen.append(msg)or 7)(message)==7
    assert seen==[message] and seen[0]is message
    trace.close();rows=[json.loads(l)for l in(tmp_path/'encoded.jsonl').read_text().splitlines()]
    assert rows[1]['message_source_ns']==rows[2]['message_source_ns']==150


def test_invalid_wire_still_reaches_original_fault_admission(tmp_path):
    trace=TimingTrace(node(),str(tmp_path/'invalid-wire.jsonl'))
    message=SimpleNamespace(data='{"wire_encoding":"D_EXACT_ATOMIC_SNAPSHOT_ZSTD_V1"}');seen=[]
    trace.frame_callback(lambda msg:seen.append(msg))(message)
    trace.close();rows=[json.loads(l)for l in(tmp_path/'invalid-wire.jsonl').read_text().splitlines()]
    assert seen[0]is message and rows[1]['message_source_ns'] is None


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


def test_rejected_prediction_snapshot_preserves_exact_replay_inputs(tmp_path):
    from edgenode_planning.vehicle_geometry import sonata_geometry
    from edgenode_dynamic_overtake.traffic import assess
    owner=node();trace=TimingTrace(owner,str(tmp_path/'prediction.jsonl'))
    points=[[float(x),0.,0.]for x in range(40)];pose=[0.,0.,0.]
    options=dict(now_ns=2_200_000_000,source_ns=2_000_000_000,
                 minimum_speed_kmh=18.,horizon_s=2.3,margin_m=.4)
    body=sonata_geometry();result=assess(points,pose,20.,[],body,**options)
    trace.admission_prediction(points,pose,20.,[],body,options,result)
    points[0][0]=99.;options['source_ns']=999;result['ready']=False
    trace.close();row=json.loads((tmp_path/'prediction.jsonl').read_text().splitlines()[1])['prediction']
    from edgenode_planning.vehicle_geometry import VerifiedVehicleGeometry
    replay=assess(row['points'],row['pose'],row['speed_kmh'],row['tracks'],
                  VerifiedVehicleGeometry(**row['body']),**row['options'])
    assert replay==row['result']and replay['ready']
    assert row['options']['source_ns']==2_000_000_000 and row['points'][0][0]==0.


def test_active_failure_snapshot_copies_exact_now_speed_and_original_state(tmp_path):
    from edgenode_planning.vehicle_geometry import sonata_geometry
    trace=TimingTrace(node(),str(tmp_path/'live-failure.jsonl'))
    options=dict(now_ns=2_250_000_000,source_ns=2_000_000_000,minimum_speed_kmh=19.3,margin_m=.4)
    tracks=[dict(observed_ns=2_000_000_000,covariance=[[1.,.2],[.2,2.]])]
    result=dict(ready=False,reason='D_PREDICTED_TRAFFIC_CONFLICT',gap_m=.399)
    trace.live_prediction_failure([[1.,2.]],(1.,2.,.3),20.1,tracks,sonata_geometry(),options,result)
    tracks[0]['observed_ns']=999;options['now_ns']=999;result['ready']=True
    trace.close();row=json.loads((tmp_path/'live-failure.jsonl').read_text().splitlines()[1])
    assert row['event']=='live_prediction_failure_snapshot'
    p=row['prediction'];assert p['speed_kmh']==20.1 and p['options']['now_ns']==2_250_000_000
    assert p['tracks'][0]['observed_ns']==2_000_000_000 and not p['result']['ready']
