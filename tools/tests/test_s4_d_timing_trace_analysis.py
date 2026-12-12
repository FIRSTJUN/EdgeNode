"""서로 다른 스레드·중첩 호출·원본 없는 오류 callback을 혼동하지 않는다."""
from s4_d_timing_trace_analysis import analyze


def row(event, stamp, thread=1, **extra):
    return dict(event=event,monotonic_ns=stamp,ros_ns=stamp,thread_id=thread,**extra)


def test_nested_and_concurrent_calls_pair_only_with_the_same_thread():
    result = analyze([
        row('planning_callback_begin',0),row('planning_callback_begin',10,thread=2),
        row('planning_callback_begin',20),row('planning_callback_end',30),
        row('planning_callback_end',50,thread=2),row('planning_callback_end',100),
        row('planning_callback_begin',110),row('trace_close',120),
    ])
    assert result['durations']['planning_callback']['count'] == 3
    assert result['durations']['planning_callback']['maximum_s'] == 100/1e9
    assert result['durations']['planning_callback']['p50_s'] == 40/1e9
    assert result['unmatched_begins'] == 1 and result['unmatched_ends'] == 0


def test_error_callback_or_rejected_source_never_counts_as_applied_input():
    result = analyze([
        row('frame_callback_begin',0,message_source_ns=None),
        row('frame_callback_end',1,message_source_ns=None),
        row('frame_callback_begin',2,message_source_ns=123),
        row('frame_callback_end',3,message_source_ns=123,matched_source_ns=120),
        row('frame_callback_begin',4,message_source_ns=124),
        row('frame_callback_end',5,message_source_ns=124,matched_source_ns=124),
        row('frame_callback_begin',6,message_source_ns=124),
        row('frame_callback_end',7,message_source_ns=124,matched_source_ns=124),
    ])
    assert result['frame_callbacks'] == 4
    assert result['unique_received_message_sources'] == 2
    assert result['unique_applied_message_sources'] == 1
    assert result['callback_ends_without_same_applied_source'] == 1
    assert not result['trace_closed']


def test_immediate_stop_duration_and_completion_gap_are_kept_separate():
    result = analyze([
        row('publish_target_speed_pub_begin',0),
        row('publish_target_speed_pub_end',10),
        row('publish_target_speed_pub_immediate_end',110,publish_began_monotonic_ns=105),
        row('publish_target_speed_pub_end',120,thread=2),
    ])
    assert result['durations']['publish_target_speed_pub']['count'] == 2
    assert result['durations']['publish_target_speed_pub']['maximum_s'] == 10/1e9
    assert result['publication_completion_gaps']['publish_target_speed_pub']['maximum_s'] == 100/1e9
    assert result['unmatched_ends'] == 1


def test_missing_and_nonpositive_sources_cannot_support_a_driving_conclusion():
    result = analyze([
        row('frame_callback_begin',0,message_source_ns=0),
        row('frame_callback_end',1,message_source_ns=0,matched_source_ns=0),
        row('sensor_reason',2,reason='SENSOR_SOURCE_STALE'),
        row('trace_close',3),
    ])
    assert result['records_with_valid_matched_source'] == 0
    assert result['unique_received_message_sources'] == result['unique_applied_message_sources'] == 0
    assert result['sensor_reasons'] == {'SENSOR_SOURCE_STALE':1}
    assert '확정할 수 없음' in result['inference']
