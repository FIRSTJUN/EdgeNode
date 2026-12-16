from pathlib import Path

from edgenode_diagnostics.metrics import EventBuffer, StreamStats


def test_stream_stats_separates_source_receipt_age_duplicate_and_missing():
    stream = StreamStats()
    for index in range(6):
        source = 1_000_000_000 + index * 100_000_000
        stream.observe(source, source + 20_000_000)
    stream.observe(1_500_000_000, 1_630_000_000)
    stream.observe(1_800_000_000, 1_830_000_000)
    result = stream.snapshot()
    assert result['duplicate_timestamps'] == 1
    assert result['estimated_missing_frames'] == 2
    assert result['source_interval']['maximum_ms'] == 300.
    assert result['receive_age']['maximum_ms'] == 130.


def test_event_buffer_keeps_pre_event_ring_and_only_bounded_post_window():
    events = EventBuffer(before_samples=3, after_ns=5)
    for stamp in range(5):
        events.append({'stamp': stamp})
    assert events.trigger('SENSOR_HOLD', 5, {'stamp': 5})
    events.append({'stamp': 6})
    assert events.due(9) is None
    result = events.due(10)
    assert [row['stamp'] for row in result['before']] == [2, 3, 4]
    assert result['after'] == [{'stamp': 6}]


def test_launch_diagnostics_is_opt_in_and_never_adds_control_publisher():
    source = Path(
        '/workspace/ros2_ws/src/edgenode_dynamic_tracking/launch/'
        's4_modular_abc.launch.py').read_text()
    node = Path(
        '/workspace/ros2_ws/src/edgenode_diagnostics/'
        'edgenode_diagnostics/node.py').read_text()
    assert "'enable_overload_diagnostics', default_value='false'" in source
    assert "executable='overload_diagnostics_node'" in source
    assert "create_publisher(CtrlCmd" not in node
    assert "PointCloud2" not in node
    assert "cv2" not in node
