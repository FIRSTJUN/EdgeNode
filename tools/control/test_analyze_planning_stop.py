import importlib.util
from pathlib import Path
spec=importlib.util.spec_from_file_location('analyze_planning_stop',Path(__file__).with_name('analyze_planning_stop.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def test_corner_warning_is_not_confused_with_duration_expiry_or_later_disable():
    lines=['[INFO] [100.000000000] [planning_node]: FSM transition: READY -> NORMAL_DRIVE',
           '[WARN] [159.750000000] [planning_node]: CORNER_SPEED_HARD_LIMIT: lower target',
           '[INFO] [160.004000000] [planning_node]: FSM transition: NORMAL_DRIVE -> SAFETY_STOP',
           '[INFO] [207.100000000] [planning_node]: FSM transition: SAFETY_STOP -> READY']
    stop=m.analyze(lines,60.)['stops'][0]
    assert stop['seconds_since_motion_entry']==60.004
    assert stop['duration_consistent']
    assert stop['later_ready_delay_sec']==47.096
    assert stop['seconds_since_last_corner_warning']==.254
    assert len(stop['window_5s'])==2
    assert stop['recorded_snapshot'] is None


def test_missing_entry_does_not_fabricate_elapsed_or_reason():
    stop=m.analyze(['[INFO] [160.000000000] [planning_node]: FSM transition: NORMAL_DRIVE -> SAFETY_STOP'],60.)['stops'][0]
    assert stop['seconds_since_motion_entry'] is None
    assert not stop['duration_consistent']
