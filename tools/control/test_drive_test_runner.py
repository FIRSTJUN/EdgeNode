"""No ROS initialized and no live parameter services: deterministic fake test runs."""
import copy
import importlib.util
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location('drive_test_runner',
    Path(__file__).with_name('drive_test_runner.py'))
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


class FakeAdapter:
    def __init__(self):
        self.calls = []
        self.limits_ok = True
        self.enable_ok = True
    def request_limits(self, cap, duration):
        self.calls.append(('limits', cap, duration))
    def limits_result(self):
        return self.limits_ok
    def request_enable(self, enabled):
        self.calls.append(('enable', enabled))
    def enable_result(self, expected):
        return self.enable_ok


def healthy(active=False):
    row = {'localization_status': 'EKF_READY', 'planning_state': 'GLOBAL_PATH_READY',
        'map_match_status': 'MATCHED', 'map_match_distance_m': 0.333,
        'frames_match': 1, 'odom_frame': 'map', 'path_distance_m': 0.3,
        'heading_error_deg': 0.36, 'sensors_fresh_for_trial': 1,
        'gps_speed_kmh': 0.5 if active else 0.0, 'target_speed_kmh': 1.0 if active else 0.0,
        'inferred_stop_reasons': '', 'drive_status': 'ACTIVE' if active else 'DISABLED',
        'fsm_state': 'NORMAL_DRIVE' if active else 'READY',
        'accel': 0.0, 'brake': 0.8, 'front_steer': 0.0}
    row.update(driving_path_status='PATH_CLEAR', driving_path_clearance_qualified=True,
               driving_path_source_current=True, driving_path_safety_age_s=.01)
    for key in ('match_age_s', 'odom_age_s', 'gps_age_s', 'imu_age_s', 'gps_speed_age_s',
                'local_path_age_s', 'target_age_s', 'cmd_age_s', 'drive_status_age_s', 'fsm_age_s'):
        row[key] = 0.01
    return {'row': row, 'info': {'status_age': 0.5, 'gps_samples': 5, 'speed_source': 'gps',
        'enable_false_confirmed': not active, 'enable_drive': active,
        'verified_cap': 1.0, 'cmd_received_t': 100, 'gps_received_t': 100,
        'drive_status_after_enable': active, 'fsm_after_enable': active, 'target_after_enable': active}}


def start():
    adapter = FakeAdapter()
    supervisor = m.TestSupervisor(adapter, operator_ready=True, morai_confirmed=True)
    supervisor.tick(0, healthy()); supervisor.tick(1.1, healthy())
    assert supervisor.phase == 'SETTING_LIMITS'
    supervisor.tick(1.2, healthy())
    assert supervisor.phase == 'ENABLING'
    supervisor.tick(1.3, healthy(True))
    assert supervisor.phase == 'DRIVING'
    return adapter, supervisor


def test_normal_ready_sets_limits_before_single_enable():
    adapter, supervisor = start()
    assert adapter.calls == [('limits', 1.0, 10.0), ('enable', True)]
    assert supervisor.start_t == 1.2


@pytest.mark.parametrize('key,value', [
    ('path_distance_m', 19.55), ('map_match_status', 'NO_MATCH'),
    ('gps_speed_age_s', None), ('heading_error_deg', 180.0),
    ('frames_match', 0), ('localization_status', 'SENSORS_STALE')])
def test_unsafe_preflight_never_sets_limits_or_enables(key, value):
    adapter = FakeAdapter(); supervisor = m.TestSupervisor(adapter)
    snapshot = healthy(); snapshot['row'][key] = value
    supervisor.tick(5.1, snapshot)
    assert supervisor.phase == 'BLOCKED'
    assert not adapter.calls


@pytest.mark.parametrize('key,value', [
    ('driving_path_status','PATH_UNKNOWN'), ('driving_path_status','PATH_BLOCKED'),
    ('driving_path_status',None), ('driving_path_clearance_qualified',False),
    ('driving_path_source_current',False), ('driving_path_safety_age_s',.501)])
def test_path_not_clear_never_reports_ready_or_enables(key,value):
    for check_only in (False,True):
        adapter=FakeAdapter();supervisor=m.TestSupervisor(adapter,check_only=check_only)
        snapshot=healthy();snapshot['row'][key]=value
        supervisor.tick(5.1,snapshot)
        assert supervisor.phase=='BLOCKED'
        assert 'current_operational_path_not_qualified_clear' in supervisor.reasons
        assert not adapter.calls


def test_duplicate_or_missing_nodes_never_enable():
    adapter = FakeAdapter(); supervisor = m.TestSupervisor(adapter)
    snapshot = healthy(); snapshot['info']['graph_errors'] = ['duplicate_node:/control_node']
    supervisor.tick(5.1, snapshot)
    assert supervisor.done and not adapter.calls


def test_limit_setting_or_readback_failure_blocks_enable():
    for result in (False, None):
        adapter = FakeAdapter(); adapter.limits_ok = result
        supervisor = m.TestSupervisor(adapter, operator_ready=True, morai_confirmed=True)
        supervisor.tick(0, healthy()); supervisor.tick(1.1, healthy())
        supervisor.tick(3.2, healthy())
        assert supervisor.done
        assert ('enable', True) not in adapter.calls


def test_operator_pause_and_simulator_confirmation_are_both_required():
    for operator, simulator in ((False, True), (True, False), (False, False)):
        adapter = FakeAdapter()
        supervisor = m.TestSupervisor(adapter, operator_ready=operator, morai_confirmed=simulator)
        supervisor.tick(0, healthy()); supervisor.tick(1.1, healthy())
        assert supervisor.phase == 'BLOCKED'
        assert not adapter.calls


def test_check_only_performs_no_parameter_writes():
    adapter = FakeAdapter(); supervisor = m.TestSupervisor(adapter, check_only=True)
    supervisor.tick(0, healthy()); supervisor.tick(1.1, healthy())
    assert supervisor.phase == 'CHECK_ONLY_READY'
    assert not adapter.calls


def test_duration_expiry_disables_and_confirms_fresh_actual_stop():
    adapter, supervisor = start()
    supervisor.tick(11.2, healthy(True))
    assert supervisor.phase == 'STOPPING'
    assert adapter.calls[-1] == ('enable', False)
    supervisor.tick(11.3, healthy())
    supervisor.tick(12.4, healthy())
    assert supervisor.stop_confirmed and supervisor.done


@pytest.mark.parametrize('key,value', [('path_distance_m', 2.001),
    ('gps_speed_kmh', 1.001), ('map_match_status', 'NO_MATCH'),
    ('imu_age_s', 0.6), ('gps_speed_age_s', 0.6), ('target_speed_kmh', 1.01)])
def test_emergency_conditions_disable_without_waiting_for_duration(key, value):
    adapter, supervisor = start()
    snapshot = healthy(True); snapshot['row'][key] = value
    supervisor.tick(1.4, snapshot)
    assert supervisor.phase == 'STOPPING'
    assert adapter.calls[-1] == ('enable', False)


def test_recording_exception_after_enable_attempt_disables():
    adapter, supervisor = start()
    supervisor.abort(1.4, 'recording_exception: disk full')
    assert adapter.calls[-1] == ('enable', False)
    assert supervisor.phase == 'STOPPING'


def test_missing_stop_evidence_warns_and_retries_disable(capsys):
    adapter, supervisor = start()
    supervisor.abort(2, 'emergency')
    snapshot = healthy(True)
    for now in (3, 4, 8.1):
        supervisor.tick(now, snapshot)
    assert supervisor.phase == 'STOP_UNCONFIRMED'
    assert not supervisor.stop_confirmed
    assert adapter.calls.count(('enable', False)) >= 3
    assert '수동 일시정지' in capsys.readouterr().out


def test_stale_speed_or_old_stop_command_is_not_stop_confirmation():
    for field, value in (('gps_speed_age_s', 0.6), ('cmd_age_s', 0.3), ('accel', 0.1)):
        snapshot = healthy(); snapshot['row'][field] = value
        assert not m.stopped(snapshot, 5)
    snapshot = healthy(); snapshot['info']['gps_received_t'] = 1
    assert not m.stopped(snapshot, 5)


@pytest.mark.parametrize('cap,duration', [(1.01, 10), (1, 10.01), (0, 10), (1, 0), (float('nan'), 10)])
def test_invalid_requested_bounds_are_rejected(cap, duration):
    with pytest.raises(ValueError):
        m.TestSupervisor(FakeAdapter(), cap=cap, duration=duration)


def test_monotonic_route_progress_explains_false_cross_track_interpretation():
    # Repositioning behind preserved progress trims away the nearby global route.
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'ros2_ws/src/edgenode_planning'))
    from edgenode_planning.local_path_planner import LocalPathPlanner
    planner = LocalPathPlanner(); points = [[0, 0, 0], [200, 0, 0]]
    free = planner.extract(points, 86.523, 0.333)
    constrained = planner.extract(points, 86.523, 0.333, previous_index=0, previous_arc_m=106.071)
    assert free['nearest_distance_m'] == pytest.approx(0.333)
    assert constrained['nearest_distance_m'] > 19.54
    assert constrained['points'][0][0] == 106.071


def test_uncertain_enable_request_or_missing_disable_ack_never_confirms_stop():
    snapshot = healthy()
    snapshot['info']['arm_request_resolved'] = False
    assert not m.stopped(snapshot, 5)
    snapshot['info']['arm_request_resolved'] = True
    snapshot['info']['disable_verified_t'] = 4
    assert not m.stopped(snapshot, 5)


def test_ros_parameter_adapter_on_isolated_stub_only():
    import os
    import time
    from types import SimpleNamespace
    rclpy = pytest.importorskip('rclpy')
    if os.environ.get('ROS_DOMAIN_ID') != '193':
        pytest.skip('Requires explicit isolated domain 193; never contact live domain 0')
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from collections import Counter
    rclpy.init(args=[])
    stub = probe = executor = None
    try:
        stub = Node('planning_node', enable_rosout=False)
        stub.declare_parameter('enable_drive', False)
        stub.declare_parameter('max_drive_speed_kmh', 50.0)
        stub.declare_parameter('drive_duration_sec', 60.0)
        probe = Node('isolated_test_adapter', enable_rosout=False)
        executor = SingleThreadedExecutor()
        executor.add_node(stub); executor.add_node(probe)
        args = SimpleNamespace(max_speed_kmh=1.0, drive_duration=0.5,
            operator_pause_ready=True, confirm_morai_simulator=True, check_only=False)
        adapter = m.RosTestRunner(args)
        adapter.bind(probe, {'/planning_node': {}}, {}, Counter(), time.monotonic())
        assert adapter.client.wait_for_service(timeout_sec=3)
        def until(result):
            deadline = time.monotonic()+3
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.01)
                value = result()
                if value is not None:
                    return value
            raise AssertionError('Mock parameter service timed out')
        adapter.request_limits(1.0, 0.5)
        assert until(adapter.limits_result) is True
        assert stub.get_parameter('max_drive_speed_kmh').value == 1.0
        assert stub.get_parameter('drive_duration_sec').value == 0.5
        # This is ONLY the fixture's parameter, in domain 193; no vehicle publishers exist.
        adapter.request_enable(True)
        assert until(lambda: adapter.enable_result(True)) is True
        adapter.request_enable(False)
        assert until(lambda: adapter.enable_result(False)) is True
        assert stub.get_parameter('enable_drive').value is False
        assert adapter.disable_verified_t >= 0
    finally:
        if executor is not None:
            executor.shutdown()
        if probe is not None:
            probe.destroy_node()
        if stub is not None:
            stub.destroy_node()
        rclpy.shutdown()


def test_enable_ack_delay_does_not_extend_short_drive_duration():
    adapter = FakeAdapter()
    supervisor = m.TestSupervisor(adapter, duration=0.3, operator_ready=True, morai_confirmed=True)
    supervisor.tick(0, healthy()); supervisor.tick(1.1, healthy()); supervisor.tick(1.2, healthy())
    adapter.enable_ok = None
    supervisor.tick(1.51, healthy(True))
    assert supervisor.phase == 'STOPPING'
    assert adapter.calls[-1] == ('enable', False)


def test_finish_attempts_disable_and_observes_stop_after_recording_error(monkeypatch):
    from types import SimpleNamespace
    adapter, supervisor = start()
    clock = [2.0]
    monkeypatch.setattr(m.time, 'monotonic', lambda: clock[0])
    runner = m.RosTestRunner(SimpleNamespace())
    runner.started = True; runner.start = 0.0; runner.supervisor = supervisor
    runner.request_enable = adapter.request_enable
    runner.tick = lambda row, now: supervisor.tick(now, healthy())
    def spin():
        clock[0] += 0.1
    result = runner.finish(spin, lambda: {}, exception=OSError('disk full'))
    assert adapter.calls[-1] == ('enable', False)
    assert result['stop_confirmed'] is True


@pytest.mark.parametrize('age,speed,reason', [
    (None, None, 'ego_speed_missing'), (0.6, 0.5, 'ego_speed_stale'),
    (0.01, float('nan'), 'ego_speed_invalid'), (0.00007465, 1.01596102, 'ego_speed_excessive')])
def test_ego_missing_stale_invalid_and_excessive_are_distinct(age, speed, reason):
    snapshot = healthy(True)
    snapshot['info']['ego_publisher_count'] = 1
    snapshot['row'].update(ego_age_s=age, ego_speed_kmh=speed)
    reasons = m.safety_reasons(snapshot, 1.0, active=True)
    assert reason in reasons
    assert len([r for r in reasons if r.startswith('ego_speed_')]) == 1


def test_recorded_abort_replays_as_excess_not_dropout_with_event_evidence():
    adapter, supervisor = start()
    snapshot = healthy(True)
    snapshot['info']['ego_publisher_count'] = 1
    snapshot['row'].update(ego_speed_kmh=1.0159610202730711,
        ego_age_s=0.00007465, gps_speed_kmh=0.9325268268585205, gps_speed_age_s=0.016536093)
    supervisor.tick(3.67842415, snapshot)
    assert supervisor.phase == 'STOPPING'
    assert supervisor.events[-1]['reason'] == 'safety_abort: ego_speed_excessive'
    assert supervisor.events[-1]['speed_guard']['ego_age_s'] == 0.00007465
    assert adapter.calls[-1] == ('enable', False)


def test_lower_target_and_explicit_actual_limit_preserve_absolute_one_kmh_guard():
    adapter = FakeAdapter()
    supervisor = m.TestSupervisor(adapter, cap=0.8, measured_speed_limit=1.0)
    snapshot = healthy(True)
    snapshot['row'].update(target_speed_kmh=0.8, gps_speed_kmh=0.9, ego_speed_kmh=0.95, ego_age_s=0.01)
    snapshot['info'].update(verified_cap=0.8, ego_publisher_count=1)
    assert not m.safety_reasons(snapshot, 0.8, active=True, measured_speed_limit=1.0)
    assert 'ego_speed_excessive' in m.safety_reasons(snapshot, 0.8, active=True)  # legacy default unchanged
    snapshot['row']['ego_speed_kmh'] = 1.00001
    assert 'ego_speed_excessive' in m.safety_reasons(snapshot, 0.8, active=True, measured_speed_limit=1.0)
    snapshot['row']['target_speed_kmh'] = 0.9
    assert 'target_speed_out_of_bounds' in m.safety_reasons(snapshot, 0.8, active=True, measured_speed_limit=1.0)


@pytest.mark.parametrize('cap,actual', [(1.0, 1.01), (0.8, 0.7), (0.8, float('nan'))])
def test_measured_limit_cannot_exceed_one_or_be_below_target(cap, actual):
    with pytest.raises(ValueError):
        m.TestSupervisor(FakeAdapter(), cap=cap, measured_speed_limit=actual)


def test_direct_speed_guard_also_rejects_limit_above_one():
    assert 'invalid_target_or_measured_speed_limit' in m.safety_reasons(
        healthy(True), 1.0, active=True, measured_speed_limit=1.1)


def enabling_supervisor():
    adapter = FakeAdapter()
    supervisor = m.TestSupervisor(adapter, cap=0.8, duration=10,
        operator_ready=True, morai_confirmed=True, measured_speed_limit=1.0)
    supervisor.tick(0, healthy()); supervisor.tick(1.1, healthy()); supervisor.tick(1.2, healthy())
    assert supervisor.phase == 'ENABLING'
    return adapter, supervisor


def enabled_snapshot(active=False):
    snapshot = healthy(active)
    snapshot['info'].update(enable_drive=True, enable_false_confirmed=False, verified_cap=0.8)
    snapshot['row'].update(target_speed_kmh=m.struct.unpack('!f', m.struct.pack('!f', .8))[0] if active else 0.0)
    return snapshot


def test_parameter_ack_with_pre_enable_disabled_stays_enabling_until_new_planning_cycle():
    adapter, supervisor = enabling_supervisor()
    previous = enabled_snapshot(False)
    # All data are fresh by watchdog age but belong to the previous disabled cycle.
    supervisor.tick(1.203216942, previous)
    supervisor.tick(1.203741231, previous)
    assert supervisor.phase == 'ENABLING'
    assert ('enable', False) not in adapter.calls
    active = enabled_snapshot(True)
    supervisor.tick(1.225601418, active)
    assert supervisor.phase == 'DRIVING'
    assert supervisor.start_t == 1.2  # wait never extends original 10-second deadline


@pytest.mark.parametrize('missing_flag', ['drive_status_after_enable', 'fsm_after_enable', 'target_after_enable'])
def test_partial_or_old_activation_confirmation_cannot_enter_driving(missing_flag):
    adapter, supervisor = enabling_supervisor()
    snapshot = enabled_snapshot(True)
    snapshot['info'][missing_flag] = False
    supervisor.tick(1.25, snapshot)
    assert supervisor.phase == 'ENABLING'
    supervisor.tick(2.21, snapshot)
    assert supervisor.phase == 'STOPPING'
    assert supervisor.events[-1]['reason'] == 'planning_activation_timeout'
    assert adapter.calls[-1] == ('enable', False)


def test_target_zero_cannot_confirm_motion_gate_even_if_fsm_and_active_are_present():
    adapter, supervisor = enabling_supervisor()
    snapshot = enabled_snapshot(True); snapshot['row']['target_speed_kmh'] = 0.0
    supervisor.tick(1.25, snapshot)
    assert supervisor.phase == 'ENABLING'


@pytest.mark.parametrize('field,value', [('drive_status','NOT_READY'), ('drive_status','INVALID_CONFIG'),
    ('drive_status','EXPIRED'), ('fsm_state','EMERGENCY_STOP'), ('fsm_state','WAIT_FOR_LOCAL_PATH')])
def test_fresh_explicit_planning_rejection_aborts_without_waiting(field,value):
    adapter, supervisor = enabling_supervisor()
    snapshot = enabled_snapshot(True); snapshot['row'][field] = value
    supervisor.tick(1.25, snapshot)
    assert supervisor.phase == 'STOPPING'
    assert supervisor.events[-1]['reason'] == 'planning_activation_rejected'
    assert adapter.calls[-1] == ('enable', False)


@pytest.mark.parametrize('field,value', [('imu_age_s',.6), ('gps_speed_kmh',1.01),
    ('path_distance_m',2.001), ('map_match_status','NO_MATCH')])
def test_activation_wait_does_not_mask_any_sensor_speed_path_or_match_failure(field,value):
    adapter, supervisor = enabling_supervisor()
    snapshot = enabled_snapshot(False); snapshot['row'][field] = value
    supervisor.tick(1.203, snapshot)
    assert supervisor.phase == 'STOPPING'
    assert supervisor.events[-1]['reason'].startswith('enable_failed_or_unsafe:')


@pytest.mark.parametrize('field,value', [('drive_status','DISABLED'), ('drive_status','NOT_READY'),
    ('fsm_state','READY'), ('fsm_state','TRAFFIC_STOP'), ('drive_status_age_s',.6), ('fsm_age_s',.6)])
def test_gate_closure_or_stale_status_after_driving_still_stops_immediately(field,value):
    adapter, supervisor = enabling_supervisor()
    supervisor.tick(1.25, enabled_snapshot(True))
    assert supervisor.phase == 'DRIVING'
    snapshot = enabled_snapshot(True); snapshot['row'][field] = value
    supervisor.tick(1.2501, snapshot)
    assert supervisor.phase == 'STOPPING'
    assert adapter.calls[-1] == ('enable', False)


def test_float32_target_cap_representation_does_not_relax_actual_speed_limits():
    target = m.struct.unpack('!f', m.struct.pack('!f',.8))[0]
    assert target == 0.800000011920929
    assert m.target_within_cap(target,.8)
    assert not m.target_within_cap(.8001,.8)
    snapshot = enabled_snapshot(True)
    assert not m.safety_reasons(snapshot,.8,active=True,measured_speed_limit=1.0)
    snapshot['row']['gps_speed_kmh'] = 1.00000001
    assert 'gps_speed_excessive' in m.safety_reasons(snapshot,.8,active=True,measured_speed_limit=1.0)
    snapshot = healthy();snapshot['row']['target_speed_kmh'] = m.struct.unpack('!f',m.struct.pack('!f',.05))[0]
    assert 'target_speed_out_of_bounds' in m.safety_reasons(snapshot,1.0)
