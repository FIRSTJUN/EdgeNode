"""Synthetic current-path proof must not authorize an overtake."""
from edgenode_perception.avoidance_shadow import AvoidanceShadow
from edgenode_planning.apf_path_selection import path_hash
from edgenode_planning.control_safety_gate import ControlSafetyGate


def report(stamp, status='PATH_CLEAR'):
    points = [[0., 0., 0.], [20., 0., 0.]]
    normal = dict(status=status, stamp_s=stamp, valid_until_s=stamp+.5,
        route_id='route', local_path_hash=path_hash(points), raw_payload_sha256='synthetic-scan',
        clearance_qualified=status == 'PATH_CLEAR', coverage_status='FULL_PATH_OBSERVED')
    return dict(inputs={key: dict(stamp_s=stamp) for key in ('lidar', 'speed')},
        tf=[dict(requested_stamp_s=stamp)]*2, spatial_context_aligned=True,
        localization=dict(before_stamp_s=stamp), ego_speed_kmh=0.,
        current_path_occupancy=dict(centerline_status='NO_OBSERVED_INTERSECTION'),
        local_points_xyz=points, spatial_occupancy=dict(raw_payload_sha256='synthetic-scan'),
        driving_path_safety=normal)


def test_clear_releases_only_after_full_dwell_without_overtake_approval():
    shadow, gate = AvoidanceShadow(), ControlSafetyGate()
    for i in range(7):
        stamp = 100.+i*.2
        result = shadow.evaluate(stamp+.01, report(stamp), dict(target_speed_kmh=12.), (12., stamp), 'route')
        gate.receive(result['control_evidence'], stamp)
        output = gate.evaluate(enabled=True, now=stamp+.01, monotonic_s=stamp+.01,
            target=12., route_id='route', owners_valid=True, planning_valid=True)
        assert not result['execution_authorized']
        assert not output['overtake_execution_enabled']
        assert output['selected_target_speed_kmh'] == (0. if i < 5 else 12.)
    assert output['normal_path_status'] == 'PATH_CLEAR'


def test_new_unknown_or_blocked_resets_release_and_stops():
    shadow = AvoidanceShadow()
    for stamp, status in [(100., 'PATH_BLOCKED'), (100.2, 'PATH_CLEAR'),
            (100.4, 'PATH_UNKNOWN'), (100.6, 'PATH_CLEAR'), (100.8, 'PATH_CLEAR')]:
        result = shadow.evaluate(stamp+.01, report(stamp, status), dict(target_speed_kmh=12.), (12., stamp), 'route')
        assert result['diagnostic_target_speed_kmh'] == 0.
        assert result['state'] == 'STOP_REQUIRED'


def test_clear_proof_from_other_route_scan_or_path_is_not_reused():
    for key, value in [('route_id', 'old'), ('stamp_s', 99.),
            ('local_path_hash', 'other'), ('raw_payload_sha256', 'other'),
            ('valid_until_s', None), ('valid_until_s', 101.), ('clearance_qualified', False)]:
        data = report(100.); data['driving_path_safety'][key] = value
        result = AvoidanceShadow().evaluate(100.01, data, dict(target_speed_kmh=12.), (12., 100.), 'route')
        assert result['diagnostic_target_speed_kmh'] == 0.
        assert result['state'] == 'STOP_REQUIRED'


def test_positive_existing_risk_cannot_be_overwritten_by_clear_proof():
    data = report(100.)
    data['current_path_occupancy']['centerline_status'] = 'OBSERVED_OCCUPANCY_INTERSECTION'
    result = AvoidanceShadow().evaluate(100.01, data, dict(target_speed_kmh=12.), (12., 100.), 'route')
    assert result['state'] == 'STOP_REQUIRED'
    assert result['obstacle_status'] == 'POSSIBLE'


def test_stopping_corridor_bound_is_forwarded_without_overtake_authority():
    data = report(100.)
    data['driving_path_safety'].update(coverage_status='STOPPING_CORRIDOR_OBSERVED',
        coverage_mode='STOPPING_CORRIDOR', qualified_speed_bound_mps=2./3.6)
    result = AvoidanceShadow().evaluate(100.01, data, dict(target_speed_kmh=12.), (12.,100.), 'route')
    obstacle = result['control_evidence']['obstacle']
    assert obstacle['normal_path_status'] == 'PATH_CLEAR'
    assert obstacle['qualified_speed_bound_kmh'] == 2.
    assert not result['execution_authorized']
    gate = ControlSafetyGate(); gate.receive(result['control_evidence'],100.)
    output = gate.evaluate(enabled=True,now=100.01,monotonic_s=100.01,
        target=12.,route_id='route',owners_valid=True,planning_valid=True)
    assert output['selected_target_speed_kmh'] == 0.
    assert output['reason'] == 'TARGET_OUTSIDE_OBSERVED_STOPPING_CORRIDOR'
