from edgenode_perception.safety_input_monitor import snapshot


def test_connection_monitor_cannot_create_clear_evidence_or_execution_authority():
    samples={k:(100.,{}) for k in ('lidar','ego','odom','occupancy','shadow','gate')}
    samples['shadow']=(100.,dict(state='STOP_REQUIRED',obstacle_status='UNKNOWN',
        inputs=dict(obstacle=dict(stamp_s=100.,valid_until_s=100.5))))
    r=snapshot(100.,100.,samples,{'/planning/avoidance_shadow':['avoidance_input_diagnostics']},'/perception/lane_occupancy')
    assert r['input_connection_status']=='CURRENT_INPUTS_RECEIVED'
    assert r['obstacle_status']=='UNKNOWN' and r['execution_status']=='EXECUTION_NOT_AUTHORIZED'
    assert 'control_evidence' not in r and r['stop_latched'] is None
    assert snapshot(101.,101.,samples,{},'/perception/lane_occupancy')['input_connection_status']=='DEGRADED'


def test_fresh_decision_without_original_scan_is_not_a_current_sensor_observation():
    samples={k:(100.,{}) for k in ('lidar','ego','odom','occupancy','shadow','gate')}
    samples['shadow']=(100.,dict(decision_stamp_s=100.,inputs={}))
    r=snapshot(100.,100.,samples,{},'/perception/lane_occupancy')
    assert 'SHADOW_ORIGINAL_OBSERVATION_MISSING_OR_STALE' in r['reason']
