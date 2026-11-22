from edgenode_planning.stopped_overtake import StoppedOvertakeSupervisor
from edgenode_perception.avoidance_shadow import evaluate_stopped_overtake


def test_candidate_projection_npc_and_zero_velocity_do_not_qualify_stationarity():
    supervisor = StoppedOvertakeSupervisor()
    for i in range(40):
        stamp = 100+i*.1
        report = dict(inputs={'lidar': {'stamp_s': stamp}},
            route_progress=dict(link_index=0, link_id='402'), ego_speed_kmh=0.,
            localization={'ego_speed_mps': 0.}, shadow_npc={'stationary': True},
            overtake_tracks=[dict(id=25, visible=True, age_s=0., map_velocity_mps=[0., 0.],
                velocity_valid=False, measurement_uncertainty_valid=False)],
            path_generation_status='PATH_GENERATED', candidate_geometry_status='GEOMETRY_VALID',
            stopped_preview_start_matches=True)
        result = evaluate_stopped_overtake(supervisor, stamp, report, 'route', 'PRESENT', True)
    assert result['state'] == 'STOPPED_CONFIRMING'
    assert result['stationary_status'] == 'UNKNOWN' and result['stop_required']
    assert result['qualified_forward_identity_count'] == 0
