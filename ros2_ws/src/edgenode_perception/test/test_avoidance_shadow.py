import pytest

from edgenode_perception.avoidance_shadow import AvoidanceShadow


@pytest.mark.parametrize(('centerline', 'tf', 'age', 'expected'), [
    ('OBSERVED_OCCUPANCY_INTERSECTION', True, .05, 'STOP_REQUIRED'),
    ('NO_OBSERVED_INTERSECTION', True, .05, 'STOP_REQUIRED'),
    ('OBSERVED_OCCUPANCY_INTERSECTION', False, .05, 'INPUT_STALE'),
    ('OBSERVED_OCCUPANCY_INTERSECTION', True, .51, 'INPUT_STALE'),
])
def test_shadow_preserves_positive_risk_and_never_infers_clear(centerline, tf, age, expected):
    stamp = 100.
    report = dict(
        inputs={name: dict(stamp_s=stamp) for name in ('lidar', 'speed')},
        tf=[dict(requested_stamp_s=stamp)] * 2 if tf else [],
        spatial_context_aligned=True, localization=dict(before_stamp_s=stamp),
        current_path_occupancy=dict(centerline_status=centerline))
    result = AvoidanceShadow().evaluate(stamp + age, report, dict(target_speed_kmh=12.),
                                        (12., stamp), 'route')
    assert result['state'] == expected
    assert result['existing_target_speed_kmh'] == 12.
    assert result['diagnostic_target_speed_kmh'] == 0.
    assert result['execution_status'] == 'EXECUTION_NOT_AUTHORIZED'


@pytest.mark.parametrize(('raw', 'owner', 'occurrence', 'reason', 'expected'), [
    ('402', '402', 29, 'NEAR_MERGE_OR_BRANCH', '402'),
    ('402', '402', 0, 'NEAR_LINK_ENDPOINT_OR_JUNCTION', '402'),
    ('402', '402', None, 'NEAR_MERGE_OR_BRANCH', None),
    ('402', '404', 29, 'NEAR_MERGE_OR_BRANCH', None),
    ('402', '402', 29, 'AMBIGUOUS_PARALLEL_OR_CROSSING_LINKS', None),
])
def test_branch_preview_requires_ordered_route_occurrence(raw, owner, occurrence, reason, expected):
    from edgenode_perception.avoidance_shadow import diagnostic_link

    lane = dict(raw_matched_link_id=raw, reason=reason, fresh=True, frame_id='map',
                pose_stamp_ns=100_000_000_000)
    report = dict(diagnostic_map_match=dict(link_id='402', distance=.41, heading_diff=2.6),
                  route_progress=dict(link_id=owner, link_index=occurrence))
    assert diagnostic_link(lane, report, 100.) == expected
    assert diagnostic_link(lane, report, 100.2) is None


def test_preview_drops_running_old_context_and_expires_geometry():
    from concurrent.futures import Future
    from types import SimpleNamespace
    from edgenode_perception.avoidance_shadow import PreviewWork

    submissions = []

    def submit(*args):
        future = Future()
        future.set_running_or_notify_cancel()
        submissions.append(future)
        return future

    work = PreviewWork(SimpleNamespace(submit=submit))
    assert work.poll('old', 10., None)[0] is None
    assert work.poll('new', 10.1, None)[0] is None
    assert len(submissions) == 1
    submissions[0].set_result(('old path', {}))
    assert work.poll('new', 10.2, None)[0] is None
    submissions[1].set_result(('new path', {}))
    assert work.poll('new', 10.3, None) == ('new path', 10.2, {})
    assert work.poll('new', 15.3, None)[0] is None


@pytest.mark.parametrize('changed', ['npc', 'route', 'corridor', 'speed', 'model', 'pose', 'station', 'motion'])
def test_stationary_geometry_reuse_is_bound_to_original_context(changed):
    from concurrent.futures import Future
    from dataclasses import replace
    from types import SimpleNamespace

    from edgenode_perception.avoidance_shadow import PreviewContext, PreviewWork

    futures = []

    def submit(*args):
        future = Future()
        futures.append(future)
        return future

    work = PreviewWork(SimpleNamespace(submit=submit))
    anchor = PreviewContext('scene', (0., 0., 0.), 0., True)
    jitter = replace(anchor, pose=(.0004, .0001, .0001), station=.0004)
    assert work.poll(anchor, 10., None)[0] is None
    assert work.poll(jitter, 10.1, None)[0] is None
    assert (work.submissions, work.coalesced) == (1, 1)
    path = {'points_xyz': [[0., 0., 0.]]}
    futures[0].set_result((path, {}))
    assert work.poll(jitter, 10.2, None)[0] is path
    assert work.poll(jitter, 30., None)[0] is path
    updates = {'pose': dict(pose=(.0012, 0., 0.)), 'station': dict(station=.0012),
               'motion': dict(stationary=False)}
    assert work.poll(replace(anchor, **updates.get(changed, {'identity': changed})),
                     30.1, None)[0] is None
    assert work.submissions == 2


def test_position_disagreement_only_allows_diagnostic_link_with_exact_local_context():
    from edgenode_perception.avoidance_shadow import diagnostic_link
    lane=dict(raw_matched_link_id='404',reason='LOCAL_PATH_POSITION_DISAGREES_WITH_MATCH',
        fresh=True,frame_id='map',pose_stamp_ns=100000000000)
    report=dict(diagnostic_map_match=dict(link_id='404',distance=.315,heading_diff=.723),
        route_progress=dict(link_id='404',link_index=2))
    assert diagnostic_link(lane,report,100.) is None
    assert diagnostic_link(lane,report,100.,planning_reference_verified=True)=='404'
    assert lane.get('current_link_id') is None
    report['route_progress']['link_id']='471'
    assert diagnostic_link(lane,report,100.,planning_reference_verified=True) is None


def test_healthy_matched_lane_reaches_generator_without_fallback_match():
    from edgenode_perception.avoidance_shadow import diagnostic_link
    lane=dict(raw_matched_link_id='404',current_link_id='404',reason='OK',
        map_match_status='MATCHED',fresh=True,frame_id='map',pose_stamp_ns=100000000000)
    report=dict(route_progress=dict(link_id='404',link_index=2),
        diagnostic_link_progress=dict(distance_m=.2,heading_error_deg=1.))
    assert diagnostic_link(lane,report,100.,planning_reference_verified=True)=='404'
    assert diagnostic_link(lane,report,100.) is None
    for field,value in [('distance_m',1.26),('heading_error_deg',20.1)]:
        changed=dict(report,diagnostic_link_progress=dict(report['diagnostic_link_progress'],**{field:value}))
        assert diagnostic_link(lane,changed,100.,planning_reference_verified=True) is None
    report['route_progress']['link_id']='471'
    assert diagnostic_link(lane,report,100.,planning_reference_verified=True) is None


def test_candidate_connection_reports_transport_without_authorizing_geometry():
    from edgenode_perception.avoidance_shadow import candidate_connection_diagnostics
    report=dict(ego_map=[0.,0.,0.],current_link_id='404',candidate_points_xyz=[[0.,0.,0.],[1.,0.,0.]],
        global_points_xyz=[[0.,0.,0.],[10.,0.,0.]],candidate_phases=[dict(name=k) for k in ('ENTRY','PASS','RETURN')],
        candidate_geometry_status='GEOMETRY_VALID',reason=['SIMULATOR_ASSISTED_GEOMETRY_ONLY'])
    detail=candidate_connection_diagnostics(report,enabled=True,npc_preview=True,partial_preview=True)
    assert detail['stage']=='CANDIDATE_GENERATED' and detail['point_count']==2
    assert detail['start_position_error_m']==0. and detail['entry_pass_return_present']
    assert detail['candidate_path_hash'] and not detail['execution_authorized']
    assert detail['blocking_reasons']==['SIMULATOR_ASSISTED_GEOMETRY_ONLY']
