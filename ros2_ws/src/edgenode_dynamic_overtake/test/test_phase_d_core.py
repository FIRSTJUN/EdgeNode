import math
from types import SimpleNamespace

import numpy as np
from shapely.geometry import Polygon

from edgenode_dynamic_overtake.coverage import RaySupport
from edgenode_dynamic_overtake.lane_clearance import (
    clearance_pair, parallel_clearance)
from edgenode_dynamic_overtake.node import (
    DynamicOvertakeNode, candidate_evaluation_due,
    nearest_source_record, route_nodes_from_diagnostics)
from edgenode_dynamic_overtake.planner import (
    DynamicOvertakePlanner, clearance_offsets_for_selection,
    materialize_reference_pair,
    prediction_lane_relevant, rear_entry_reservation)
from edgenode_dynamic_overtake.traffic import projected_piece
from edgenode_dynamic_overtake.trajectory import (
    extend_return, maneuver, transition_length)
from edgenode_planning.lane_geometry import LanePair
from edgenode_planning.vehicle_geometry import morai_sonata_collision_envelope
from edgenode_static_avoidance.reference_path import ReferenceLanePair


def pair(length=300.0):
    return LanePair(
        [(0.0, 0.0, 0.0), (length, 0.0, 0.0)],
        [(0.0, 3.5, 0.0), (length, 3.5, 0.0)],
        [('native', 'adjacent')], 'left', [length])


def test_route_metadata_reuses_a_diagnostics_without_guessing_nodes():
    known = {'node_a': {}, 'node_b': {}}
    payload = '{"remaining_waypoints":["node_a","node_b"]}'
    assert route_nodes_from_diagnostics(payload, known) == (
        'node_a', 'node_b')
    assert route_nodes_from_diagnostics(
        '{"remaining_waypoints":["unknown"]}', known) is None
    assert route_nodes_from_diagnostics('{}', known) is None


def track(source=1_000_000_000, *, speed_kmh=5.0, motion='MOVING'):
    return {
        'id': 7,
        'center_xy': [35.0, 0.0],
        'velocity_xy_mps': [speed_kmh / 3.6, 0.0],
        'speed_mps': speed_kmh / 3.6,
        'heading_rad': 0.0,
        'motion': motion,
        'motion_sigma_mps': 0.1,
        'vehicle_length_model_m': 4.93,
        'vehicle_width_model_m': 2.12,
        'covariance': np.diag([0.04, 0.04, 0.01, 0.01]).tolist(),
        'observed_ns': source,
        'state_source_ns': source,
        'frames': 30,
        'usable': True,
        'velocity_valid': True,
        'missed': False,
        'footprints': [[(32.5, -1.0), (37.5, -1.0),
                        (37.5, 1.0), (32.5, 1.0)]],
    }


def test_source_time_moving_lead_is_selected_without_legacy_condition_flag():
    planner = DynamicOvertakePlanner()
    source = 1_000_000_000
    lead, debug = planner.select_lead(
        pair().original, (5.0, 0.0, 0.0), 20.0,
        [track(source)], now_ns=source + 100_000_000, source_ns=source)
    assert lead is not None and lead.track['id'] == 7
    assert lead.relative_speed_mps > 1.0
    assert math.isfinite(lead.ttc_s)
    assert debug['reason'] == 'D_MOVING_LEAD'
    assert 'road_motion_conditioned' not in lead.track
    condition = lead.track['d_map_motion_condition']
    assert condition['evidence'] == 'CURRENT_SOURCE_MAP_PROJECTION'
    assert condition['source_stamp_ns'] == source
    assert condition['history_velocity_sigma_mps'] == 0.1
    assert condition['legacy_flag_used'] is False


def test_lateral_prediction_requires_exact_source_map_evidence():
    source = 1_000_000_000
    planner = DynamicOvertakePlanner()
    raw = track(source)
    lead, _ = planner.select_lead(
        pair().original, (5.0, 0.0, 0.0), 20.0, [raw],
        now_ns=source + 100_000_000, source_ns=source)
    conditioned = Polygon(projected_piece(lead.track, 2.0, 0.1, 1.5))
    unconditioned = Polygon(projected_piece(raw, 2.0, 0.1, 1.5))
    stale = dict(lead.track)
    stale['d_map_motion_condition'] = dict(
        stale['d_map_motion_condition'], source_stamp_ns=source - 1)
    rejected = Polygon(projected_piece(stale, 2.0, 0.1, 1.5))
    assert conditioned.area < unconditioned.area
    assert math.isclose(rejected.area, unconditioned.area)


def test_isotropic_c_covariance_uses_only_proven_history_lateral_sigma():
    source = 1_000_000_000
    planner = DynamicOvertakePlanner()
    raw = track(source)
    raw['covariance'] = np.diag([0.09, 0.09, 0.35, 0.35]).tolist()
    lead, _ = planner.select_lead(
        pair().original, (5.0, 0.0, 0.0), 20.0, [raw],
        now_ns=source + 100_000_000, source_ns=source)
    conditioned = Polygon(projected_piece(lead.track, 2.0, 0.1, 1.5))
    unconditioned = Polygon(projected_piece(raw, 2.0, 0.1, 1.5))
    assert conditioned.area < unconditioned.area
    invalid = dict(lead.track)
    invalid['d_map_motion_condition'] = dict(
        invalid['d_map_motion_condition'],
        history_velocity_sigma_mps=0.31)
    assert math.isclose(
        Polygon(projected_piece(invalid, 2.0, 0.1, 1.5)).area,
        unconditioned.area)


def test_d100_clearance_search_domain_is_restored_without_lowering_gaps():
    planner = DynamicOvertakePlanner()
    assert planner.config.lane_clearance_offsets_m[-1] == 0.8
    order = clearance_offsets_for_selection(
        planner.config.lane_clearance_offsets_m)
    assert order[0] == 0.6
    assert order.index(0.65) > order.index(0.0)
    candidate = clearance_pair(pair(), 0.8, maximum_offset_m=0.8)
    assert candidate.clearance_offset_m == 0.8


def test_shifted_clearance_pair_is_cached_for_repeated_source_checks():
    lane = pair()
    first = clearance_pair(lane, 0.6, maximum_offset_m=0.8)
    second = clearance_pair(lane, 0.6, maximum_offset_m=0.8)
    assert first is second


def test_path_safety_passes_coordinate_solid_to_existing_road_contract():
    class CoordinateRoad:
        def covers(self, solid):
            assert not isinstance(solid, Polygon)
            return len(solid) >= 3

    planner = DynamicOvertakePlanner()
    result = planner.path_safety(
        [(0.0, 0.0, 0.0), (4.0, 0.0, 0.0)],
        (0.0, 0.0, 0.0), (), (), CoordinateRoad(), lambda solid: '')
    assert result['ready']


def test_map_tracking_and_obstacle_margins_keep_completed_d_contract_split():
    class CapturingRoad:
        def __init__(self):
            self.solids = []

        def covers(self, solid):
            self.solids.append(solid)
            return True

    planner = DynamicOvertakePlanner()
    road = CapturingRoad()
    boundaries = []
    result = planner.path_safety(
        [(0.0, 0.0, 0.0), (4.0, 0.0, 0.0)],
        (0.0, 0.0, 0.0), (), (), road,
        lambda solid: boundaries.append(solid) or '')
    assert result['ready']
    assert planner.config.obstacle_margin_m == 0.25
    assert planner.config.tracking_margin_m == 0.15
    assert result['live_collision_and_tracking_margin_m'] == 0.4
    assert road.solids == boundaries
    lateral_span = (
        max(point[1] for point in boundaries[0])
        - min(point[1] for point in boundaries[0]))
    assert math.isclose(
        lateral_span, planner.body.width_m + 2.0 * 0.15,
        rel_tol=0.0, abs_tol=1e-8)


def test_raw_moving_surface_is_current_body_not_fixed_future_occupancy():
    class Road:
        @staticmethod
        def covers(_solid):
            return True

    planner = DynamicOvertakePlanner()
    points = [(0.0, 0.0, 0.0), (20.0, 0.0, 0.0)]
    ahead = Polygon([(7.5, -1.0), (8.5, -1.0),
                     (8.5, 1.0), (7.5, 1.0)])
    current = Polygon([(-1.0, -1.0), (1.0, -1.0),
                       (1.0, 1.0), (-1.0, 1.0)])
    raw_only = planner.path_safety(
        points, (0.0, 0.0, 0.0), (ahead,), (), Road(), lambda _: '')
    assert raw_only['ready']
    assert raw_only['raw_current_body_checked']
    assert planner.path_safety(
        points, (0.0, 0.0, 0.0), (current,), (), Road(),
        lambda _: '')['reason'] == 'D_CURRENT_RAW_BODY_CONFLICT'
    assert planner.path_safety(
        points, (0.0, 0.0, 0.0), (), (ahead,), Road(),
        lambda _: '')['reason'] == 'D_FIXED_OBSTACLE_CONFLICT'


def test_unknown_or_wrong_direction_track_cannot_be_overtaken():
    planner = DynamicOvertakePlanner()
    source = 1_000_000_000
    unknown = track(source, motion='UNKNOWN')
    reverse = track(source)
    reverse['velocity_xy_mps'] = [-2.0, 0.0]
    for row in (unknown, reverse):
        lead, _ = planner.select_lead(
            pair().original, (5.0, 0.0, 0.0), 20.0, [row],
            now_ns=source + 100_000_000, source_ns=source)
        assert lead is None


def test_following_speed_reuses_current_planning_policy():
    planner = DynamicOvertakePlanner()
    source = 1_000_000_000
    lead, _ = planner.select_lead(
        pair().original, (5.0, 0.0, 0.0), 20.0,
        [track(source, speed_kmh=10.0)],
        now_ns=source + 100_000_000, source_ns=source)
    target = planner.following_speed_kmh(lead, 20.0)
    assert 10.0 <= target <= 20.0


def test_pass_preparation_reserves_quintic_entry_closure_without_stopping():
    planner = DynamicOvertakePlanner()
    source = 1_000_000_000
    lead, _ = planner.select_lead(
        pair().original, (5.0, 0.0, 0.0), 20.0,
        [track(source, speed_kmh=10.0)],
        now_ns=source + 100_000_000, source_ns=source)
    normal = planner.following_speed_kmh(lead, 20.0)
    prepared = planner.preparation_follow_speed_kmh(
        lead, 20.0, {'left': pair()}, (5.0, 0.0, 0.0))
    assert lead.forward_speed_mps * 3.6 <= prepared < normal

    close = type(lead)(
        track=lead.track, gap_m=8.0, station_m=lead.station_m,
        lateral_m=lead.lateral_m,
        forward_speed_mps=lead.forward_speed_mps,
        relative_speed_mps=lead.relative_speed_mps, ttc_s=lead.ttc_s)
    close_normal = planner.following_speed_kmh(close, 20.0)
    assert math.isclose(planner.preparation_follow_speed_kmh(
        close, 20.0, {'left': pair()}, (5.0, 0.0, 0.0)), close_normal)
    assert close_normal > 0.0


def test_following_does_not_remove_available_passing_speed():
    planner = DynamicOvertakePlanner()
    source = 1_000_000_000
    lead, _ = planner.select_lead(
        pair().original, (5.0, 0.0, 0.0), 5.0,
        [track(source, speed_kmh=5.0)],
        now_ns=source + 100_000_000, source_ns=source)
    assert lead is not None and lead.relative_speed_mps == 0.0
    candidate, debug = planner.build_maneuver(
        {}, (5.0, 0.0, 0.0), 0.0, 5.0, lead, [], (), (),
        None, lambda _: '', {}, [], now_ns=source + 100_000_000,
        source_ns=source, tracker_session_id='session')
    assert candidate is None
    assert debug['reason'] == 'D_PASSING_UNPROVEN'


def test_candidate_recheck_does_not_depend_on_a_instantaneous_speed_profile():
    class Planner:
        def __init__(self):
            self.called = False

        def build_maneuver(self, *args, **kwargs):
            self.called = True
            return 'candidate', {'reason': 'D_MANEUVER_READY'}

    node = DynamicOvertakeNode.__new__(DynamicOvertakeNode)
    node.nominal_speed_kmh = 10.0
    node.motion_pose = (0.0, 0.0, 0.0)
    node.motion_speed_kmh = 5.0
    node.planner = Planner()
    node.road = object()
    node.network = SimpleNamespace(
        boundaries=SimpleNamespace(swept_reason=lambda _: ''))
    node._rear_evidence = lambda _: {}
    candidate, debug = node._candidate(
        1_100_000_000, {'left': pair()}, 0.0, object(),
        {'source_stamp_ns': 1_000_000_000,
         'tracker_session_id': 'session'}, [], (), (), [])
    assert node.planner.called
    assert candidate == 'candidate'
    assert debug['reason'] == 'D_MANEUVER_READY'


def test_candidate_evaluation_keeps_follow_publication_budget():
    period = DynamicOvertakePlanner().config.candidate_evaluation_period_s
    assert period == 0.5
    assert not candidate_evaluation_due(
        1_000_000_000, 1_499_999_999, period)
    assert candidate_evaluation_due(
        1_000_000_000, 1_500_000_000, period)


def test_candidate_full_gate_is_submitted_without_blocking_plan_callback():
    class Executor:
        def __init__(self):
            self.submission = None

        def submit(self, *args):
            self.submission = args
            return SimpleNamespace(done=lambda: False)

    source = 1_000_000_000
    node = DynamicOvertakeNode.__new__(DynamicOvertakeNode)
    node.episode = SimpleNamespace(
        maneuver=None, generation=3, lead_id=7,
        tracker_session_id='session', last_attempt_source_ns=None,
        candidate_search_cursor=2)
    node.candidate_future = None
    node.candidate_context = None
    node.candidate_executor = Executor()
    node.planner = DynamicOvertakePlanner()
    node.candidate_geometry = object()
    node.motion_pose = (5.0, 0.0, 0.0)
    node.motion_speed_kmh = 20.0
    node.road = object()
    node.network = SimpleNamespace(
        boundaries=SimpleNamespace(swept_reason=lambda _: ''))
    node._rear_evidence = lambda _: {'proven': True}
    started = node._start_candidate_work(
        source + 100_000_000, {'left': pair()}, 0.0,
        SimpleNamespace(track={'id': 7}), {
            'source_stamp_ns': source,
            'tracker_session_id': 'session'}, [], (), (), [])
    assert started
    assert node.candidate_executor.submission is not None
    assert node.episode.last_attempt_source_ns == source
    assert node.candidate_context['source_ns'] == source


def test_candidate_worker_owns_distinct_geos_objects():
    from concurrent.futures import ThreadPoolExecutor
    from shapely.geometry import LineString, Polygon

    from edgenode_dynamic_overtake.candidate_worker import (
        initialize, static_geometry_snapshot)
    from edgenode_planning.hdmap_boundaries import HDMapBoundaries
    from edgenode_planning.road_corridor import VerifiedRoadCorridor

    road = VerifiedRoadCorridor.__new__(VerifiedRoadCorridor)
    road._exact_geometry = Polygon(((0, -5), (100, -5), (100, 5), (0, 5)))
    boundaries = HDMapBoundaries.__new__(HDMapBoundaries)
    boundaries.forbidden = []
    boundaries.cells = {}
    boundaries._physical_lines = (('edge', LineString(((0, -5), (100, -5)))),)
    boundaries._physical_geometry = boundaries._physical_lines[0][1]
    snapshot = static_geometry_snapshot(road, boundaries)
    planner = DynamicOvertakePlanner()
    with ThreadPoolExecutor(max_workers=1) as executor:
        thread_id, road_id, physical_id = executor.submit(
            initialize, snapshot, planner.config, planner.body).result()
    assert thread_id != __import__('threading').get_ident()
    assert road_id != id(road._exact_geometry)
    assert physical_id != id(boundaries._physical_geometry)


def test_completed_candidate_cannot_outlive_original_source_contract():
    source = 1_000_000_000

    class Finished:
        @staticmethod
        def done():
            return True

        @staticmethod
        def result():
            return (('candidate', {
                'reason': 'D_MANEUVER_READY', 'next_search_cursor': 1}), 25.0)

    node = DynamicOvertakeNode.__new__(DynamicOvertakeNode)
    node.timeout_ns = 600_000_000
    node.episode = SimpleNamespace(
        maneuver=None, generation=3, lead_id=7,
        tracker_session_id='session', candidate_search_cursor=0)
    node.candidate_future = Finished()
    node.candidate_context = {
        'generation': 3, 'lead_id': 7,
        'tracker_session_id': 'session', 'source_ns': source}
    node.last_candidate_work_ms = {}
    recorded = []
    node._record_candidate_outcome = lambda stamp, value: recorded.append(
        (stamp, value['reason']))
    candidate, debug = node._take_candidate_work(
        source + 600_000_001, {
            'source_stamp_ns': source + 100_000_000,
            'tracker_session_id': 'session'}, [], (), (),
        SimpleNamespace(track={'id': 7}))
    assert candidate is None
    assert debug['reason'] == 'D_CANDIDATE_RESULT_STALE'
    assert debug['candidate_worker_ms'] == 25.0
    assert debug['source_contract'] == {
        'result_source_age_s': 0.6,
        'source_is_int': True,
        'within_timeout': False,
        'tracker_session_matches': True,
        'latest_source_not_older': True,
        'lead_present': True,
        'lead_id_matches': True,
    }
    assert recorded == [(source, 'D_CANDIDATE_RESULT_STALE')]


def test_return_space_failure_refreshes_only_the_forward_pair_window():
    source = 1_000_000_000

    class Finished:
        @staticmethod
        def done():
            return True

        @staticmethod
        def result():
            return ((None, {
                'reason': 'D_PASSING_UNPROVEN',
                'checks': [{'reason': 'D_RETURN_SPACE_UNPROVEN'}],
                'next_search_cursor': 1,
            }), 20.0)

    node = DynamicOvertakeNode.__new__(DynamicOvertakeNode)
    node.timeout_ns = 600_000_000
    node.episode = SimpleNamespace(
        maneuver=None, generation=3, lead_id=7,
        tracker_session_id='session', candidate_search_cursor=0)
    node.candidate_future = Finished()
    node.candidate_context = {
        'generation': 3, 'lead_id': 7,
        'tracker_session_id': 'session', 'source_ns': source}
    node.last_candidate_work_ms = {}
    node.lane_pair_cache = {'key': 'old-forward-window'}
    node._record_candidate_outcome = lambda *args: None
    candidate, debug = node._take_candidate_work(
        source + 200_000_000, {
            'source_stamp_ns': source + 100_000_000,
            'tracker_session_id': 'session'}, [], (), (),
        SimpleNamespace(track={'id': 7}))
    assert candidate is None
    assert debug['checks'][0]['reason'] == 'D_RETURN_SPACE_UNPROVEN'
    assert node.lane_pair_cache is None


def test_committed_live_validation_uses_preserved_three_second_window(
        monkeypatch):
    planner = DynamicOvertakePlanner()
    lane = pair(300.0)
    points = tuple((float(x), 0.0, 0.0) for x in range(301))
    maneuver_plan = SimpleNamespace(
        geometry={'points': points}, pair=lane, lead_id=7)
    captured = {}

    def live_obstacle_safety(window, *args):
        captured['path'] = tuple(window)
        return {'ready': True, 'reason': 'D_LIVE_OBSTACLES_CLEAR'}

    def timed(window, *args, **kwargs):
        captured['timed'] = tuple(window)
        return {'ready': True, 'reason': 'D_TIMED_WINDOW_CLEAR'}

    monkeypatch.setattr(
        planner, 'live_obstacle_safety', live_obstacle_safety)
    monkeypatch.setattr(planner, '_prediction_tracks', lambda *args, **kwargs: [])
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.assess', timed)
    result = planner.validate_live(
        maneuver_plan, (25.0, 0.0, 0.0), 20.0, [], (), (),
        object(), lambda _: '', now_ns=1_100_000_000,
        source_ns=1_000_000_000)
    assert result['ready']
    assert result['live_validation_horizon_m'] == 20.0
    assert result['full_path_admission_proof_retained']
    assert result['immutable_map_and_boundary_proof_reused']
    assert captured['path'] == captured['timed']
    assert captured['path'][0][0] == 25.0
    assert captured['path'][-1][0] == 45.0
    assert len(captured['path']) < len(points)


def test_live_obstacle_window_keeps_current_raw_and_new_fixed_checks():
    from shapely.geometry import Polygon

    planner = DynamicOvertakePlanner()
    points = tuple((float(x), 0.0, 0.0) for x in range(21))
    current = Polygon(((-1, -1), (1, -1), (1, 1), (-1, 1)))
    assert planner.live_obstacle_safety(
        points, (0.0, 0.0, 0.0), (current,), ())['reason'] \
        == 'D_CURRENT_RAW_BODY_CONFLICT'
    future = Polygon(((9, -1), (11, -1), (11, 1), (9, 1)))
    assert planner.live_obstacle_safety(
        points, (0.0, 0.0, 0.0), (), (future,))['reason'] \
        == 'D_FIXED_OBSTACLE_CONFLICT'
    clear = planner.live_obstacle_safety(
        points, (0.0, 0.0, 0.0), (), ())
    assert clear['ready']
    assert clear['immutable_map_and_boundary_proof_reused']


def test_candidate_cursor_runs_one_full_gate_per_cycle(monkeypatch):
    planner = DynamicOvertakePlanner()
    source = 1_000_000_000
    lead, _ = planner.select_lead(
        pair().original, (5.0, 0.0, 0.0), 20.0,
        [track(source)], now_ns=source + 100_000_000, source_ns=source)
    monkeypatch.setattr(
        'edgenode_dynamic_overtake.planner.parallel_clearance',
        lambda *args, **kwargs: {
            'proven': True, 'selection_ready': True,
            'minimum_gap_m': 1.0})
    calls = []

    def rear(*args, **kwargs):
        calls.append(True)
        return {'proven': False, 'reason': 'D_REAR_RAW_RAY_COVERAGE_UNPROVEN'}

    monkeypatch.setattr(planner, 'rear_clearance', rear)
    candidate, debug = planner.build_maneuver(
        {'left': pair(), 'right': pair()}, (5.0, 0.0, 0.0), 0.0,
        5.0, lead, [], (), (), None, lambda _: '', {}, [],
        now_ns=source + 100_000_000, source_ns=source,
        tracker_session_id='session', search_cursor=4)
    assert candidate is None
    assert len(calls) == 1
    assert debug['checks'][0]['clearance_offset_m'] == 0.6
    assert debug['search_cursor'] == 4
    assert debug['next_search_cursor'] == 5
    assert debug['candidate_opportunity_count'] == 18
    assert debug['ready_candidate_count'] == 18


def test_rear_tracking_pairs_retained_raw_source_not_latest_arrival():
    tracking_source = 1_000_000_000
    history = {
        tracking_source: {'ray': 'matching'},
        tracking_source + 217_000_000: {'ray': 'latest'},
    }
    stamp, record = nearest_source_record(
        history, tracking_source, 200_000_000)
    assert stamp == tracking_source
    assert record['ray'] == 'matching'
    assert nearest_source_record(
        {tracking_source + 217_000_000: {'ray': 'latest'}},
        tracking_source, 200_000_000) is None


def test_rear_entry_reservation_includes_slow_start_acceleration_time():
    slow = rear_entry_reservation(38.0, 5.0, 18.0, 30.0, 12.0)
    fast = rear_entry_reservation(38.0, 18.0, 18.0, 30.0, 12.0)
    assert 12.0 < fast['rear_distance_m'] < slow['rear_distance_m'] < 80.0
    assert slow['entry_duration_s'] > 38.0 / (18.0 / 3.6)
    assert slow['acceleration_time_penalty_s'] > 0.0


def test_exact_source_mgeo_excludes_only_proven_unrelated_lane_prediction():
    source = 1_000_000_000
    row = track(source, motion='UNKNOWN')
    row['missed'] = False
    row['d_map_lane_evidence'] = {
        'evidence': 'CURRENT_SOURCE_FOOTPRINT_MGEO_LINK',
        'source_stamp_ns': source,
        'link_id': 'other',
        'lane_points': [(0.0, 7.0, 0.0), (80.0, 7.0, 0.0)],
        'c_lane_membership_flag_used': False,
    }
    path = [(0.0, 0.0, 0.0), (80.0, 0.0, 0.0)]
    assert not prediction_lane_relevant(
        row, path, {'original', 'adjacent'}, 2.5, 30.0)
    assert prediction_lane_relevant(
        row, path, {'other'}, 2.5, 30.0)
    stale = dict(row)
    stale['d_map_lane_evidence'] = dict(
        row['d_map_lane_evidence'], source_stamp_ns=source - 1)
    assert prediction_lane_relevant(
        stale, path, {'original', 'adjacent'}, 2.5, 30.0)


def test_lead_near_passing_speed_is_not_overtaken():
    planner = DynamicOvertakePlanner()
    source = 1_000_000_000
    lead, _ = planner.select_lead(
        pair().original, (5.0, 0.0, 0.0), 20.0,
        [track(source, speed_kmh=19.0)],
        now_ns=source + 100_000_000, source_ns=source)
    candidate, debug = planner.build_maneuver(
        {}, (5.0, 0.0, 0.0), 0.0, 20.0, lead, [], (), (),
        None, lambda _: '', {}, [], now_ns=source + 100_000_000,
        source_ns=source, tracker_session_id='session')
    assert candidate is None
    assert debug['reason'] == 'D_NO_POSITIVE_PASSING_SPEED'


def test_preserved_quintic_maneuver_and_return_extension_are_continuous():
    body = morai_sonata_collision_envelope()
    lane = pair()
    lead = track(speed_kmh=5.0)
    plan = maneuver(
        lane, (5.0, 0.0, 0.0), 0.0, 20.0, lead, body,
        initial_speed_kmh=20.0, entry_speed_kmh=18.0)
    extended = extend_return(lane, (5.0, 0.0, 0.0), 0.0, plan, 5.0)
    assert plan['approach_end_s'] < plan['entry_end_s'] < plan['return_start_s']
    assert extended['return_start_s'] == plan['return_start_s'] + 5.0
    assert extended['entry'] == plan['entry']
    assert extended['points'][0] == plan['points'][0]
    assert extended['points'][-1][1] == 0.0


def test_live_pair_endpoint_projection_is_bounded_before_geometry_sampling():
    lane = LanePair(
        [(0.0, 0.0, 0.0), (300.0, 0.0, 0.0)],
        [(2.0, 3.5, 0.0), (300.0, 3.5, 0.0)],
        [('native', 'adjacent')], 'left', [300.0])
    assert math.isfinite(transition_length(
        lane, (-1.0, 0.0, 0.0), 20.0))


def test_materialized_pair_retains_native_mgeo_rear_geometry():
    native = LanePair(
        [(-20.0, 0.0, 0.0), (100.0, 0.0, 0.0)],
        [(-20.0, 3.5, 0.0), (100.0, 3.5, 0.0)],
        [('native', 'adjacent')], 'left', [120.0])
    live = ReferenceLanePair(
        [(0.0, 0.0, 0.0), (80.0, 0.0, 0.0)], native)
    materialized = materialize_reference_pair(live)
    shifted = clearance_pair(
        materialized, 0.8, maximum_offset_m=0.8)
    assert shifted.rear_native_adjacent[0][0] == -20.0
    assert shifted.rear_native_adjacent[-1][0] == 100.0


def test_committed_maneuver_does_not_depend_on_a_path_specific_receipts():
    node = DynamicOvertakeNode.__new__(DynamicOvertakeNode)
    node.timeout_ns = 600_000_000
    now = __import__('time').monotonic_ns()
    node.episode = SimpleNamespace(maneuver=SimpleNamespace())
    node.progress_received_ns = now - node.timeout_ns - 1
    node.nominal_received_ns = now - node.timeout_ns - 1
    node.link_received_ns = now
    node.map_status_received_ns = now
    node.tracking_received_ns = now
    node.global_path = None
    node.progress_m = None
    node.current_link = 'adjacent'
    node.map_matched = True
    node._motion_ready = lambda _now_ns: True
    node._main_transaction = lambda _now_ns: ({}, {})
    assert node._acquisition_ready(1)
    node.episode = SimpleNamespace(maneuver=None)
    assert not node._acquisition_ready(1)


def test_clearance_thresholds_and_raw_rear_requirement_are_not_relaxed():
    planner = DynamicOvertakePlanner()
    lane = clearance_pair(pair(), 0.5)
    proof = parallel_clearance(
        lane, track(), morai_sonata_collision_envelope(), 0.1)
    assert proof['required_gap_m'] == 0.7
    assert proof['selection_required_gap_m'] == 0.85
    assert proof['live_collision_and_tracking_margin_m'] == 0.4
    rear = planner.rear_clearance(
        lane, (5.0, 0.0, 0.0), 20.0, {}, [],
        now_ns=1_100_000_000)
    assert not rear['proven']
    assert rear['reason'] == 'D_RAW_REAR_PAIR_UNAVAILABLE'


def test_exact_source_map_motion_can_prove_preserved_parallel_reserve():
    planner = DynamicOvertakePlanner()
    source = 1_000_000_000
    lead, _ = planner.select_lead(
        pair().original, (5.0, 0.0, 0.0), 20.0, [track(source)],
        now_ns=source + 100_000_000, source_ns=source)
    proof = parallel_clearance(
        clearance_pair(pair(), 0.8, maximum_offset_m=0.8), lead.track,
        morai_sonata_collision_envelope(), 0.1)
    assert proof['proven']
    assert proof['selection_ready']
    assert proof['required_gap_m'] == 0.7
    assert proof['selection_required_gap_m'] == 0.85


def test_ray_support_requires_measured_returns_beyond_the_target():
    source = 1_000_000_000
    target = np.array((-10.0, 2.0))
    unit = target / np.linalg.norm(target)
    orthogonal = np.array((-unit[1], unit[0]))
    points = []
    for offset in (-0.02, 0.02):
        xy = 15.0 * unit + offset * orthogonal
        points.append((xy[0], xy[1], -1.0))
    ray = RaySupport(points, source)
    assert ray.support(target, now_ns=source + 100_000_000)['proven']
    assert not ray.support(target, now_ns=source + 700_000_000)['proven']


def test_transition_length_retains_body_heading_clearance_scaling():
    original = pair()
    shifted = clearance_pair(original, 0.5)
    assert transition_length(shifted, (5.0, 0.0, 0.0), 20.0) > transition_length(
        original, (5.0, 0.0, 0.0), 20.0)
