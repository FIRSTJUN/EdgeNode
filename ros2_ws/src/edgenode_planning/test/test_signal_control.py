import json
import math

import pytest

from edgenode_planning.planning_fsm import PlanningFSM
from edgenode_planning.signal_control import SignalControl
from edgenode_planning.traffic_light_gate import route_digest


ROUTE = dict(points=[[0., 0.], [100., 0.], [200., 0.]],
             link_ids=['approach', 'junction'], goal_node_id='goal')


def make_control(tmp_path, movement='straight'):
    config = dict(schema=4, mode='REVIEWED_ROUTE_STOPLINES', route_node_ids=['goal'],
                  ego_roi=dict(camera_topic='/camera/image/compressed', camera_frame_id='Camera-1',
                               image_size=[640, 480], roi_xyxy_norm=[.45, 0., .70, .45],
                               min_confidence=.5),
                  stop_policy=dict(deceleration_mps2=1.5, reaction_sec=1.,
                                   reference_stop_margin_m=5., approach_m=100.),
                  stop_lines={'line': dict(directed_link_pair=ROUTE['link_ids'], movement=movement,
                                           xy=[[100., -3.], [100., 3.]], signal_candidates=[])},
                  routes=[dict(sha256=route_digest(ROUTE['points']), link_ids=ROUTE['link_ids'],
                               stops=[dict(id='line', link_index=0, arc_m=100., heading_rad=0.)])])
    path = tmp_path / 'associations.json'
    path.write_text(json.dumps(config))
    return SignalControl(path)


def observe(control, stamp, label, valid=True, lamp_evidence=None):
    predictions = [] if label is None else [
        dict(label=label, confidence=.9, x=330., y=50., w=24., h=12., lamp_evidence=lamp_evidence)]
    control.observe_detection(json.dumps(dict(stamp=dict(sec=stamp // 10**9,
        nanosec=stamp % 10**9), frame_id='Camera-1', image_width=640, image_height=480,
        position_frame='image_pixels', valid=valid, predictions=predictions)), stamp)


def tick(control, now, *, progress=95., route=ROUTE, speed_stamp=None):
    return control.decision(route=route, progress=progress, speed_kmh=0.,
                            speed_stamp=now if speed_stamp is None else speed_stamp, now=now,
                            heading_diff=0., waypoints=['goal'], ego_yaw=0.)


def test_signal_release_preserves_existing_speed_bounds(tmp_path):
    control = make_control(tmp_path)
    observe(control, 10**9, 'red')
    stop = tick(control, 10**9)
    assert stop['reason'] == 'RED_ACTIVE_STOPLINE'
    assert control.limit(20., stop) == 0.
    for now in (1_150_000_000, 1_300_000_000, 1_450_000_000, 1_600_000_000):
        observe(control, now, 'green')
        green = tick(control, now)
    assert green['reason'] == 'GREEN_RELEASE'
    assert [control.limit(value, green) for value in (0., 6., 12., 60.)] == [0., 6., 12., 20.]
    fsm = PlanningFSM()
    common = dict(localization_ready=True, map_match_ready=True, global_path_ready=True,
                  local_path_ready=True, speed_ready=True, drive_status='ACTIVE',
                  obstacle_avoid_requested=True, traffic_stop_requested=False)
    assert fsm.update(**common) == fsm.OBSTACLE_AVOID
    assert fsm.update(**common, emergency_stop_requested=True) == fsm.EMERGENCY_STOP
    assert fsm.update(**common, goal_reached=True) == fsm.GOAL_REACHED


def test_fail_closed_on_invalid_route_and_stale_speed(tmp_path):
    control = make_control(tmp_path)
    for decision in (
        tick(control, 10**9, route=None),
        tick(control, 10**9, route=dict(ROUTE, points=[[0., 0.], [200., 0.]])),
        tick(control, 10**9, speed_stamp=1),
        tick(SignalControl(''), 10**9),
    ):
        assert decision['binding_failure_reason']
        assert decision['hold'] and control.limit(20., decision) == 0.


def test_scalar_status_stale_boxes_and_wrong_direction_cannot_release(tmp_path):
    for movement in ('left', 'right'):
        control = make_control(tmp_path, movement)
        for now in (10**9, 1_150_000_000, 1_300_000_000, 1_450_000_000):
            control.observe_state('GREEN', now)
            observe(control, now, 'green')
            assert tick(control, now)['hold']
        for now in (1_600_000_000, 1_750_000_000, 1_900_000_000, 2_050_000_000):
            observe(control, now, 'left_green')
            decision = tick(control, now)
        assert decision['hold'] == (movement == 'right')
        assert tick(control, 2_650_000_001)['hold']
        observe(control, 2_750_000_000, 'left_green', valid=False)
        assert tick(control, 2_750_000_000)['hold']


def test_map_catalog_uses_directed_occurrences_and_current_geometry(tmp_path):
    from edgenode_planning.route_stopline_fallback import map_associations
    from hashlib import sha256

    old = make_control(tmp_path)
    config = dict(old.gate.config, schema=5, mode='REVIEWED_MAP_STOPLINES',
                  coverage_reviewed=True, uncontrolled_link_ids=['junction', 'return'],
                  controlled_links={'approach': {'junction': dict(
                      id='line', movement='left', xy=[[10., -3.], [10., 3.]],
                      approach_heading_rad=0., signal_candidates=['left-head'],
                      camera_roi=dict(roi_xyxy_norm=[.45, 0., .70, .45]))}})
    config['stop_policy']['front_offset_m'] = 2.
    names = ['node_set.json', 'link_set.json', 'global_info.json']
    names += [layer + ext for layer in ('B2_SURFACELINEMARK', 'C1_TRAFFICLIGHT')
              for ext in ('.shp', '.dbf', '.shx', '.prj')]
    for name in names:
        (tmp_path / name).write_text('test map source')
    config['map_files_sha256'] = {name: sha256((tmp_path / name).read_bytes()).hexdigest() for name in names}
    path = tmp_path / 'map-signals.json'
    path.write_text(json.dumps(config))
    control = SignalControl(path, mgeo_dir=tmp_path, boundary_dir=tmp_path)
    route = dict(points=[[0., 1.], [20., 1.], [20., 5.], [0., 1.],
                         [20., 1.], [20., 5.]],
                 link_ids=['approach', 'junction', 'return', 'approach', 'junction'],
                 link_point_ranges=[(0, 1), (1, 2), (2, 3), (3, 4), (4, 5)])
    entries = map_associations(config, route)
    assert len(entries) == 2
    assert entries[0]['stop_arc_m'] == 10.
    assert entries[1]['stop_arc_m'] > entries[0]['stop_arc_m']
    for now in (10**9, 1_150_000_000, 1_300_000_000):
        observe(control, now, 'green')
        assert tick(control, now, progress=3., route=route)['hold']
    for now in (1_450_000_000, 1_600_000_000, 1_750_000_000):
        observe(control, now, 'left_green')
        green = tick(control, now, progress=3., route=route)
    assert green['reason'] == 'GREEN_RELEASE'
    assert tick(control, 2_260_000_000, progress=3., route=route)['hold']
    for now, progress in ((2_360_000_000, 3.), (2_510_000_000, 3.), (2_660_000_000, 3.),
                          (2_760_000_000, 5.), (2_860_000_000, 7.), (2_960_000_000, 9.)):
        observe(control, now, 'left_green')
        next_signal = tick(control, now, progress=progress, route=route)
    assert next_signal['stop_arc_m'] == entries[1]['stop_arc_m']
    assert next_signal['reason'] != 'GREEN_RELEASE'
    bad_route = dict(route, link_ids=['approach', 'return', 'return', 'approach', 'junction'])
    assert tick(control, 3_100_000_000, progress=3., route=bad_route)['hold']
    (tmp_path / 'link_set.json').write_text('changed map source')
    invalid = SignalControl(path, mgeo_dir=tmp_path, boundary_dir=tmp_path)
    assert tick(invalid, 3_000_000_000, progress=3., route=route)['reason'] == (
        'MAP_SIGNAL_SOURCE_MISSING_OR_MISMATCHED')


@pytest.mark.parametrize(('movement', 'state', 'lit', 'allowed'), [
    ('straight', 'green', ('green',), True),
    ('left', 'green', ('green',), False),
    ('straight', 'left_red', ('red', 'left_arrow'), False),
    ('left', 'left_red', ('red', 'left_arrow'), True),
    ('straight', 'left_green', ('green', 'left_arrow'), True),
    ('left', 'left_green', ('green', 'left_arrow'), True),
    ('right', 'left_green', ('green', 'left_arrow'), False),
    ('left', 'left_green', ('left_arrow',), False),
    ('straight', 'green', ('red',), False),
    ('straight', 'red', ('red',), False),
    ('left', 'yellow', ('yellow',), False),
])
def test_fused_permission_uses_direction_and_distinct_frames(tmp_path, movement, state, lit, allowed):
    from edgenode_planning.signal_fusion import HORIZONTAL_RYLG, LAMPS

    control = make_control(tmp_path, movement)
    control.gate.require_lamp_fusion = True
    control.gate.config['stop_lines']['line']['lamp_layout'] = HORIZONTAL_RYLG
    evidence = dict(layout=HORIZONTAL_RYLG, valid=True, lamps={lamp: lamp in lit for lamp in LAMPS})
    for stamp in (10**9, 10**9, 1_150_000_000):
        observe(control, stamp, state, lamp_evidence=evidence)
        assert tick(control, stamp)['hold']
    observe(control, 1_300_000_001, state, lamp_evidence=evidence)
    released = tick(control, 1_300_000_001)
    assert released['hold'] == (not allowed)
    if allowed:
        assert control.limit(6., released) == (4. if movement == 'left' else 6.)
        assert control.limit(60., released) == (4. if movement == 'left' else 20.)
    assert tick(control, 1_900_000_001)['hold']
    observe(control, 2_000_000_000, None, valid=False)
    assert tick(control, 2_000_000_000)['hold']


def test_fused_permission_keeps_unreviewed_layout_and_pending_release_stopped(tmp_path):
    from edgenode_planning.signal_fusion import HORIZONTAL_RYLG, LAMPS

    control = make_control(tmp_path, 'left')
    control.gate.require_lamp_fusion = True
    assert tick(control, 10**9)['reason'] == 'REVIEWED_LAMP_LAYOUT_REQUIRED'
    control = make_control(tmp_path, 'left')
    control.gate.require_lamp_fusion = True
    control.gate.config['stop_lines']['line'].update(lamp_layout=HORIZONTAL_RYLG,
                                                    signal_release_pending=True)
    evidence = dict(layout=HORIZONTAL_RYLG, valid=True,
                    lamps={lamp: lamp in ('green', 'left_arrow') for lamp in LAMPS})
    for stamp in (10**9, 1_150_000_000, 1_300_000_001):
        observe(control, stamp, 'left_green', lamp_evidence=evidence)
        result = tick(control, stamp)
        assert result['hold'] and result['reason'] == 'LEFT_SIGNAL_BINDING_UNVERIFIED'


def test_straight_profile_requires_route_pose_and_fresh_empty_scene(monkeypatch):
    from edgenode_planning.signal_control import MORAI_STRAIGHT_TRIAL_LINKS, MORAI_STRAIGHT_TRIAL_MAP
    from edgenode_planning.route_stopline_fallback import MAP_MODE

    route = {'link_ids': list(MORAI_STRAIGHT_TRIAL_LINKS)}
    now = 5_000_000_000
    control = SignalControl('', morai_straight_speed_trial=True)
    control.reviewed = True
    control.gate.config = {'mode': MAP_MODE,
                           'map_files_sha256': {'link_set.json': MORAI_STRAIGHT_TRIAL_MAP},
                           'uncontrolled_link_ids': list(MORAI_STRAIGHT_TRIAL_LINKS)}
    signal = dict(hold=False, phase='CLEARED', speed_cap_kmh=None, binding_failure_reason=None)
    monkeypatch.setattr(control.gate, 'decision', lambda *args, **kwargs: dict(signal))
    monkeypatch.setattr(control.gate, 'morai_scene_clear', lambda _: True)
    control.gate.payload = {'source_stamp_ns': now, 'frame_id': 'Camera-1',
                            'image_size': [640, 480], 'detections': []}
    control.gate.received = now
    kwargs = dict(route=route, progress=100., speed_kmh=30., speed_stamp=now, now=now,
                  heading_diff=0., waypoints=[], ego_yaw=0.,
                  current_link=MORAI_STRAIGHT_TRIAL_LINKS[0], map_distance=.1)

    def limit(**override):
        return control.limit(60., control.decision(**(kwargs | override)))

    assert limit() == 50.
    assert limit(route={'link_ids': [MORAI_STRAIGHT_TRIAL_LINKS[0]]}) == 0.
    assert limit(current_link='other') == 0.
    assert limit(progress=330.) == 0.
    monkeypatch.setattr(control.gate, 'morai_scene_clear', lambda _: False)
    assert limit() == 0.
    monkeypatch.setattr(control.gate, 'morai_scene_clear', lambda _: True)
    control.gate.payload['detections'] = [{
        'class_name': 'red',
        'confidence': .537,
        'box_xyxy': [353.61, 160.38, 365.54, 166.44],
        'lamp_evidence': {'valid': False, 'reason': 'INSUFFICIENT_RESOLUTION_OR_ASPECT'},
    }]
    observed = control.decision(**kwargs)
    assert observed['phase'] == 'CLEARED'
    assert observed['straight_trial_blocker'] == 'STRAIGHT_TRIAL_SIGNAL_EVIDENCE_UNVERIFIED'
    assert observed['straight_trial_camera_stamp_ns'] == now
    assert observed['straight_trial_camera_detection_count'] == 1
    assert limit() == 0.
    control.gate.payload['detections'] = []
    signal.update(hold=True, speed_cap_kmh=0.)
    assert limit() == 0.
    signal.update(hold=False, speed_cap_kmh=None)
    control.morai_straight_speed_trial = False
    assert limit() == 20.


def test_straight_scene_allows_only_the_reviewed_stationary_signs():
    from types import SimpleNamespace
    from edgenode_planning.traffic_light_gate import TrafficLightGate

    def sign(name, x, vx=0.):
        return SimpleNamespace(name=name, position=SimpleNamespace(x=x, y=0.),
                               velocity=SimpleNamespace(x=vx, y=0.))

    def publish(gate, stamp, signs, expected=()):
        sec, nanosec = divmod(stamp, 10**9)
        msg = SimpleNamespace(
            header=SimpleNamespace(frame_id='ObjectInfo',
                                   stamp=SimpleNamespace(sec=sec, nanosec=nanosec)),
            num_of_npcs=0, num_of_pedestrian=0, num_of_obstacle=len(signs),
            npc_list=[], pedestrian_list=[], obstacle_list=signs,
        )
        gate.observe_morai_objects(msg, stamp, expected)

    expected = (('KR_Sign_SL_30', 5., 0.), ('KR_Sign_SL_50', 95., 0.),
                ('KR_Sign_SL_30', 195., 0.))
    signs = [sign(name, x) for name, x, _ in expected]
    gate = TrafficLightGate()
    for stamp in range(10**9, 3_100_000_000, 100_000_000):
        publish(gate, stamp, signs, expected)
    assert gate.morai_scene_clear(3_000_000_000)
    publish(gate, 3_100_000_000, signs)
    assert not gate.morai_scene_clear(3_100_000_000)
    publish(gate, 3_200_000_000, [*signs[:2], sign('KR_Sign_SL_30',195.,.1)], expected)
    assert not gate.morai_scene_clear(3_200_000_000)


def test_downstream_demo_reuses_straight_trial_safety_conditions(tmp_path, monkeypatch):
    from edgenode_planning.signal_control import MORAI_STRAIGHT_TRIAL_LINKS, MORAI_STRAIGHT_TRIAL_MAP

    make_control(tmp_path)
    path = tmp_path / 'associations.json'
    config = json.loads(path.read_text())
    config['straight_trial_sign_scenario'] = 'sequence_downstream'
    config['straight_trial_speed_sign_fixtures'] = [
        ['KR_Sign_SL_30', 1., 0.], ['KR_Sign_SL_50', 2., 0.], ['KR_Sign_SL_30', 3., 0.],
    ]
    path.write_text(json.dumps(config))
    control = SignalControl(path, morai_straight_speed_trial=True, morai_straight_sign_trial=True)
    control.gate.config.update(mode='REVIEWED_MAP_STOPLINES',
                               map_files_sha256={'link_set.json': MORAI_STRAIGHT_TRIAL_MAP},
                               uncontrolled_link_ids=list(MORAI_STRAIGHT_TRIAL_LINKS))
    links = MORAI_STRAIGHT_TRIAL_LINKS[1:]
    decision = {'phase': 'CLEARED', 'speed_cap_kmh': None}
    monkeypatch.setattr(control.gate, 'morai_scene_clear', lambda now: True)
    control.gate.received = 10**9
    control.gate.payload = dict(source_stamp_ns=10**9, frame_id='Camera-1', image_size=[640, 480], detections=[])
    assert control.straight_trial_blocker(dict(link_ids=links), links[0], .1, 1., 100., True,
                                         10**9, decision) is None
    assert control.straight_trial_blocker(dict(link_ids=links[::-1]), links[0], .1, 1., 100., True,
                                         10**9, decision) == 'STRAIGHT_TRIAL_ROUTE_UNVERIFIED'
    assert control.straight_trial_blocker(dict(link_ids=links), links[1], .1, 1., 166., True,
                                         10**9, decision) == 'STRAIGHT_TRIAL_POSE_UNVERIFIED'
    control.gate.payload['detections'] = [{'class': 'red'}]
    assert control.straight_trial_blocker(dict(link_ids=links), links[0], .1, 1., 100., True,
                                         1_100_000_000, decision) == 'STRAIGHT_TRIAL_SIGNAL_EVIDENCE_UNVERIFIED'


def test_single_link_demo_omits_only_duplicate_camera_candidate_stop(tmp_path, monkeypatch):
    from edgenode_planning.signal_control import MORAI_STRAIGHT_TRIAL_LINKS, MORAI_STRAIGHT_TRIAL_MAP

    make_control(tmp_path)
    path = tmp_path / 'associations.json'
    config = json.loads(path.read_text())
    config.update(straight_trial_sign_scenario='sequence_single_link',
                  straight_trial_speed_sign_fixtures=[
                      ['KR_Sign_SL_30', 1., 0.], ['KR_Sign_SL_50', 2., 0.],
                      ['KR_Sign_SL_30', 3., 0.],
                  ])
    path.write_text(json.dumps(config))
    control = SignalControl(path, morai_straight_speed_trial=True, morai_straight_sign_trial=True)
    links = MORAI_STRAIGHT_TRIAL_LINKS
    control.gate.config.update(mode='REVIEWED_MAP_STOPLINES',
                               map_files_sha256={'link_set.json': MORAI_STRAIGHT_TRIAL_MAP},
                               uncontrolled_link_ids=list(links))
    now = 2_000_000_000
    control.gate.received = now
    control.gate.payload = dict(source_stamp_ns=now, frame_id='Camera-1', image_size=[640, 480],
                                detections=[{'class_name': 'red'}])
    signal = dict(phase='CLEARED', hold=False, speed_cap_kmh=None, binding_failure_reason=None)
    monkeypatch.setattr(control.gate, 'decision', lambda *args, **kwargs: dict(signal))
    monkeypatch.setattr(control.gate, 'morai_scene_clear', lambda now: True)
    kwargs = dict(route=dict(link_ids=links), current_link=links[0], map_distance=.1,
                  heading_diff=1., progress=100., speed_kmh=30., speed_stamp=now,
                  now=now, waypoints=[], ego_yaw=0.)

    def decision(**overrides):
        return control.decision(**(kwargs | overrides))

    assert control.limit(50., decision()) == 50.
    assert decision()['straight_trial_camera_detection_count'] == 1
    assert decision(route=dict(link_ids=links[1:]))['straight_trial_blocker'] == (
        'STRAIGHT_TRIAL_ROUTE_UNVERIFIED')
    assert decision(current_link=links[1])['straight_trial_blocker'] == 'STRAIGHT_TRIAL_POSE_UNVERIFIED'
    assert decision(progress=158.)['straight_trial_blocker'] == 'STRAIGHT_TRIAL_POSE_UNVERIFIED'
    assert decision(now=now + 501_000_000)['straight_trial_blocker'] == (
        'STRAIGHT_TRIAL_SIGNAL_EVIDENCE_UNVERIFIED')
    monkeypatch.setattr(control.gate, 'morai_scene_clear', lambda now: False)
    assert decision()['straight_trial_blocker'] == 'STRAIGHT_TRIAL_SCENE_UNVERIFIED'
    signal.update(phase='WAITING_SIGNAL', hold=True, speed_cap_kmh=0., reason='RED_ACTIVE_STOPLINE')
    red = decision()
    assert red['reason'] == 'RED_ACTIVE_STOPLINE'
    assert control.limit(50., red) == 0.


def test_clear_road_option_preserves_review_and_signal_holds(monkeypatch):
    control = SignalControl('', reviewed_clear_speed_kmh=60.)
    control.reviewed = True
    control.gate.config = dict(mode='REVIEWED_MAP_STOPLINES',
                               uncontrolled_link_ids=['a', 'b'],
                               reviewed_clear_speed_links=['a', 'b'])
    now = 2_000_000_000
    control.gate.received = now
    control.gate.payload = dict(source_stamp_ns=now, frame_id='Camera-1', image_size=[640, 480])
    stock = dict(phase='CLEARED', hold=False, speed_cap_kmh=None, binding_failure_reason=None)
    monkeypatch.setattr(control.gate, 'decision', lambda *args, **kwargs: dict(stock))

    def limit(**overrides):
        args = dict(route={'link_ids': ['a', 'b']}, progress=20., speed_kmh=20., speed_stamp=now,
                    now=now, heading_diff=0., waypoints=[], ego_yaw=0., current_link='a')
        return control.limit(60., control.decision(**(args | overrides)))

    assert limit() == 60.
    assert limit(route={'link_ids': ['a', 'unreviewed']}) == 20.
    assert limit(current_link='wrong') == 20.
    assert limit(now=now + 501_000_000) == 20.
    control.gate.config['reviewed_clear_speed_links'] = 'a'
    assert limit() == 20.
    control.gate.config['reviewed_clear_speed_links'] = ['a', 'b']
    stock.update(phase='CRUISE_BEFORE_APPROACH')
    assert limit() == 20.
    stock.update(phase='WAITING_SIGNAL', hold=True, speed_cap_kmh=0.)
    assert limit() == 0.


@pytest.mark.parametrize('outgoing, expected', [
    ([(0., 0.), (8., 0.)], 'straight'),
    ([(0., 0.), (0., 8.)], 'left'),
    ([(0., 0.), (0., -8.)], 'right'),
    ([(0., 0.), (-8., 0.)], 'u_turn'),
    ([(0., 0.), (1., 0.)], None),
])
def test_connector_geometry_is_independent_of_route_identity(outgoing, expected):
    from edgenode_planning.route_stopline_fallback import connector_geometry

    assert connector_geometry(0., outgoing)[0] == expected


def test_same_reviewed_straight_head_retains_round_green_without_granting_left(tmp_path):
    from edgenode_planning.signal_fusion import HORIZONTAL_RYLG, LAMPS

    control = make_control(tmp_path)
    control.gate.require_lamp_fusion = True
    control.gate.config['stop_lines']['line'].update(
        lamp_layout=HORIZONTAL_RYLG, signal_candidates=[{'id': 'reviewed'}])
    evidence = dict(layout=HORIZONTAL_RYLG, valid=True,
                    lamps={lamp: lamp in ('green', 'left_arrow') for lamp in LAMPS})
    for i, label in enumerate(('left_green', 'green', 'left_green', 'green')):
        now = 1_000_000_000 + 110_000_000 * i
        observe(control, now, label, lamp_evidence=evidence)
        result = tick(control, now)
    assert result['reason'] == 'GREEN_RELEASE'
    assert result['lamp_permissions']['reason'] == 'ROUND_GREEN_AGREEMENT'
    assert not result['lamp_permissions']['left_turn_allowed']
    now += 110_000_000
    observe(control, now, 'green', lamp_evidence=dict(
        evidence, lamps=dict(evidence['lamps'], red=True)))
    invalid = tick(control, now)
    assert invalid['hold'] and not invalid['green_frames']


@pytest.mark.parametrize('offset, expected', [(0., True), (45., False)])
def test_mixed_green_boxes_must_be_same_head(tmp_path, offset, expected):
    from edgenode_planning.signal_fusion import HORIZONTAL_RYLG, LAMPS

    control = make_control(tmp_path)
    control.gate.require_lamp_fusion = True
    control.gate.config['stop_lines']['line'].update(
        lamp_layout=HORIZONTAL_RYLG, signal_candidates=[{'id': 'reviewed'}])
    evidence = dict(layout=HORIZONTAL_RYLG, valid=True,
                    lamps={lamp: lamp in ('green', 'left_arrow') for lamp in LAMPS})
    for i in range(5):
        now = 1_000_000_000 + i * 110_000_000
        control.observe_detection(json.dumps(dict(
            stamp=dict(sec=1, nanosec=i * 110_000_000), frame_id='Camera-1',
            image_width=640, image_height=480, position_frame='image_pixels', valid=True,
            predictions=[dict(label=label, confidence=.88, x=x, y=50., w=24., h=12.,
                              lamp_evidence=evidence)
                         for label, x in [('green', 330.), ('left_green', 330. + offset)]])), now)
        result = tick(control, now)
    assert (result['reason'] == 'GREEN_RELEASE') is expected


@pytest.mark.parametrize('crossing_problem', [None, 'lamp_lost', 'path_invalid', 'stale_authorization', 'red_before', 'red_at_crossing'])
def test_mapped_intersection_requires_spatial_crossing_after_permission(tmp_path, crossing_problem):
    from edgenode_planning.signal_fusion import HORIZONTAL_RYLG, LAMPS

    control = make_control(tmp_path)
    control.gate.require_lamp_fusion = True
    config = control.gate.config
    config.update(schema=5, mode='REVIEWED_MAP_STOPLINES', coverage_reviewed=True,
                  uncontrolled_link_ids=['connector', 'exit'])
    config['stop_policy'].update(front_offset_m=2., reference_stop_margin_m=1.)
    config['controlled_links'] = {'approach': {'connector': dict(
        id='line', movement='straight', xy=[[10., -3.], [10., 3.]],
        approach_heading_rad=0., signal_candidates=['head'], lamp_layout=HORIZONTAL_RYLG,
        camera_roi=dict(roi_xyxy_norm=[.45, 0., .70, .45]))}}
    route = dict(points=[[0., 0.], [10., 0.], [15., 0.], [30., 0.]],
                 link_ids=['approach', 'connector', 'exit'],
                 link_point_ranges=[(0, 1), (1, 2), (2, 3)])
    evidence = dict(layout=HORIZONTAL_RYLG, valid=True, lamps={key: key=='green' for key in LAMPS})

    def tick_at(now, progress, label, link='approach', path_verified=True):
        observe(control, now, label, valid=label is not None,
                lamp_evidence=(dict(evidence, lamps={key: key=='red' for key in LAMPS})
                               if label == 'red' else evidence if label else None))
        return control.decision(route=route, progress=progress, speed_kmh=8.,
                                speed_stamp=now, now=now, heading_diff=0., waypoints=[],
                                ego_yaw=0., current_link=link, path_verified=path_verified)

    for t in (1_000_000_000, 1_110_000_000, 1_220_000_000, 1_330_000_000):
        approach = tick_at(t, 7.4, 'green')
    assert approach['intersection_stage'] == 'ENTRY_AUTHORIZED'
    if crossing_problem == 'red_before':
        assert tick_at(1_440_000_000, 7.7, 'red')['hold']
    if crossing_problem == 'lamp_lost':
        stopped = tick_at(1_440_000_000, 7.7, None)
        assert stopped['stop_requested'] and stopped['intersection_stage'] == 'VERIFYING_DIRECTION'
    crossing_time = 1_900_000_000 if crossing_problem == 'stale_authorization' else 1_550_000_000
    crossed = tick_at(crossing_time, 8.1, 'red' if crossing_problem == 'red_at_crossing' else None, path_verified=crossing_problem != 'path_invalid')
    if crossing_problem not in (None, 'red_at_crossing'):
        assert crossed['intersection_stage'] == 'CROSSING_UNVERIFIED'
        assert crossed['hold'] and crossed['speed_cap_kmh'] == 0.
        return
    assert crossed['intersection_stage'] == 'STOP_LINE_CROSSED'
    assert crossed['intersection_crossing']['crossed_at_m'] == 8.1
    for i, progress in enumerate((9., 10., 11., 12., 13., 14.), 1):
        inside = tick_at(1_550_000_000 + i * 100_000_000, progress, 'red' if i % 2 else None,
                         link='connector' if progress >= 10. else 'approach')
        assert inside['intersection_stage'] == 'INTERSECTION_TRAVERSAL'
        assert not inside['hold'] and inside['active_stopline_id'] is None
        assert inside['intersection_crossing']['crossed_at_m'] == 8.1
    assert tick_at(2_250_000_000, 15.1, None, link='exit')['intersection_stage'] == 'INTERSECTION_EXITED'
    assert tick_at(2_350_000_000, 15.5, None, link='exit')['intersection_stage'] == 'ROAD_CRUISE'


def test_weak_arrow_never_grants_left_or_overrides_round_lamps():
    from edgenode_planning.signal_fusion import HORIZONTAL_RYLG, signal_permissions

    evidence = dict(layout=HORIZONTAL_RYLG, valid=False, reason='WEAK_LAMP',
                    weak_slots=['left_arrow'],
                    lamps=dict(red=False, yellow=False, green=True, left_arrow=False))
    assert not signal_permissions('GREEN', evidence, HORIZONTAL_RYLG)['valid']
    fused = signal_permissions('GREEN', evidence, HORIZONTAL_RYLG, same_head_straight=True)
    assert fused['straight_allowed'] and not fused['left_turn_allowed']
    assert not signal_permissions('RED', evidence, HORIZONTAL_RYLG, same_head_straight=True)['valid']
    evidence['lamps']['red'] = True
    assert not signal_permissions('GREEN', evidence, HORIZONTAL_RYLG, same_head_straight=True)['valid']


def test_weak_arrow_requires_independent_component_and_matching_left_label():
    from edgenode_planning.signal_fusion import HORIZONTAL_RYLG, signal_permissions

    evidence = dict(layout=HORIZONTAL_RYLG, valid=False, reason='WEAK_LAMP',
                    weak_slots=['left_arrow'], isolated_arrow=True,
                    lamps=dict(red=False, yellow=False, green=True, left_arrow=False))
    assert not signal_permissions('GREEN', evidence, HORIZONTAL_RYLG,
                                  same_head_left=True)['left_turn_allowed']
    assert not signal_permissions('LEFT_GREEN', evidence, HORIZONTAL_RYLG)['left_turn_allowed']
    assert signal_permissions('LEFT_GREEN', evidence, HORIZONTAL_RYLG,
                              same_head_left=True)['left_turn_allowed']
    evidence['isolated_arrow'] = False
    assert not signal_permissions('LEFT_GREEN', evidence, HORIZONTAL_RYLG,
                                  same_head_left=True)['left_turn_allowed']


def test_local_authority_ends_before_unknown_even_with_green(tmp_path):
    control = make_control(tmp_path)
    gate = control.gate
    gate.config.update(mode='REVIEWED_MAP_STOPLINES', schema=5, coverage_reviewed=True,
                       uncontrolled_link_ids=[], controlled_links={})
    gate.config['stop_policy']['front_offset_m'] = 3.
    gate.road_limits = {'approach': None}
    route = dict(ROUTE, link_point_ranges=[(0, 1), (1, 2)])
    cruise = tick(control, 10**9, progress=0., route=route)
    assert not cruise['hold'] and cruise['unreviewed_link'] == 'junction'
    assert cruise['speed_cap_kmh'] > 0
    for i, station in enumerate([90., 92., 100.]):
        gate.reset()
        now = (i+2)*10**9
        observe(control, now, 'green')
        result = tick(control, now, progress=station, route=route)
        assert result['hold'] == (station >= 92.)
        assert result['reason'] == 'UNREVIEWED_SIGNAL_LINK'
        assert result['speed_cap_kmh'] < cruise['speed_cap_kmh']


def test_unreviewed_braking_cannot_rearm_when_speed_falls(tmp_path):
    gate = make_control(tmp_path).gate
    gate.config.update(mode='REVIEWED_MAP_STOPLINES', schema=5, coverage_reviewed=True,
                       uncontrolled_link_ids=['approach'], controlled_links={})
    gate.config['stop_policy']['front_offset_m'] = 3.
    route = dict(ROUTE, link_point_ranges=[(0, 1), (1, 2)])
    assert gate.decision(True, route, 83., 5., 10**9)['hold']
    assert gate.decision(True, route, 84., 0., 1_200_000_000)['hold']


def camera_first_control(tmp_path):
    control = make_control(tmp_path)
    gate = control.gate
    gate.camera_first_unreviewed = True
    gate.require_lamp_fusion = True
    gate.config.update(mode='REVIEWED_MAP_STOPLINES', schema=5, coverage_reviewed=True,
                       uncontrolled_link_ids=['junction'], controlled_links={})
    gate.config['stop_policy']['front_offset_m'] = 3.
    gate.road_limits = {'A219BS010477': 100.}
    route = dict(ROUTE, link_ids=['A219BS010477', 'junction'],
                 points=[[0., 0.], [100., 0.], [100., -30.]], link_point_ranges=[(0, 1), (1, 2)])
    return control, route


def empty_view(control, now, *, stamp=None, visible=True, veto=False, frame_id='Camera-1'):
    stamp = now if stamp is None else stamp
    control.observe_detection(json.dumps(dict(
        state='UNKNOWN', stamp=dict(sec=stamp // 10**9, nanosec=stamp % 10**9),
        frame_id=frame_id, image_width=640, image_height=480, position_frame='image_pixels',
        valid=False, predictions=[], intersection_view=dict(visible=visible, lamp_veto=veto))), now)


def test_camera_first_empty_view_removes_only_map_cap(tmp_path):
    control, route = camera_first_control(tmp_path)
    for i, progress in enumerate((90., 92., 94.)):
        now = 10**9 + i*100_000_000
        empty_view(control, now)
        result = tick(control, now, progress=progress, route=route)
        assert result['deferred_unreviewed_link'] == 'A219BS010477'
        assert result['state'] == 'UNKNOWN' and not result['hold']
        assert result['speed_cap_kmh'] is None and 'boundary_cap_kmh' not in result
        assert control.limit(10., result) == 10.
        assert control.limit(0., result) == 0.


@pytest.mark.parametrize('bad', [dict(visible=False), dict(veto=True), dict(frame_id='other'),
                                 dict(stamp=1), dict(stamp=999_999_999), None])
def test_camera_first_rejects_bad_or_missing_view(tmp_path, bad):
    control, route = camera_first_control(tmp_path)
    empty_view(control, 10**9)
    assert not tick(control, 10**9, route=route)['hold']
    now = 1_550_000_000 if bad is None else 1_100_000_000
    if bad is not None:
        empty_view(control, now, **bad)
    result = tick(control, now, route=route)
    assert result['hold'] and result['reason'] == 'UNREVIEWED_SIGNAL_LINK'
    assert result['geometric_movement'] == 'right'


@pytest.mark.parametrize('label', ['red', 'yellow', 'green'])
def test_camera_first_unbound_detection_cannot_grant_passage(tmp_path, label):
    control, route = camera_first_control(tmp_path)
    observe(control, 10**9, label)
    assert tick(control, 10**9, route=route)['hold']
    empty_view(control, 1_100_000_000)
    assert tick(control, 1_100_000_000, route=route)['hold']


def test_camera_first_preserves_downstream_reviewed_stop(tmp_path):
    control, route = camera_first_control(tmp_path)
    route['link_ids'].append('exit')
    route['points'].append([100., -60.])
    route['link_point_ranges'].append((2, 3))
    control.gate.config.update(uncontrolled_link_ids=['exit'], controlled_links={
        'junction': {'exit': dict(id='reviewed', xy=[[95., -25.], [105., -25.]],
                                  approach_heading_rad=-1.570796, movement='straight',
                                  lamp_layout='horizontal_rylg', signal_candidates=['head'],
                                  camera_roi=control.gate.config['ego_roi'])}})
    empty_view(control, 10**9)
    result = tick(control, 10**9, progress=117., route=route)
    assert result['hold'] and result['stopline'] == 'reviewed'
    assert result['reason'] == 'SIGNAL_PERMISSION_UNCONFIRMED'


@pytest.mark.parametrize('label,reason', [('yellow', 'YELLOW_STOP'), ('red', 'RED_ACTIVE_STOPLINE')])
def test_reviewed_stop_survives_empty_then_releases_on_green(tmp_path, label, reason):
    control = make_control(tmp_path)
    control.gate.camera_first_unreviewed = True
    observe(control, 10**9, label)
    assert tick(control, 10**9)['reason'] == reason
    empty_view(control, 1_100_000_000)
    assert tick(control, 1_100_000_000)['hold']
    for now in (1_200_000_000, 1_350_000_000, 1_500_000_000):
        observe(control, now, 'green')
        result = tick(control, now)
    assert result['reason'] == 'GREEN_RELEASE' and not result['hold']


def test_camera_first_sensor_recovery_keeps_terminal_stop_independent(tmp_path):
    control, route = camera_first_control(tmp_path)
    gate = control.gate
    gate.config['uncontrolled_link_ids'] = []
    gate.road_limits['junction'] = 30.
    gate.terminal_lines = {'junction': 'terminal'}
    assert tick(control, 10**9, route=route)['hold']
    empty_view(control, 1_100_000_000)
    result = tick(control, 1_100_000_000, route=route)
    assert result['reason'] == 'TERMINAL_STOP_LINE' and not result['hold']
    gate.reset()
    empty_view(control, 2_000_000_000)
    assert tick(control, 2_000_000_000, progress=122., route=route)['hold']


@pytest.mark.parametrize('emergency,expected', [(True, PlanningFSM.EMERGENCY_STOP),
                                                 (False, PlanningFSM.GOAL_REACHED)])
def test_deferred_signal_preserves_other_stop_requests(tmp_path, emergency, expected):
    control, route = camera_first_control(tmp_path)
    empty_view(control, 10**9)
    result = tick(control, 10**9, route=route)
    assert not result['hold']
    fsm = PlanningFSM()
    state = fsm.update(localization_ready=True, map_match_ready=True, global_path_ready=True,
                       local_path_ready=True, speed_ready=True, drive_status='ACTIVE',
                       obstacle_avoid_requested=emergency, emergency_stop_requested=emergency,
                       goal_reached=not emergency, traffic_stop_requested=result['hold'])
    assert state == expected and not fsm.motion_allowed
    assert control.limit(0., result) == 0.


def test_same_station_blockers_preserve_next_reviewed_line(tmp_path):
    control, route = camera_first_control(tmp_path)
    gate = control.gate
    route.update(link_ids=['A219BS010477', 'connector', 'approach', 'exit'],
                 points=[[float(x), 0.] for x in (0, 100, 110, 150, 180)],
                 link_point_ranges=[(0, 1), (1, 2), (2, 3), (3, 4)])
    gate.config.update(uncontrolled_link_ids=['exit'], controlled_links={
        'approach': {'exit': dict(id='reviewed', xy=[[145., -3.], [145., 3.]],
                                  approach_heading_rad=0., movement='straight',
                                  lamp_layout='horizontal_rylg', signal_candidates=['head'],
                                  camera_roi=gate.config['ego_roi'])}})
    empty_view(control, 10**9)
    result = tick(control, 10**9, route=route)
    assert not result['hold'] and result['stopline'] == 'reviewed'
    assert result['deferred_unreviewed_link'] == 'A219BS010477'
    assert 'boundary_cap_kmh' not in result
    stale = tick(control, 1_550_000_000, route=route)
    assert stale['hold'] and stale['reason'] == 'UNREVIEWED_SIGNAL_LINK'
    gate.reset()
    empty_view(control, 2_000_000_000)
    stop = tick(control, 2_000_000_000, progress=137., route=route)
    assert stop['hold'] and stop['reason'] == 'SIGNAL_PERMISSION_UNCONFIRMED'


def test_repeated_blocker_pair_same_station_tracks_each_occurrence(tmp_path):
    from edgenode_planning.route_stopline_fallback import entry_key, map_associations

    control, route = camera_first_control(tmp_path)
    gate = control.gate
    route.update(link_ids=['loop', 'junction', 'loop', 'junction'],
                 link_point_ranges=[(0, 0), (0, 0), (0, 0), (0, 1)])
    first, second = map_associations(gate.config, route, gate.road_limits, camera_first=True)
    assert first['stop_arc_m'] == second['stop_arc_m']
    assert entry_key(first) != entry_key(second)
    assert entry_key(first) == entry_key(dict(first))
    gate.detected_hold_key = entry_key(second)
    empty_view(control, 10**9)
    assert gate.camera_boundaries([first, second], 1., 10**9, {}) == [second]
    assert gate.passed_candidates == {entry_key(first)}


def test_duplicate_real_binding_still_faults(tmp_path, monkeypatch):
    from edgenode_planning import traffic_light_gate

    control, route = camera_first_control(tmp_path)
    line = dict(stop_line_id='real', signal_id=None, stop_arc_m=100.,
                controlled_link_id='first', route_link_index=0)
    duplicate = dict(line, controlled_link_id='second', route_link_index=1)
    monkeypatch.setattr(traffic_light_gate, 'map_associations', lambda *args, **kw: [line, duplicate])
    empty_view(control, 10**9)
    result = tick(control, 10**9, route=route)
    assert result['reason'] == 'AMBIGUOUS_SIGNAL_BINDING'
    assert result['hold'] and result['speed_cap_kmh'] == 0.


def test_veto_recovery_requires_distinct_clean_frames(tmp_path):
    control, route = camera_first_control(tmp_path)
    empty_view(control, 10**9, veto=True)
    assert tick(control, 10**9, route=route)['hold']
    empty_view(control, 1_100_000_000)
    for now in (1_100_000_000, 1_120_000_000, 1_140_000_000):
        assert tick(control, now, route=route)['hold']
    for now in (1_200_000_000, 1_300_000_000):
        empty_view(control, now)
        result = tick(control, now, route=route)
    assert not result['hold'] and result['speed_cap_kmh'] is None


def marked_approach(tmp_path):
    from edgenode_planning.map_signal_coverage import MapCoverage

    control, route = camera_first_control(tmp_path)
    route['points'][-1] = [130., 0.]
    limits = MapCoverage()
    limits['A219BS010477'] = 82.
    limits.approach_lines[tuple(route['link_ids'])] = 'physical'
    control.gate.road_limits = limits
    return control, route


def approach_at(control, route, now, progress, speed=0.):
    return control.decision(route=route, progress=progress, speed_kmh=speed,
                            speed_stamp=now, now=now, heading_diff=0., waypoints=[route["goal_node_id"]],
                            ego_yaw=0., current_link=route['link_ids'][0], path_verified=True)


def test_lamp_suspicion_approaches_marking_without_granting_entry(tmp_path):
    control, route = marked_approach(tmp_path)
    empty_view(control, 10**9, veto=True)
    result = approach_at(control, route, 10**9, 76., 6.)
    assert not result['hold'] and 0 < result['speed_cap_kmh'] <= 10.
    assert result['stopline'] == 'physical' and result['stop_arc_m'] == 100.
    assert result['search_arc_m'] == 82. and not control.gate.entry_authorized
    assert approach_at(control, route, 1_550_000_000, 76.)['hold']
    control.gate.reset()
    empty_view(control, 2_000_000_000)
    assert approach_at(control, route, 2_000_000_000, 92.)['hold']


def test_marked_approach_red_hold_survives_empty_view(tmp_path):
    control, route = marked_approach(tmp_path)
    observe(control, 10**9, 'red')
    assert approach_at(control, route, 10**9, 76.)['hold']
    empty_view(control, 1_100_000_000)
    assert approach_at(control, route, 1_100_000_000, 76.)['hold']


def test_moving_green_confirmation_preserves_braking_cap_until_release(tmp_path):
    control = make_control(tmp_path)
    control.gate.camera_first_unreviewed = True
    for i in range(3):
        now = 10**9 + i*150_000_000
        observe(control, now, 'green')
        result = approach_at(control, ROUTE, now, 94.8+i*.015, .36)
        assert not result['hold']
        if i < 2:
            assert 0 < result['speed_cap_kmh'] < 1.
    assert result['reason'] == 'GREEN_RELEASE'


@pytest.mark.parametrize('interruption', ['veto', 'red', 'lost'])
def test_rolling_head_free_entry_requires_clear_view_and_stripe(tmp_path, interruption):
    from edgenode_planning.map_signal_coverage import MapCoverage

    control, route = camera_first_control(tmp_path)
    route['points'][-1] = [130., 0.]
    limits = MapCoverage()
    limits.movements[tuple(route['link_ids'])] = dict(
        id='line', kind='no_mapped_head', signal_candidates=[], nearby_heads=[], distant_heads=[],
        xy=[[100., -3.], [100., 3.]])
    control.gate.road_limits = limits
    for i in range(7):
        now = 10**9 + i*100_000_000
        empty_view(control, now)
        control.gate.payload['intersection_view']['stripe'] = True
        result = approach_at(control, route, now, 90.5+i*.1, 3.6)
        assert not result['hold']
    assert result['phase'] == 'UNSIGNALLED_ENTRY'
    assert control.limit(20., result) == 5.
    if interruption == 'red':
        observe(control, 1_700_000_000, 'red')
    elif interruption == 'lost':
        control.gate.observe(None, 1_700_000_000)
    else:
        empty_view(control, 1_700_000_000, veto=True)
    assert approach_at(control, route, 1_700_000_000, 91.2, 3.6)['hold']
    for i in range(7):
        now = 1_800_000_000 + i*100_000_000
        empty_view(control, now)
        control.gate.payload['intersection_view']['stripe'] = True
        result = approach_at(control, route, now, 91.2)
    assert result['hold'] == (interruption != 'veto')


def test_school_exit_only_releases_school_limit():
    from edgenode_planning.school_zone_limit import SchoolZoneLimit

    limit = SchoolZoneLimit(30.)
    limit.observe('SCHOOL_ZONE_RED_CONFIRMED', 1)
    assert limit.limit(60., 1) == 30.
    limit.observe('EXIT_CONFIRMED', 2)
    limit.observe('NORMAL', 3)
    assert [limit.limit(v, 3) for v in (0., 12., 40., 60.)] == [0., 12., 40., 60.]
    limit.observe('SCHOOL_ZONE_RED_CONFIRMED', 4)
    assert limit.limit(60., 4) == 30.


def shared_fixture(tmp_path, movement='straight'):
    from edgenode_planning.map_signal_coverage import MapCoverage

    control, route = camera_first_control(tmp_path)
    route.update(link_ids=['A219BS010383', 'A219BS010647'],
                 points=[[0., 0.], [18., 0.], [24., 0.], [32., 0. if movement == 'straight' else 14.]],
                 link_point_ranges=[(0, 1), (1, 3)])
    control.gate.config['uncontrolled_link_ids'] = [route['link_ids'][1]]
    head = dict(id='C119BS010005', link_id='A219BS010649', xy=[26., -1.2])
    limits = MapCoverage()
    limits.movements.clear()
    limits.shared_heads[tuple(route['link_ids'])] = dict(
        id='B219BS010005', kind='shared_head', signal_candidates=[head], nearby_heads=[head],
        distant_heads=[], xy=[[18., -2.], [18., 2.]])
    control.gate.road_limits = limits
    return control, route, head


def shared_tick(control, route, step, label, *, station=5.4, speed=0., local=None, x=341.,
                lamp_evidence=None, path_verified=True, image_delay_ns=0, y=132.):
    from edgenode_planning.signal_fusion import HORIZONTAL_RYLG, LAMPS, YOLO_LAMPS

    now = 10**9 + step*150_000_000
    if label:
        lamps = dict(zip(LAMPS, YOLO_LAMPS[label.upper()]))
        observe(
            control, now-image_delay_ns, label,
            lamp_evidence=(
                dict(layout=HORIZONTAL_RYLG, valid=True, lamps=lamps)
                if lamp_evidence is None else lamp_evidence
            ),
        )
        row = control.gate.payload['detections'][0]
        row['box_xyxy'] = [x-13.5, y-4., x+13.5, y+4.]
        control.gate.payload['intersection_view'] = {
            'visible': True,
            'stripe': True,
            'lamp_veto': True,
        }
    else:
        empty_view(control, now)
    return control.decision(route=route, progress=station, speed_kmh=speed, speed_stamp=now, now=now,
                            heading_diff=0., waypoints=[], ego_yaw=0., current_link=route['link_ids'][0],
                            camera_pose=(station, 0., 0.), path_verified=path_verified,
                            local_points=route['points'] if local is None else local)


@pytest.mark.parametrize('movement,label,allowed', [
    ('straight', 'green', True), ('straight', 'left_green', True),
    ('straight', 'left_red', False), ('left', 'green', False),
    ('left', 'left_red', True), ('left', 'left_green', True)])
def test_shared_stopline_red_to_permitted_direction(tmp_path, movement, label, allowed):
    control, route, head = shared_fixture(tmp_path, movement)
    for i, color in enumerate(['red', None, label, label, label]):
        result = shared_tick(control, route, i, color, station=10.)
        assert result['stopline'] == 'B219BS010005' and result['signal_id'] == head['id']
        assert result['distance_to_stopline_m'] == pytest.approx(8.0)
        assert result['hold'] == (i < 4 or not allowed)
    assert (result['reason'] == 'GREEN_RELEASE') == allowed


def test_shared_green_moving_and_wrong_lane_rejection(tmp_path):
    control, route, head = shared_fixture(tmp_path)
    for i in range(3):
        result = shared_tick(control, route, i, 'green', speed=5., station=5.4+i*.2)
        assert not result['hold'] and control.limit(10., result) > 0
    assert result['reason'] == 'GREEN_RELEASE'
    assert shared_tick(control, route, 3, 'green', x=460.)['hold']
    assert shared_tick(control, route, 4, 'green', local=[[0., 0.], [18., 0.], [18., 6.]])['hold']
    control.gate.road_limits.shared_heads[tuple(route['link_ids'])]['nearby_heads'].append(
        dict(id='other', xy=[26., -1.]))
    assert shared_tick(control, route, 5, 'green')['hold']


def test_shared_red_brakes_to_actual_line(tmp_path):
    control, route, _ = shared_fixture(tmp_path)
    caps = []
    for i, station in enumerate((5.4, 6.9, 8.4, 9.8, 10.)):
        result = shared_tick(control, route, i, 'red', station=station, speed=3.)
        assert result['stop_arc_m'] == 18.
        caps.append(result['speed_cap_kmh'])
    assert caps[0] > caps[1] > caps[2] > caps[3] == caps[4] == 0.


def test_connector_start_behind_vehicle_requires_clear_interior(tmp_path):
    control, route, _ = shared_fixture(tmp_path)
    route['link_ids'].insert(0, 'A219BS010682')
    route['points'].insert(0, [-20., 0.])
    route['link_point_ranges'] = [(0, 1), (1, 2), (2, 4)]
    for interior, progress, expected in [(False, 12., True), (True, 1., True), (True, 12., False)]:
        control.gate.reset()
        if interior:
            control.gate.road_limits.clear_connector_interiors.add('A219BS010682')
        result = shared_tick(control, route, 0, 'red', station=progress)
        assert result['hold'] == expected
        if not expected:
            assert result['stopline'] == 'B219BS010005' and result['stop_arc_m'] == 38.


def junction_pair(tmp_path):
    """Reduced K-City route with the two intervening equal-station blockers."""
    from edgenode_planning.map_signal_coverage import MapCoverage
    from edgenode_planning.route_stopline_fallback import map_associations

    control, route = camera_first_control(tmp_path)
    links = ['A219BS010'+v for v in '380 669 385 682 383 647 392'.split()]
    points = [[28.55, 1126.44], [36.478, 1140.695], [38.005, 1143.335],
              [39.829, 1146.777], [41.423, 1154.343], [36.367, 1161.776],
              [6.412, 1182.269], [16.862, 1210.132], [25.366, 1218.767],
              [33.676, 1216.553], [49.427, 1207.83], [54., 1205.28], [81.489, 1189.972], [86.435, 1187.251]]
    idx = [0, 2, 5, 7, 9, 10, 12, 13]
    route.update(link_ids=links, points=points, link_point_ranges=list(zip(idx, idx[1:])))
    g = control.gate
    g.config['uncontrolled_link_ids'] = [links[-1]]
    g.config['stop_policy'].update(front_offset_m=3.81, reference_stop_margin_m=1.19)
    limits = g.road_limits = MapCoverage()
    limits[links[2]] = 67.485
    remote = dict(id='C119BS010001', owner_line='B219BS010008',
                  link_id='A219BS010645', xy=[63.705, 1187.783])
    head = dict(id='C119BS010005', link_id='A219BS010649', xy=[55.29, 1203.138])
    limits.movements[tuple(links[:2])] = dict(
        id='B219BS010007', kind='no_mapped_head', signal_candidates=[], nearby_heads=[],
        distant_heads=[remote], xy=[[36.231, 1144.282], points[2], [39.986, 1142.279]])
    limits.shared_heads[tuple(links[4:6])] = dict(
        id='B219BS010005', kind='shared_head', signal_candidates=[head], nearby_heads=[head],
        distant_heads=[], xy=[[50.269, 1209.276], points[10], [48.53, 1206.289]])
    return control, route, map_associations(g.config, route, limits, camera_first=True)


@pytest.mark.parametrize('color', ['red', 'green', 'yellow'])
def test_distant_lamp_requires_distinct_owner(tmp_path, color):
    import math
    control, _, entries = junction_pair(tmp_path)
    g = control.gate
    g.camera_pose = (35.434, 1138.828, math.radians(60.3295))
    row = dict(class_name=color, confidence=.772, box_xyxy=[321.42, 170.95, 329.95, 172.99],
               lamp_evidence=dict(valid=False, lamps={}, reason='INSUFFICIENT_RESOLUTION_OR_ASPECT'))
    payload = dict(state=color.upper(), detections=[row])
    a = entries[0]
    assert g.remote_head(a, payload) == 'C119BS010001'
    assert not g.remote_head(a, dict(payload, detections=[row, row]))
    a['distant_heads'][0]['owner_line'] = a['stop_line_id']
    assert not g.remote_head(a, payload)


@pytest.mark.parametrize('gap,return_color', [
    ('none', 'green'), ('before', 'green'), ('at', 'green'), ('at', 'red'),
    ('at', None), ('veto', 'green'), ('none', 'red')])
def test_remote_red_then_shared_green_crossing(tmp_path, gap, return_color):
    import math
    from itertools import accumulate
    from edgenode_planning.signal_fusion import HORIZONTAL_RYLG, LAMPS, YOLO_LAMPS

    control, route, entries = junction_pair(tmp_path)
    a, first, second, b = entries
    assert first['stop_arc_m'] == second['stop_arc_m']
    points = route['points']
    stations = [0.] + list(accumulate(math.dist(p, q) for p, q in zip(points, points[1:])))
    track = TrackingPath([p + [28.] for p in points], stations)
    line = b['stop_arc_m']
    threshold = line - b['front_offset_m']
    stages = []
    for i in range(700):
        s = a['stop_arc_m'] - 5.19 + max(0, i-7)*.1
        if i >= 30:
            s = a['stop_arc_m'] - 2.89 + (i-30)*.3
        now = 10**9 + i*100_000_000
        link = next(route['link_ids'][j] for j, (_, end) in enumerate(route['link_point_ranges'])
                    if stations[end] > s)
        local = track.segment(s, 20.)
        x, y = local[0][:2]
        u, v = track.segment(s, .5)[-1][:2]
        yaw = math.atan2(v-y, u-x)
        ds = []
        delta = s-threshold
        blank = ((gap in ('at', 'veto') and 0 <= delta < .3)
                 or (gap == 'before' and -.3 <= delta < 0))
        if s < a['stop_arc_m']-3.4:
            label = ('red', 'yellow', 'green')[i % 3]
            x, y, yaw = 35.434, 1138.828, math.radians(60.3295)
            ds = [dict(label=label, confidence=.772, x=325.6842, y=171.97, w=8.5245, h=2.0378,
                       lamp_evidence=dict(valid=False, reason='INSUFFICIENT_RESOLUTION_OR_ASPECT', lamps={}))]
        elif 2 < line-s < 12 and not blank:
            label = 'green' if delta < 0 else return_color
            if label:
                depth = (55.29-x)*math.cos(yaw)+(1203.138-y)*math.sin(yaw)-1.85
                cx = 320-320*((1203.138-y)*math.cos(yaw)-(55.29-x)*math.sin(yaw))/depth
                ds = [dict(label=label, confidence=.92, x=cx, y=92., w=528/depth, h=192/depth,
                           lamp_evidence=dict(layout=HORIZONTAL_RYLG, valid=True,
                                              lamps=dict(zip(LAMPS, YOLO_LAMPS[label.upper()]))))]
        control.observe_detection(json.dumps(dict(
            stamp=dict(sec=now//10**9, nanosec=now % 10**9), frame_id='Camera-1',
            image_width=640, image_height=480, position_frame='image_pixels', valid=bool(ds),
            state=label.upper() if ds else 'UNKNOWN', predictions=ds,
            intersection_view=dict(visible=True, stripe=True, lamp_veto=blank and gap == 'veto'))), now)
        d = control.decision(route=route, progress=s, speed_kmh=3.6 if i < 30 else 10.8,
                             speed_stamp=now, now=now, heading_diff=0., waypoints=[], ego_yaw=yaw,
                             current_link=link, path_verified=True, camera_pose=(x, y, yaw), local_points=local)
        if i == 6:
            assert d['reason'] == 'MAP_AND_VIEW_UNSIGNALLED' and d['entry_cap_kmh'] == 5.
        if i >= 6:
            assert d['reason'] != 'INTERSECTION_VIEW_UNCONFIRMED'
        assert d['reason'] != 'UNVERIFIED_STOP_LINE_CROSSING'
        if d['reason'] == 'GREEN_RELEASE':
            assert d['green_frames'] >= 3 and d['previous_intersection_id'] == a['stop_line_id']
            if 'GREEN_RELEASE' not in stages:
                stages.append('GREEN_RELEASE')
        if d['intersection_stage'] == 'STOP_LINE_CROSSED':
            assert d['permission_before_crossing'] and d['crossing_verified']
            stages.append(d['crossed_stopline_id'])
        if d['intersection_stage'] == 'INTERSECTION_EXITED':
            stages.append('exit')
            if s > line:
                break
    assert stages == [a['stop_line_id'], 'exit', 'GREEN_RELEASE', b['stop_line_id'], 'exit']


def test_school_exit_preserves_signal_stop_and_other_limits(tmp_path):
    from edgenode_planning.school_zone_limit import SchoolZoneLimit

    school = SchoolZoneLimit(30.)
    control, route, _ = shared_fixture(tmp_path)
    school.observe('SCHOOL_ZONE_WAITING_FOR_RED', 1)
    assert school.limit(55., 1) == 30.
    school.observe('NORMAL', 2)
    assert school.latched and school.limit(55., 2) == 30.
    red = shared_tick(control, route, 0, 'red', station=10.)
    assert school.limit(control.limit(55., red), 3) == 0.
    school.observe('EXIT_CONFIRMED', 4)
    school.observe('NORMAL', 5)
    assert not school.latched and school.cap(5) is None
    assert [school.limit(v, 5) for v in (0., 22., 41.)] == [0., 22., 41.]
    red = shared_tick(control, route, 1, 'red', station=10.)
    assert school.limit(control.limit(55., red), 6) == 0.
    assert school.limit(55., 2_000_000_000) == 30.


@pytest.mark.parametrize('local,other,allowed', [('green', 'red', True), ('red', 'green', False)])
def test_simultaneous_separately_mapped_lamps(tmp_path, local, other, allowed):
    from edgenode_planning.signal_fusion import HORIZONTAL_RYLG, LAMPS, YOLO_LAMPS
    from edgenode_planning.route_stopline_fallback import map_associations

    control, route, head = shared_fixture(tmp_path)
    g = control.gate
    info = g.road_limits.shared_heads[tuple(route['link_ids'])]
    info['nearby_heads'].append(dict(id='other', xy=[31., 7.], owner_line='downstream'))
    entry = map_associations(g.config, route, g.road_limits, camera_first=True)[0]
    g.current_link = route['link_ids'][0]
    g.camera_pose = (5.4, 0., 0.)
    g.local_points = route['points']

    def row(label, x):
        lamps = dict(zip(LAMPS, YOLO_LAMPS[label.upper()]))
        return dict(class_name=label, confidence=.9, box_xyxy=[x-13.5, 128., x+13.5, 136.],
                    lamp_evidence=dict(layout=HORIZONTAL_RYLG, valid=True, lamps=lamps))

    observe(control, 10**9, other)
    g.payload['detections'] = [row(other, 226.), row(local, 341.)]
    state, _, _ = g.signal(entry, 10**9, near_stop=True)
    assert state == local.upper()
    assert g.selection_diagnostics['lamp_permissions']['straight_allowed'] == allowed
    info['nearby_heads'][1]['owner_line'] = None
    assert g.signal(entry, 10**9, near_stop=True)[0] == 'UNKNOWN'


@pytest.mark.parametrize('interior,progress,expected_arc', [
    (False, 12., 0.),
    (True, 1., 0.),
    (True, 12., 38.),
    (True, 35., 0.),
])
def test_connector_restart_with_physical_stopline(
        tmp_path, interior, progress, expected_arc):

    control, route, head = shared_fixture(tmp_path)

    route['link_ids'].insert(0, 'A219BS010682')
    route['points'].insert(0, [-20., 0.])
    route['link_point_ranges'] = [(0, 1), (1, 2), (2, 4)]

    limits = control.gate.road_limits
    limits.shared_heads.clear()

    incoming = route['link_ids'][1]
    outgoing = route['link_ids'][2]

    limits[incoming] = 0.

    head = dict(
        head,
        owner_line='B219BS010005',
        link_id=outgoing,
    )

    limits.stopline_index = {
        'B219BS010005': dict(
            xy=[[18., -2.], [18., 2.]],
            signal_candidates=[head],
            foreign_heads=[],
            unresolved_heads=[],
            nearby_heads=[head],
        )
    }

    if interior:
        limits.clear_connector_interiors.add(
            route['link_ids'][0]
        )

    result = shared_tick(
        control, route, 0, 'red',
        station=progress,
    )

    assert result['stop_arc_m'] == pytest.approx(expected_arc)
    assert result['distance_to_stopline_m'] == pytest.approx(
        expected_arc - progress
    )

    if expected_arc == 0.:
        assert result['hold']


@pytest.mark.parametrize('label', [
    'red', 'yellow', 'green', 'left_red', 'left_green', None,
])
def test_morai_right_entry_all_signal_states(tmp_path, label):
    control, route, _ = shared_fixture(tmp_path)

    route['points'] = [
        [0., 0.],
        [18., 0.],
        [18., -6.],
        [18., -14.],
    ]

    control.gate.morai_unprotected_right = True

    result = shared_tick(
        control, route, 0, label,
        station=5.4,
    )

    assert result['phase'] == 'MORAI_RIGHT_ENTRY', result
    assert not result['hold']
    assert result['entry_cap_kmh'] == 20.
    assert 0. < control.limit(60., result) <= 20.
    assert control.gate.right_entry_evidence is not None


@pytest.mark.parametrize('movement', ['straight', 'left'])
def test_morai_right_policy_preserves_red_stop(tmp_path, movement):
    control, route, _ = shared_fixture(tmp_path, movement)

    control.gate.morai_unprotected_right = True

    result = shared_tick(control, route, 0, 'red', station=10.)

    assert result['hold']
    assert result['phase'] != 'MORAI_RIGHT_ENTRY'
    assert control.gate.right_entry_evidence is None


def test_morai_right_disabled(tmp_path):
    control, route, _ = shared_fixture(tmp_path)

    route['points'] = [
        [0., 0.],
        [18., 0.],
        [18., -6.],
        [18., -14.],
    ]

    control.gate.morai_unprotected_right = False

    result = shared_tick(control, route, 0, 'red')

    assert result['phase'] != 'MORAI_RIGHT_ENTRY'
    assert control.gate.right_entry_evidence is None


@pytest.mark.parametrize('visible', [True, False])
def test_morai_right_crossing_and_exit(tmp_path, visible, monkeypatch):
    control, route, _ = shared_fixture(tmp_path)

    route['points'] = [
        [0., 0.],
        [18., 0.],
        [18., -6.],
        [18., -14.],
    ]

    gate = control.gate
    gate.morai_unprotected_right = True

    # Approach with a red signal.
    for i, station in enumerate(
        [10., 11., 12., 13., 14., 14.8]
    ):
        result = shared_tick(
            control, route, i, 'red',
            station=station, speed=5.,
        )

        assert result['phase'] == 'MORAI_RIGHT_ENTRY', result
        assert not result['hold'], result
        assert 0. < control.limit(60., result) <= 20.

    # Front bumper crosses the stopline.
    if not visible:
        monkeypatch.setattr(gate, 'fresh_visible_view', lambda now: False)
    result = shared_tick(
        control, route, 6, 'red',
        station=15.2, speed=5.,
    )

    if not visible:
        assert result['hold'] and not result['crossing_verified']
        assert result['reason'] == 'UNVERIFIED_STOP_LINE_CROSSING'
        return
    assert result['crossing_verified'], result
    assert result['crossed_stopline_id'] == 'B219BS010005'
    assert result['intersection_crossing']['unprotected_right']
    assert not result['hold'], result
    assert 0. < control.limit(60., result) <= 20.

    # Continue through the outgoing connector.
    for i in range(7, 24):
        station = 15.2 + (i - 6)
        now = 10**9 + i * 150_000_000

        empty_view(control, now)

        result = control.decision(
            route=route,
            progress=station,
            speed_kmh=20.,
            speed_stamp=now,
            now=now,
            heading_diff=0.,
            waypoints=[],
            ego_yaw=-1.57079632679,
            current_link=(
                route['link_ids'][0]
                if station < 18.
                else route['link_ids'][1]
            ),
            camera_pose=(18., -(station-18.), -1.57079632679),
            path_verified=True,
            local_points=route['points'],
        )

        assert not result['hold'], result

        if station < 32.:
            assert result['entry_cap_kmh'] == 20.
            assert 0. < control.limit(60., result) <= 20.

    assert result['intersection_stage'] == 'INTERSECTION_EXITED', result
    assert gate.traversal is None
    assert 'entry_cap_kmh' not in result


@pytest.mark.parametrize('movement', ['straight', 'left'])
def test_stationary_red_approaches_stop_target(tmp_path, movement):
    control, route, _ = shared_fixture(tmp_path, movement)

    caps = []

    for i, station in enumerate((5.4, 6.9, 8.4, 9.8, 10.0)):
        result = shared_tick(
            control, route, i, 'red',
            station=station,
            speed=0.,
        )

        assert result['state'] == 'RED'
        assert result['reason'] != 'GREEN_RELEASE'
        assert result['phase'] != 'MORAI_RIGHT_ENTRY'

        caps.append(result['speed_cap_kmh'])

        if station < 9.8:
            assert not result['hold']
            assert result['phase'] == 'APPROACH_STOP'
        else:
            assert result['hold']

    assert caps[0] > caps[1] > caps[2] > 0.
    assert caps[3] == caps[4] == 0.


@pytest.mark.parametrize('lose_camera', [False, True])
def test_connector_approach_recovery_sequence(
    tmp_path, monkeypatch, lose_camera
):
    import edgenode_planning.traffic_light_gate as gate_module
    from edgenode_planning.map_signal_coverage import MapCoverage
    from edgenode_planning.route_stopline_fallback import entry_key

    control, route = camera_first_control(tmp_path)
    gate = control.gate

    route.update(
        link_ids=['L0', 'L1', 'L2', 'L3'],
        points=[
            [0., 0.],
            [18., 0.],
            [40., 0.],
            [60., 0.],
            [60., -20.],
        ],
        link_point_ranges=[
            (0, 1), (1, 2), (2, 3), (3, 4)
        ],
    )

    gate.config['uncontrolled_link_ids'] = ['L0', 'L1', 'L3']
    gate.morai_unprotected_right = True

    limits = MapCoverage()
    limits['L2'] = 20.

    head = dict(
        id='S2',
        owner_line='B2',
        link_id='L3',
        xy=[65., 0.],
    )

    limits.stopline_index = {
        'B2': dict(
            xy=[[60., -3.], [60., 3.]],
            signal_candidates=[head],
            unresolved_heads=[],
            foreign_heads=[],
            nearby_heads=[head],
        ),
    }

    limits.vehicle_signal_heads = [head]
    gate.road_limits = limits

    # Isolate camera association, not the recovery decision.
    monkeypatch.setattr(
        gate_module,
        'match_route_head',
        lambda *args: ('LOCAL_HEAD', 'S2'),
    )

    def step(i, station, speed, link, visible=True):
        now = 10**9 + i * 150_000_000

        if visible:
            observe(control, now, 'red')
            gate.payload['intersection_view'] = dict(
                visible=True,
                stripe=True,
                lamp_veto=True,
            )
        else:
            empty_view(control, now, visible=False)

        return control.decision(
            route=route,
            progress=station,
            speed_kmh=speed,
            speed_stamp=now,
            now=now,
            heading_diff=0.,
            waypoints=[],
            ego_yaw=0.,
            current_link=link,
            path_verified=True,
            camera_pose=(station, 0., 0.),
            local_points=route['points'],
        )

    # Initialize route association.
    step(0, 35., 0., 'L1')

    entries = gate._fallback_cache[1]

    entry = next(
        e for e in entries
        if e['controlled_link_id'] == 'L2'
    )

    assert entry.get('physical_stopline_id') == 'B2', entry
    assert entry.get('geometric_movement') == 'right', entry

    # Reproduce a previously verified straight crossing.
    gate.traversal = dict(
        unsignalled=False,
        confirmed_green=True,
        stopline='B1',
        crossed_at_m=15.,
        movement='straight',
        stop_arc_m=18.,
        front_distance_before_m=.1,
        outgoing_link='L1',
        following_link='L2',
        exit_arc_m=40.,
    )

    gate.previous_line = 'B1'
    gate.boundary_key = entry_key(entry)
    gate.boundary_hold = True
    gate.boundary_hold_reason = 'INSUFFICIENT_BRAKING_DISTANCE'

    # Recover approach without authorizing a crossing.
    result = step(1, 35., 0., 'L1')

    assert not result['hold'], result
    assert result['phase'] == 'APPROACH_STOP', result
    assert result.get('approach_recovery_active'), result
    assert 0. < control.limit(60., result) <= 5.
    assert not gate.entry_authorized
    assert gate.right_entry_evidence is None

    # Verify the speed cap persists on the next frame.
    result = step(
        2, 35.1, 2., 'L1',
        visible=not lose_camera,
    )

    if lose_camera:
        assert result['hold'], result
        assert control.limit(60., result) == 0.
        assert result.get('boundary_hold_reason') == (
            'RECOVERY_EVIDENCE_LOST'
        )
        assert gate.approach_recovery_key is None
        return

    assert not result['hold'], result
    assert result.get('approach_recovery_active'), result
    assert 0. < control.limit(60., result) <= 5.

    # Reach the next approach link.
    for i in range(3, 13):
        station = 35.1 + (i - 2) * .5
        link = 'L1' if station < 40. else 'L2'
        result = step(i, station, 3.6, link)

        assert not result['hold'], result

        if link == 'L1':
            assert control.limit(60., result) <= 5.

    assert result['phase'] == 'MORAI_RIGHT_ENTRY', result
    assert gate.approach_recovery_key is None
    assert 0. < control.limit(60., result) <= 20.


@pytest.mark.parametrize('color', [
    'red', 'yellow', 'green', 'left_red', 'left_green'
])
def test_topology_remote_head_matching(tmp_path, color):
    control, _, entries = junction_pair(tmp_path)
    g = control.gate
    a = entries[0]

    g.camera_pose = (0., 0., 0.)

    remote = dict(
        id='C119BS010001',
        owner_line='B219BS010008',
        link_id='A219BS010645',
        xy=[41.85, 0.],
        type='2'
    )

    g.road_limits.vehicle_signal_heads = [remote]

    row = dict(
        class_name=color,
        confidence=.92,
        box_xyxy=[314., 150., 326., 154.],
        lamp_evidence=dict(
            valid=False,
            lamps={},
            reason='INSUFFICIENT_RESOLUTION_OR_ASPECT'
        )
    )

    payload = dict(
        state=color.upper(),
        detections=[row],
        intersection_view=dict(
            visible=True,
            stripe=True,
            lamp_veto=True,
            lamp_components=[[317, 151, 320, 153]]
        )
    )

    assert a['stop_line_id'] == 'B219BS010007'

    assert g.remote_head(a, payload) == 'C119BS010001'
    assert g.remote_lamp_components_match(a, payload)

    payload['intersection_view']['lamp_components'].append(
        [350, 170, 355, 175]
    )

    assert not g.remote_lamp_components_match(a, payload)

    payload['intersection_view']['lamp_components'].pop()

    remote['owner_line'] = a['stop_line_id']

    assert not g.remote_head(a, payload)
    assert not g.remote_lamp_components_match(a, payload)






@pytest.mark.parametrize('label', ['green', 'red', 'yellow'])
def test_small_signal_approach(tmp_path, label):
    control, route, _ = shared_fixture(tmp_path)

    evidence = dict(
        layout='horizontal_rylg',
        valid=False,
        lamps={},
        reason='INSUFFICIENT_RESOLUTION_OR_ASPECT',
    )

    result = shared_tick(
        control, route, 0, label,
        station=5.4,
        speed=0.,
        lamp_evidence=evidence,
    )

    assert result['hold']
    assert result['speed_cap_kmh'] == 0.
    assert not control.gate.entry_authorized
    assert not control.gate.stop_latched

    result = shared_tick(
        control, route, 1, label,
        station=5.4,
        speed=0.,
        lamp_evidence=evidence,
    )

    assert result['state'] == 'UNKNOWN'
    assert result['evidence_reason'] == 'OPENCV_EVIDENCE_UNAVAILABLE'
    assert result['distance_to_stop_m'] > 0.
    assert not result['hold']
    assert 0. < result['speed_cap_kmh'] <= 5.
    assert result['phase'] == 'APPROACH_STOP'
    assert not control.gate.entry_authorized


def test_small_signal_at_stop_target(tmp_path):
    control, route, _ = shared_fixture(tmp_path)

    result = shared_tick(
        control, route, 0, 'green',
        station=10.,
        speed=0.,
        lamp_evidence=dict(
            layout='horizontal_rylg',
            valid=False,
            lamps={},
            reason='INSUFFICIENT_RESOLUTION_OR_ASPECT',
        ),
    )

    assert result['hold']
    assert result['speed_cap_kmh'] == 0.
    assert not control.gate.entry_authorized


@pytest.mark.parametrize('failure', ['missing', 'wrong_head', 'wrong_path'])
def test_small_signal_approach_interruption(tmp_path, failure):
    control, route, _ = shared_fixture(tmp_path)

    evidence = dict(
        layout='horizontal_rylg',
        valid=False,
        lamps={},
        reason='INSUFFICIENT_RESOLUTION_OR_ASPECT',
    )

    for i in range(2):
        result = shared_tick(
            control, route, i, 'green',
            station=5.4,
            speed=0.,
            lamp_evidence=evidence,
        )

    assert not result['hold']
    assert 0. < result['speed_cap_kmh'] <= 5.

    kwargs = dict(
        station=5.6,
        speed=3.,
        lamp_evidence=evidence,
    )

    label = 'green'

    if failure == 'missing':
        label = None
    elif failure == 'wrong_head':
        kwargs['x'] = 460.
    elif failure == 'wrong_path':
        kwargs['local'] = [
            [0., 0.], [18., 0.], [18., 6.]
        ]

    result = shared_tick(
        control, route, 2, label, **kwargs
    )

    assert result['hold']
    assert result['speed_cap_kmh'] == 0.
    assert not control.gate.entry_authorized


def test_small_signal_interruption_latch(tmp_path):
    control, route, _ = shared_fixture(tmp_path)

    evidence = dict(
        layout='horizontal_rylg',
        valid=False,
        lamps={},
        reason='INSUFFICIENT_RESOLUTION_OR_ASPECT',
    )

    for i in range(2):
        result = shared_tick(
            control, route, i, 'green',
            station=5.4,
            speed=0.,
            lamp_evidence=evidence,
        )

    assert not result['hold']

    result = shared_tick(
        control, route, 2, None,
        station=5.6,
        speed=3.,
    )

    assert result['hold']
    assert control.gate.stop_latched

    for i in range(3, 8):
        result = shared_tick(
            control, route, i, 'green',
            station=5.8,
            speed=0.,
            lamp_evidence=evidence,
        )

        assert result['hold']
        assert result['speed_cap_kmh'] == 0.
        assert not control.gate.entry_authorized


def test_small_signal_verified_green_release(tmp_path):
    control, route, _ = shared_fixture(tmp_path)

    evidence = dict(
        layout='horizontal_rylg',
        valid=False,
        lamps={},
        reason='INSUFFICIENT_RESOLUTION_OR_ASPECT',
    )

    for i in range(2):
        result = shared_tick(
            control, route, i, 'green',
            station=5.4,
            speed=0.,
            lamp_evidence=evidence,
        )

    assert not result['hold']

    result = shared_tick(
        control, route, 2, None,
        station=5.6,
        speed=3.,
    )

    assert result['hold']
    assert control.gate.stop_latched

    for i in range(3, 8):
        result = shared_tick(
            control, route, i, 'green',
            station=5.8,
            speed=0.,
        )

        if i == 3:
            assert result['hold']
            assert not control.gate.entry_authorized

    assert result['phase'] == 'GO_ON_GREEN'
    assert not result['hold']
    assert not control.gate.stop_latched
    assert control.gate.entry_authorized


@pytest.mark.parametrize('failure', ['stale_image', 'invalid_path'])
def test_small_signal_invalid_input(tmp_path, failure):
    control, route, _ = shared_fixture(tmp_path)

    evidence = dict(
        layout='horizontal_rylg',
        valid=False,
        lamps={},
        reason='INSUFFICIENT_RESOLUTION_OR_ASPECT',
    )

    for i in range(2):
        result = shared_tick(
            control, route, i, 'green',
            station=5.4,
            speed=0.,
            lamp_evidence=evidence,
        )

    assert not result['hold']

    result = shared_tick(
        control, route, 2, 'green',
        station=5.6,
        speed=3.,
        lamp_evidence=evidence,
        path_verified=(failure != 'invalid_path'),
        image_delay_ns=(
            600_000_000 if failure == 'stale_image' else 0
        ),
    )

    assert result['hold']
    assert result['speed_cap_kmh'] == 0.
    assert not control.gate.entry_authorized
    assert control.gate.entry_evidence is None


def test_small_signal_path_recovery_latch(tmp_path):
    control, route, _ = shared_fixture(tmp_path)

    evidence = dict(
        layout='horizontal_rylg',
        valid=False,
        lamps={},
        reason='INSUFFICIENT_RESOLUTION_OR_ASPECT',
    )

    for i in range(2):
        result = shared_tick(
            control, route, i, 'green',
            station=5.4,
            speed=0.,
            lamp_evidence=evidence,
        )

    assert not result['hold']

    result = shared_tick(
        control, route, 2, 'green',
        station=5.6,
        speed=3.,
        lamp_evidence=evidence,
        path_verified=False,
    )

    assert result['hold']

    for i in range(3, 8):
        result = shared_tick(
            control, route, i, 'green',
            station=5.8,
            speed=0.,
            lamp_evidence=evidence,
            path_verified=True,
        )

        assert result['hold']
        assert result['speed_cap_kmh'] == 0.
        assert not control.gate.entry_authorized


def test_stopped_vehicle_after_small_stopline_overshoot(tmp_path):
    control, route, head = shared_fixture(tmp_path)
    control.gate.config['stop_policy'].update(
        front_offset_m=3.81,
        reference_stop_margin_m=1.19
    )


    # Gradual approach on red.
    stations = [10.0 + i * 0.1 for i in range(44)]
    stations[-1] = 14.323

    for i, station in enumerate(stations):
        result = shared_tick(
            control, route, i, 'red',
            station=station, speed=2.4
        )

        assert result['reason'] != 'PROGRESS_DISCONTINUITY'

    # Vehicle comes to a complete stop.
    step = len(stations)

    result = shared_tick(
        control, route, step, 'red',
        station=14.323, speed=0.
    )

    print({
        k: result.get(k) for k in (
            'reason',
            'stop_arc_m',
            'route_progress_m',
            'distance_to_stopline_m',
            'front_distance_to_stopline_m',
            'distance_to_stop_m',
            'intersection_stage',
            'hold'
        )
    })

    assert result['hold']
    assert result['reason'] == 'UNVERIFIED_STOP_LINE_CROSSING'

    # Green returns while the vehicle remains stationary.
    for i in range(step + 1, step + 9):
        result = shared_tick(
            control, route, i, 'green',
            station=14.323, speed=0.
        )

        print(
            i,
            result['reason'],
            result['hold'],
            result['green_frames']
        )

    assert result['hold']
    assert result['reason'] == 'UNVERIFIED_STOP_LINE_CROSSING'


@pytest.mark.parametrize('label', ['red', 'yellow', 'green'])
def test_small_signal_normal_transition(tmp_path, label):
    control, route, _ = shared_fixture(tmp_path)

    evidence = dict(
        layout='horizontal_rylg',
        valid=False,
        lamps={},
        reason='INSUFFICIENT_RESOLUTION_OR_ASPECT',
    )

    for i in range(2):
        result = shared_tick(
            control, route, i, label,
            station=5.4,
            speed=0.,
            lamp_evidence=evidence,
        )

    assert result['small_signal_approach']
    assert not result['hold']
    assert not control.gate.entry_authorized

    result = shared_tick(
        control, route, 2, label,
        station=5.6,
        speed=3.,
    )

    assert result['state'] == label.upper()
    assert result.get('small_signal_verified_transition') is True
    assert not result['hold']
    assert result['speed_cap_kmh'] > 0.
    assert not control.gate.stop_latched
    assert not control.gate.entry_authorized
    assert result['phase'] == 'APPROACH_STOP'

    if label == 'green':
        for i in range(3, 6):
            result = shared_tick(
                control, route, i, label,
                station=5.8,
                speed=3.,
            )

        assert result['reason'] == 'GREEN_RELEASE'
        assert control.gate.entry_authorized


def test_small_signal_insufficient_braking_distance(tmp_path):
    control, route, _ = shared_fixture(tmp_path)

    evidence = dict(
        layout='horizontal_rylg',
        valid=False,
        lamps={},
        reason='INSUFFICIENT_RESOLUTION_OR_ASPECT',
    )

    for i in range(2):
        result = shared_tick(
            control, route, i, 'red',
            station=5.4,
            speed=0.,
            lamp_evidence=evidence,
        )

    assert result['small_signal_approach']
    assert not result['hold']

    result = shared_tick(
        control, route, 2, 'red',
        station=5.6,
        speed=25.,
        lamp_evidence=evidence,
    )

    assert result['stop_feasible'] is False
    assert result['hold']
    assert result['speed_cap_kmh'] == 0.
    assert control.gate.stop_latched
    assert not control.gate.entry_authorized


@pytest.mark.parametrize('failure,expected', [
    ('braking', 'INSUFFICIENT_BRAKING_DISTANCE'),
    ('missing', 'APPROACH_EVIDENCE_INTERRUPTED'),
    ('wrong_head', 'APPROACH_EVIDENCE_INTERRUPTED'),
])
def test_small_signal_stop_reason(tmp_path, failure, expected):
    control, route, _ = shared_fixture(tmp_path)

    evidence = dict(
        layout='horizontal_rylg',
        valid=False,
        lamps={},
        reason='INSUFFICIENT_RESOLUTION_OR_ASPECT',
    )

    for i in range(2):
        result = shared_tick(
            control, route, i, 'red',
            station=5.4,
            lamp_evidence=evidence,
        )

    assert result['small_signal_approach']
    assert not result['hold']

    result = shared_tick(
        control, route, 2,
        None if failure == 'missing' else 'red',
        station=5.6,
        speed=25. if failure == 'braking' else 3.,
        x=460. if failure == 'wrong_head' else 341.,
        lamp_evidence=evidence,
    )

    assert result['hold']
    assert result['speed_cap_kmh'] == 0.
    assert control.gate.stop_latched
    assert not control.gate.entry_authorized
    assert control.gate.small_signal_stop_reason == expected

    control.gate.reset()

    assert control.gate.small_signal_stop_reason is None


@pytest.mark.parametrize('failure', ['missing', 'wrong_head'])
def test_small_signal_combined_failure(tmp_path, failure):
    control, route, _ = shared_fixture(tmp_path)

    evidence = dict(
        layout='horizontal_rylg',
        valid=False,
        lamps={},
        reason='INSUFFICIENT_RESOLUTION_OR_ASPECT',
    )

    for i in range(2):
        result = shared_tick(
            control, route, i, 'red',
            station=5.4,
            lamp_evidence=evidence,
        )

    assert result['small_signal_approach']

    result = shared_tick(
        control, route, 2,
        None if failure == 'missing' else 'red',
        station=5.6,
        speed=25.,
        x=460. if failure == 'wrong_head' else 341.,
        lamp_evidence=evidence,
    )

    assert result['stop_feasible'] is False
    assert result['hold']
    assert result['speed_cap_kmh'] == 0.
    assert control.gate.stop_latched
    assert not control.gate.entry_authorized
    assert control.gate.small_signal_stop_reason == (
        'APPROACH_EVIDENCE_INTERRUPTED'
    )


@pytest.mark.parametrize('failure', [
    'braking', 'missing', 'wrong_head',
])
def test_small_signal_recovery_state(tmp_path, failure):
    control, route, _ = shared_fixture(tmp_path)

    evidence = dict(
        layout='horizontal_rylg',
        valid=False,
        lamps={},
        reason='INSUFFICIENT_RESOLUTION_OR_ASPECT',
    )

    for i in range(2):
        result = shared_tick(
            control, route, i, 'red',
            station=5.4,
            lamp_evidence=evidence,
        )

    assert result['small_signal_approach']

    original_key = control.gate.small_signal_approach_key
    assert original_key is not None

    result = shared_tick(
        control, route, 2,
        None if failure == 'missing' else 'red',
        station=5.6,
        speed=25.,
        x=460. if failure == 'wrong_head' else 341.,
        lamp_evidence=evidence,
    )

    assert result['hold']
    assert not control.gate.entry_authorized

    if failure == 'braking':
        assert control.gate.small_signal_recovery_key == original_key
    else:
        assert control.gate.small_signal_recovery_key is None

    assert control.gate.small_signal_recovery_count == 0
    assert control.gate.small_signal_recovery_since is None
    assert control.gate.small_signal_recovery_stamp is None

    result = shared_tick(
        control, route, 3, 'red',
        station=5.6,
        speed=0.,
        path_verified=False,
    )

    assert result['hold']
    assert control.gate.small_signal_recovery_key is None
    assert not control.gate.entry_authorized

    control.gate.reset()

    assert control.gate.small_signal_recovery_key is None
    assert control.gate.small_signal_recovery_count == 0
    assert control.gate.small_signal_stop_reason is None


@pytest.mark.parametrize('scenario', [
    'normal',
    'disabled',
    'missing',
    'wrong_head',
    'invalid_path',
    'moving',
    'low_resolution',
])
def test_small_signal_recovery_readiness(tmp_path, scenario):
    control, route, _ = shared_fixture(tmp_path)

    control.gate.morai_small_signal_recovery = (
        scenario != 'disabled'
    )

    evidence = dict(
        layout='horizontal_rylg',
        valid=False,
        lamps={},
        reason='INSUFFICIENT_RESOLUTION_OR_ASPECT',
    )

    for i in range(2):
        result = shared_tick(
            control, route, i, 'red',
            station=5.4,
            lamp_evidence=evidence,
        )

    assert result['small_signal_approach']

    result = shared_tick(
        control, route, 2, 'red',
        station=5.6,
        speed=25.,
        lamp_evidence=evidence,
    )

    assert result['hold']
    assert control.gate.small_signal_recovery_key is not None

    for i in range(3, 9):
        result = shared_tick(
            control, route, i,
            None if scenario == 'missing' else 'red',
            station=5.6,
            speed=3. if scenario == 'moving' else 0.,
            x=460. if scenario == 'wrong_head' else 341.,
            path_verified=scenario != 'invalid_path',
            lamp_evidence=(
                evidence if scenario == 'low_resolution'
                else None
            ),
        )

        assert result['hold']
        assert result['speed_cap_kmh'] == 0.
        assert not control.gate.entry_authorized

    assert bool(result.get('small_signal_recovery_ready')) == (
        scenario == 'normal'
    )

    if scenario in (
        'disabled', 'missing', 'wrong_head', 'invalid_path',
    ):
        assert control.gate.small_signal_recovery_key is None


@pytest.mark.parametrize('scenario', [
    'duplicate_frame',
    'frame_gap',
    'out_of_order',
    'short_duration',
    'near_stop_target',
])
def test_small_signal_recovery_frame_continuity(tmp_path, scenario):
    control, route, _ = shared_fixture(tmp_path)
    gate = control.gate
    gate.morai_small_signal_recovery = True

    evidence = dict(
        layout='horizontal_rylg',
        valid=False,
        lamps={},
        reason='INSUFFICIENT_RESOLUTION_OR_ASPECT',
    )

    for i in range(2):
        result = shared_tick(
            control, route, i, 'red',
            station=5.4,
            lamp_evidence=evidence,
        )

    assert result['small_signal_approach']

    result = shared_tick(
        control, route, 2, 'red',
        station=5.6,
        speed=25.,
        lamp_evidence=evidence,
    )

    assert result['hold']
    assert gate.small_signal_recovery_key is not None

    result = shared_tick(
        control, route, 3, 'red',
        station=5.6,
    )

    assert gate.small_signal_recovery_count == 1
    assert not result.get('small_signal_recovery_ready')

    if scenario == 'duplicate_frame':
        for i in (4, 5, 6):
            result = shared_tick(
                control, route, i, 'red',
                station=5.6,
                image_delay_ns=(i-3)*150_000_000,
            )

        assert gate.small_signal_recovery_count <= 1

    elif scenario == 'frame_gap':
        result = shared_tick(
            control, route, 7, 'red',
            station=5.6,
        )

        assert gate.small_signal_recovery_count <= 1

    elif scenario == 'out_of_order':
        result = shared_tick(
            control, route, 4, 'red',
            station=5.6,
            image_delay_ns=200_000_000,
        )

        assert gate.small_signal_recovery_key is None

    elif scenario == 'short_duration':
        result = shared_tick(
            control, route, 4, 'red',
            station=5.6,
        )

        assert gate.small_signal_recovery_count == 2

        result = shared_tick(
            control, route, 5, 'red',
            station=5.6,
            image_delay_ns=100_000_000,
        )

        assert gate.small_signal_recovery_count == 3

    elif scenario == 'near_stop_target':
        result = shared_tick(
            control, route, 4, 'red',
            station=7.5,
        )

        assert result['distance_to_stop_m'] < 3.0
        assert gate.small_signal_recovery_key is None

    assert not result.get('small_signal_recovery_ready')
    assert result['hold']
    assert result['speed_cap_kmh'] == 0.
    assert not gate.entry_authorized


@pytest.mark.parametrize('scenario, allowed', [
    ('single_green', True),
    ('mixed_green_duplicate', True),
    ('same_green_duplicate', True),
    ('conflicting_red', False),
    ('opencv_disagreement', False),
    ('separate_boxes', False),
])
def test_shared_head_duplicate_regression(tmp_path, scenario, allowed):
    from edgenode_planning.signal_fusion import HORIZONTAL_RYLG

    control, route, head = shared_fixture(tmp_path)

    lamps = dict(
        red=False,
        yellow=False,
        green=True,
        left_arrow=True,
    )

    evidence = dict(
        layout=HORIZONTAL_RYLG,
        valid=True,
        lamps=lamps,
    )

    for i in range(5):
        now = 10**9 + i * 150_000_000

        observe(
            control, now, 'green',
            lamp_evidence=evidence,
        )

        first = control.gate.payload['detections'][0]
        first['box_xyxy'] = [327.5, 128., 354.5, 136.]

        second = dict(
            first,
            class_name='left_green',
            confidence=.75,
            box_xyxy=[327.8, 128.1, 354.2, 136.1],
            lamp_evidence=dict(evidence),
        )

        if scenario == 'same_green_duplicate':
            second['class_name'] = 'green'

        elif scenario == 'conflicting_red':
            second['class_name'] = 'red'
            second['lamp_evidence'] = dict(
                evidence,
                lamps=dict(
                    red=True, yellow=False,
                    green=False, left_arrow=False,
                ),
            )

        elif scenario == 'opencv_disagreement':
            second['lamp_evidence'] = dict(
                evidence,
                lamps=dict(lamps, green=False),
            )

        elif scenario == 'separate_boxes':
            second['box_xyxy'] = [
                337.5, 128., 364.5, 136.
            ]

        if scenario != 'single_green':
            control.gate.payload['detections'].append(second)

        control.gate.payload['intersection_view'] = dict(
            visible=True,
            stripe=True,
            lamp_veto=True,
        )

        result = control.decision(
            route=route,
            progress=5.4,
            speed_kmh=0.,
            speed_stamp=now,
            now=now,
            heading_diff=0.,
            waypoints=[],
            ego_yaw=0.,
            current_link=route['link_ids'][0],
            camera_pose=(5.4, 0., 0.),
            path_verified=True,
            local_points=route['points'],
        )

    print(
        scenario,
        'state=', result.get('state'),
        'reason=', result.get('reason'),
        'evidence_reason=', result.get('evidence_reason'),
        'hold=', result.get('hold'),
    )

    assert (result['reason'] == 'GREEN_RELEASE') is allowed
    assert result['hold'] is not allowed


def test_shared_duplicate_preserves_entry_permission(tmp_path):
    from edgenode_planning.signal_fusion import HORIZONTAL_RYLG

    control, route, head = shared_fixture(tmp_path)

    evidence = dict(
        layout=HORIZONTAL_RYLG,
        valid=True,
        lamps=dict(
            red=False,
            yellow=False,
            green=True,
            left_arrow=True,
        ),
    )

    control.gate.config['stop_policy'].update(
        front_offset_m=3.81,
        reference_stop_margin_m=1.19,
    )

    for i, station in enumerate(
        (12.0, 12.2, 12.4, 12.7, 13.0, 13.4, 13.8, 14.0)
    ):
        now = 10**9 + i * 150_000_000

        observe(
            control, now, 'left_green',
            lamp_evidence=evidence,
        )

        width = 320 * 1.6 / (26. - station - 1.85)
        x = 320 + 320 * 1.2 / (26. - station - 1.85)

        first = control.gate.payload['detections'][0]
        first['box_xyxy'] = [
            x-width/2, 100.,
            x+width/2, 116.,
        ]

        if i in (4, 6, 7):
            second = dict(
                first,
                class_name='green',
                confidence=.75,
                box_xyxy=[
                    x-width/2+.3, 100.1,
                    x+width/2+.3, 116.1,
                ],
            )
            control.gate.payload['detections'].append(second)

        control.gate.payload['intersection_view'] = dict(
            visible=True,
            stripe=True,
            lamp_veto=True,
        )

        result = control.decision(
            route=route,
            progress=station,
            speed_kmh=3.,
            speed_stamp=now,
            now=now,
            heading_diff=0.,
            waypoints=[],
            ego_yaw=0.,
            current_link=route['link_ids'][0],
            camera_pose=(station, 0., 0.),
            path_verified=True,
            local_points=route['points'],
        )

        print(
            'step=', i,
            'front=', result.get('front_distance_to_stopline_m'),
            'state=', result.get('state'),
            'reason=', result.get('reason'),
            'hold=', result.get('hold'),
            'green_frames=', result.get('green_frames'),
        )

        if i >= 2:
            assert result['reason'] == 'GREEN_RELEASE'
            assert not result['hold']

    assert result['intersection_stage'] == 'ENTRY_AUTHORIZED'


@pytest.mark.parametrize('gap_at_line', [False, True])
@pytest.mark.parametrize('returned', ['green', 'red', None])
def test_direct_head_single_missing_frame_at_entry(tmp_path, gap_at_line, returned):
    control, route, head = shared_fixture(tmp_path)
    limits = control.gate.road_limits
    pair = tuple(route['link_ids'])
    head.update(link_id=pair[1], xy=[32., -1.2])
    limits.movements[pair] = dict(limits.shared_heads.pop(pair), kind='direct_head')
    control.gate.config['stop_policy'].update(front_offset_m=3.81, reference_stop_margin_m=1.19)
    for i in range(4):
        d = shared_tick(control, route, i, 'green', station=13.3 + .2*i, speed=5.)
    assert d['reason'] == 'GREEN_RELEASE'
    gap = shared_tick(control, route, 4, None, station=14.21 if gap_at_line else 14., speed=5.)
    if gap_at_line:
        assert gap['crossing_verified'] and not gap['hold']
        assert gap['active_stopline_id'] is None
    else:
        assert gap['hold'] and not gap['crossing_verified']
        assert gap['route_association_verified'] and gap['map_evidence'] == 'direct_head'
        assert gap['map_signal_candidates'] == [head]
    d = shared_tick(control, route, 5, returned, station=14.35, speed=5.)
    if gap_at_line or returned == 'green':
        assert d['crossing_verified'] and not d['hold']
    else:
        assert d['hold'] and not d['crossing_verified']


def test_two_mapped_lines_consume_permission_once(tmp_path, monkeypatch):
    from edgenode_planning.signal_fusion import HORIZONTAL_RYLG, LAMPS

    control = make_control(tmp_path)
    gate = control.gate
    gate.require_lamp_fusion = True
    links = ['first', 'turn1', 'second', 'turn2']
    route = dict(points=[[x, 0.] for x in (0., 10., 14., 20., 26.)],
                 link_ids=links, link_point_ranges=[(i, i+1) for i in range(4)])
    gate.config.update(schema=5, mode='REVIEWED_MAP_STOPLINES', coverage_reviewed=True,
                       uncontrolled_link_ids=links[1::2], controlled_links={})
    gate.config['stop_policy'].update(front_offset_m=2., reference_stop_margin_m=1.)
    for incoming, outgoing, x in [('first', 'turn1', 10.), ('second', 'turn2', 20.)]:
        gate.config['controlled_links'][incoming] = {outgoing: dict(
            id=incoming, movement='straight', xy=[[x, -3.], [x, 3.]],
            approach_heading_rad=0., signal_candidates=[incoming + '_head'],
            lamp_layout=HORIZONTAL_RYLG, camera_roi=gate.config['ego_roi'])}

    sampled = []
    original = gate.signal

    def record(entry, *args, **kwargs):
        sampled.append(entry['stop_line_id'])
        return original(entry, *args, **kwargs)

    monkeypatch.setattr(gate, 'signal', record)

    def step(i, progress, color):
        now = 10**9 + i * 150_000_000
        observe(control, now, color, lamp_evidence=dict(
            layout=HORIZONTAL_RYLG, valid=True, lamps={k: k == color for k in LAMPS}))
        return control.decision(route=route, progress=progress, speed_kmh=8., speed_stamp=now,
                                now=now, heading_diff=0., waypoints=[], ego_yaw=0.,
                                current_link='first' if progress < 10 else 'turn1' if progress < 14 else 'second',
                                path_verified=True)

    for i in range(3):
        first = step(i, 7.7, 'green')
    assert first['reason'] == 'GREEN_RELEASE'
    sampled.clear()
    crossed = step(3, 8., 'red')
    assert crossed['crossed_stopline_id'] == 'first'
    assert crossed['active_stopline_id'] == 'second'
    assert crossed['green_frames'] == 0 and not gate.entry_authorized
    for i, progress in enumerate((7.95, 9., 10., 11., 12., 13., 14., 15., 16., 17.), 4):
        second = step(i, progress, 'red')
        assert second['active_stopline_id'] == 'second'
        assert 'crossed_stopline_id' not in second
    assert second['hold'] and second['state'] == 'RED'
    for i in range(14, 17):
        second = step(i, 17., 'green')
        assert second['hold'] == (i < 16)
    assert second['reason'] == 'GREEN_RELEASE'
    assert step(17, 18.1, 'red')['crossed_stopline_id'] == 'second'
    assert set(sampled) == {'second'}


def test_exit_road_and_downstream_marking_use_one_braking_target(tmp_path):
    from edgenode_planning.map_signal_coverage import MapCoverage
    from edgenode_planning.stop_line_geometry import stop_speed_cap

    control, route = camera_first_control(tmp_path)
    gate = control.gate
    route.update(link_ids=['entry', 'exit', 'road', 'approach', 'turn'],
                 points=[[x, 0.] for x in (0., 20., 45., 65., 100., 120.)],
                 link_point_ranges=[(i, i+1) for i in range(5)])
    gate.config.update(uncontrolled_link_ids=['turn'])
    gate.config['stop_policy'].update(front_offset_m=3.81, reference_stop_margin_m=1.19)
    limits = gate.road_limits = MapCoverage()
    limits.update(exit=None, road=None, approach=0.)
    limits.approach_lines['approach', 'turn'] = 'line'
    limits.stopline_index = {'line': dict(
        xy=[[100., -2.], [100., 2.]], foreign_heads=[], unresolved_heads=[], nearby_heads=[],
        signal_candidates=[dict(id=k, owner_line='line', link_id=link)
                           for k, link in [('a', 'turn'), ('b', 'turn'), ('c', 'other')]])}
    gate.config['controlled_links'] = {'entry': {'exit': dict(
        id='first', movement='straight', xy=[[20., -2.], [20., 2.]],
        approach_heading_rad=0., signal_candidates=['first_light'], lamp_layout='horizontal_rylg',
        camera_roi=gate.config['ego_roi'])}}

    for i, s in enumerate([14.5]*3 + [16.2 + j for j in range(79)] + [94.6]):
        now = 10**9 + i*150_000_000
        if i < 3:
            observe(control, now, 'green', lamp_evidence=dict(layout='horizontal_rylg', valid=True,
                    lamps=dict(red=False, yellow=False, green=True, left_arrow=False)))
        else:
            empty_view(control, now)
        link = route['link_ids'][next(j for j,x in enumerate((20., 45., 65., 100.)) if s<x)]
        d = control.decision(route=route, progress=s, speed_kmh=3.6, speed_stamp=now, now=now,
                             heading_diff=0., waypoints=[], ego_yaw=0., current_link=link, path_verified=True)
        if i < 3:
            assert d['boundary_distance_m'] == pytest.approx(95. - s)
            assert d['boundary_cap_kmh'] == pytest.approx(stop_speed_cap(95. - s, 1.5, 1.5))
            continue
        assert d['stopline'] == 'line' and d['search_arc_m'] == 65.
        assert d['distance_to_stop_m'] == pytest.approx(95. - s)
        assert [h['id'] for h in d['map_signal_candidates']] == ['a', 'b']
        assert not d['route_association_verified'] and not gate.entry_authorized
        assert d["required_stop_distance_m"] == pytest.approx(1. + 1. / 3.)
        if s < 94.:
            assert not d['hold'] and 0 < d['speed_cap_kmh'] <= 10.
            assert d['speed_cap_kmh'] <= stop_speed_cap(95. - s, 1.5, 1.5)
        else:
            assert d['hold'] and d['speed_cap_kmh'] == 0.


def connector_origin_fixture(tmp_path, physical=True):
    from edgenode_planning.map_signal_coverage import MapCoverage

    control, route = camera_first_control(tmp_path)
    gate = control.gate
    gate.config.update(uncontrolled_link_ids=['turn'])
    gate.config['stop_policy'].update(front_offset_m=3.81, reference_stop_margin_m=1.19)
    route.update(link_ids=['connector', 'road', 'approach', 'turn'],
                 points=[[x, 0.] for x in (0., 22., 67., 105., 120.)],
                 link_point_ranges=[(0, 1), (1, 2), (2, 3), (3, 4)])
    limits = gate.road_limits = MapCoverage()
    limits.update(road=None, approach=0.)
    limits.approach_lines['approach', 'turn'] = 'next'
    limits.stopline_index = {}
    for line, x, link in [('origin', 0., 'connector'), ('next', 105., 'turn')]:
        if line == 'origin' and not physical:
            limits.clear_connector_interiors.add('connector')
            continue
        heads = [dict(id=line+str(i), link_id=link, owner_line=line)
                 for i in range(1 if line == 'origin' else 2)]
        limits.stopline_index[line] = dict(xy=[[x, -2.], [x, 2.]], signal_candidates=heads,
                                           foreign_heads=[], unresolved_heads=[], nearby_heads=heads)
    if physical:
        limits.connector_origin_lines['connector'] = 'origin'
    return control, route


@pytest.mark.parametrize('physical', [False, True])
def test_restart_inside_connector_preserves_next_marking(tmp_path, physical):
    control, route = connector_origin_fixture(tmp_path, physical)
    gate = control.gate
    waiting = approach_at(control, route, 10**9, 16.)
    assert waiting['hold'] and waiting['boundary_hold_reason'] == 'CAMERA_VIEW_UNAVAILABLE'
    assert waiting['stopline'] == 'next'
    for i in range(1, 4):
        now = 10**9 + i*100_000_000
        empty_view(control, now)
        result = approach_at(control, route, now, 16.)
        assert result['stopline'] == 'next' and result['stop_arc_m'] == 105.
        assert result['distance_to_stopline_m'] == 89.
        assert not result['hold'] and 0 < result['speed_cap_kmh'] <= 10.
        assert not result['crossing_verified'] and not gate.entry_authorized
        assert not gate.cleared and len(gate.passed_candidates) == 1
    control.observe_detection(json.dumps(dict(
        stamp=dict(sec=1, nanosec=450_000_000), frame_id='Camera-1',
        image_width=640, image_height=480, position_frame='image_pixels',
        state='RED', valid=True, intersection_view=dict(visible=True, lamp_veto=True),
        predictions=[dict(label='red', confidence=.95, x=320., y=50., w=24., h=12.)])),
        1_450_000_000)
    stopped = approach_at(control, route, 1_450_000_000, 16.)
    assert stopped['hold'] and stopped['stopline'] == 'next'
    assert stopped['boundary_hold_reason'] == 'STATIONARY_UNBOUND_SIGNAL'
    assert shared_tick(control, route, 4, None, station=16.)['hold']


@pytest.mark.parametrize('physical', [False, True])
def test_connector_start_needs_matched_path(tmp_path, physical):
    control, route = connector_origin_fixture(tmp_path, physical)
    failed = shared_tick(control, route, 0, 'red', station=16., path_verified=False)
    assert failed['hold'] and failed['reason'] == 'PATH_UNVERIFIED'
    assert not control.gate.passed_candidates
    assert shared_tick(control, route, 1, None, station=16.)['stopline'] == 'next'


def test_origin_hold_cannot_become_a_restart_after_overshoot(tmp_path):
    control, route = connector_origin_fixture(tmp_path)
    for step in range(8):
        d = shared_tick(control, route, step, None, station=float(step))
        assert d['hold'] and d['stopline'] == 'origin'
        assert not control.gate.passed_candidates and not d['crossing_verified']


def test_real_line_inside_connector_is_not_an_origin(tmp_path):
    control, route = connector_origin_fixture(tmp_path)
    control.gate.road_limits.stopline_index['origin']['xy'] = [[18., -2.], [18., 2.]]
    d = shared_tick(control, route, 0, None, station=13.)
    assert d['hold'] and d['stopline'] == 'origin' and d['stop_arc_m'] == 18.
    assert not control.gate.passed_candidates


def route_group_fixture(tmp_path, movement='straight'):
    control, route, _ = shared_fixture(tmp_path, movement)
    gate = control.gate
    limits = gate.road_limits
    pair = tuple(route['link_ids'])
    group = limits.shared_heads.pop(pair)
    def head(key, y, link):
        return dict(id=key, xy=[32., y], type='2', link_id=link, owner_line=group['id'])
    own = [head('route1', 0., pair[1]), head('route2', -4., pair[1])]
    limits.vehicle_signal_heads = own + [head('sibling', -2., 'other')]
    limits.route_heads[pair] = dict(group, kind='route_heads', signal_candidates=own,
                                    nearby_heads=limits.vehicle_signal_heads)
    return control, route


def group_step(control, route, step, labels, *, station=10., speed=0., weak=False):
    from edgenode_planning.signal_fusion import HORIZONTAL_RYLG, LAMPS, YOLO_LAMPS
    now = 10**9 + step*150_000_000
    rows = []
    for lateral, label in labels:
        lamps = dict(zip(LAMPS, YOLO_LAMPS[label.upper()]))
        evidence = dict(layout=HORIZONTAL_RYLG, valid=True, lamps=lamps)
        if weak:
            evidence.update(valid=False, lamps={}, reason='INSUFFICIENT_RESOLUTION_OR_ASPECT')
        depth = 32. - station - 1.85
        rows.append(dict(label=label, confidence=.88, x=320+320*lateral/depth,
                         y=105., w=512/depth, h=8., lamp_evidence=evidence))
    control.observe_detection(json.dumps(dict(
        stamp=dict(sec=now//10**9, nanosec=now%10**9), frame_id='Camera-1',
        image_width=640, image_height=480, position_frame='image_pixels',
        valid=bool(rows), predictions=rows, state=rows[0]['label'].upper() if rows else 'UNKNOWN',
        intersection_view=dict(visible=True, lamp_veto=bool(rows)))), now)
    return control.decision(route=route, progress=station, speed_kmh=speed,
                            speed_stamp=now, now=now, heading_diff=0., waypoints=[], ego_yaw=0.,
                            current_link=route['link_ids'][0], path_verified=True,
                            camera_pose=(station, 0., 0.), local_points=route['points'])


@pytest.mark.parametrize('movement,label,allowed', [
    ('straight', 'green', True), ('straight', 'left_green', False),
    ('left', 'green', False), ('left', 'left_green', True),
    ('straight', 'red', False), ('straight', 'yellow', False)])
def test_route_heads_direction_and_speed(tmp_path, movement, label, allowed):
    control, route = route_group_fixture(tmp_path, movement)
    control.normal_road = True
    for i in range(3):
        d = group_step(control, route, i, [(2., 'left_green'), (0., label)])
        assert d['signal_id'] == 'route1'
        assert d['route_signal_matches'][0]['kind'] == 'OTHER_LINK'
        assert d['hold'] == (i < 2 or not allowed)
    assert (d['reason'] == 'GREEN_RELEASE') == allowed
    if allowed:
        assert d['primary_signal_cap_kmh'] is None
        assert control.limit(18., d) == 18.
        assert control.limit(7., d) == 7.


@pytest.mark.parametrize('case', ['wrong_link', 'wrong_owner', 'conflict', 'weak', 'switch'])
def test_route_heads_cannot_pool_permissions(tmp_path, case):
    control, route = route_group_fixture(tmp_path)
    if case == 'wrong_owner':
        control.gate.road_limits.vehicle_signal_heads[0]['owner_line'] = 'other_line'
    for i in range(4):
        labels = [(0., 'green')]
        if case == 'wrong_link':
            labels = [(2., 'green')]
        if case == 'switch' and i % 2:
            labels = [(4., 'green')]
        if case == 'conflict':
            labels.append((4., 'red'))
        d = group_step(control, route, i, labels, weak=case == 'weak')
        assert d['hold'] and not control.gate.entry_authorized


def test_route_heads_single_gap_does_not_authorize_unknown(tmp_path):
    control, route = route_group_fixture(tmp_path)
    for i in range(3):
        d = group_step(control, route, i, [(0., 'green')], station=14.5, speed=5.)
    assert d['reason'] == 'GREEN_RELEASE'
    missed = group_step(control, route, 3, [], station=14.8, speed=5.)
    assert missed['hold'] and not missed['crossing_verified']
    crossed = group_step(control, route, 4, [(0., 'green')], station=15.1, speed=5.)
    assert crossed['crossing_verified'] and not crossed['hold']


def test_route_group_keeps_separate_left_approach_limit(tmp_path):
    control, route = route_group_fixture(tmp_path, 'left')
    for i in range(3):
        d = group_step(control, route, i, [(0., 'left_green')])
    assert d['reason'] == 'GREEN_RELEASE' and d['primary_signal_cap_kmh'] is None
    assert control.limit(18., d) == 4.


def test_group_approach_retains_cap_and_braking_guard(tmp_path):
    control, route = route_group_fixture(tmp_path)
    d = group_step(control, route, 0, [], station=0., speed=5.)
    assert d['speed_cap_kmh'] == 10. and not d['hold']
    d = group_step(control, route, 1, [], station=1., speed=24.)
    assert not d['stop_feasible'] and d['hold']


@pytest.mark.parametrize('after', ['green', 'red', 'expired', 'lost_path'])
def test_overhead_green_brief_loss_inside_braking_distance(tmp_path, after):
    control, route, head = shared_fixture(tmp_path)
    pair = tuple(route['link_ids'])
    limits = control.gate.road_limits
    head.update(link_id=pair[1], xy=[32., -1.2])
    limits.movements[pair] = dict(limits.shared_heads.pop(pair), kind='direct_head')
    control.gate.config['stop_policy'].update(front_offset_m=3.81, reference_stop_margin_m=1.19)

    def tick(step, label, station, verified=True):
        return shared_tick(control, route, step, label, station=station, speed=10.,
                           path_verified=verified, y=62.)

    for i in range(4):
        result = tick(i, 'green', 12. + .4*i)
    assert result['reason'] == 'GREEN_RELEASE'
    proof = control.gate.entry_evidence
    gap = tick(4, None, 13.54, after != 'lost_path')
    if after == 'lost_path':
        assert gap['hold']
        return
    assert not gap['hold'] and gap['reason'] == 'OVERHEAD_GREEN_ENTRY'
    assert control.gate.entry_evidence == proof
    if after == 'expired':
        assert tick(6, None, 13.95)['hold']
    elif after == 'red':
        assert tick(5, 'red', 13.93)['hold']
    else:
        assert tick(5, 'green', 13.93)['reason'] == 'GREEN_RELEASE'
        assert tick(6, None, 14.12)['reason'] == 'OVERHEAD_GREEN_ENTRY'
        assert tick(7, None, 14.35)['crossing_verified']


@pytest.mark.parametrize('after', [
    'green', 'missing', 'red', 'expired'
])
def test_yolo_only_crossing_after_detection_gap(tmp_path, after):
    control, route = route_group_fixture(tmp_path)
    control.gate.require_lamp_fusion = False

    for i in range(3):
        d = group_step(
            control, route, i, [(0., 'green')],
            station=14.5, speed=5.
        )

    assert d['reason'] == 'GREEN_RELEASE'
    assert control.gate.entry_evidence is not None

    missed = group_step(
        control, route, 3, [],
        station=14.8, speed=5.
    )

    assert missed['hold']
    assert not missed['crossing_verified']

    labels = {
        'green': [(0., 'green')],
        'missing': [],
        'red': [(0., 'red')],
        'expired': [],
    }[after]

    crossed = group_step(
        control, route,
        8 if after == 'expired' else 4,
        labels,
        station=15.1,
        speed=5.
    )

    if after == 'green':
        assert crossed['crossing_verified']
    else:
        assert crossed['hold']
        assert not crossed['crossing_verified']


@pytest.mark.parametrize('after', ['green', 'red', 'expired', 'lost_path'])
def test_yolo_only_overhead_green_brief_loss(tmp_path, after):
    control, route, head = shared_fixture(tmp_path)
    control.gate.require_lamp_fusion = False
    pair = tuple(route['link_ids'])
    limits = control.gate.road_limits
    head.update(link_id=pair[1], xy=[32., -1.2])
    limits.movements[pair] = dict(limits.shared_heads.pop(pair), kind='direct_head')
    control.gate.config['stop_policy'].update(front_offset_m=3.81, reference_stop_margin_m=1.19)

    def tick(step, label, station, verified=True):
        return shared_tick(control, route, step, label, station=station, speed=10.,
                           path_verified=verified, y=62.)

    for i in range(4):
        result = tick(i, 'green', 12. + .4*i)
    assert result['reason'] == 'GREEN_RELEASE'
    proof = control.gate.entry_evidence
    gap = tick(4, None, 13.54, after != 'lost_path')
    if after == 'lost_path':
        assert gap['hold']
        return
    assert not gap['hold'] and gap['reason'] == 'OVERHEAD_GREEN_ENTRY'
    assert control.gate.entry_evidence == proof
    if after == 'expired':
        assert tick(6, None, 13.95)['hold']
    elif after == 'red':
        assert tick(5, 'red', 13.93)['hold']
    else:
        assert tick(5, 'green', 13.93)['reason'] == 'GREEN_RELEASE'
        assert tick(6, None, 14.12)['reason'] == 'OVERHEAD_GREEN_ENTRY'
        assert tick(7, None, 14.35)['crossing_verified']



@pytest.mark.parametrize('same_line,same_arc,expected_clear', [
    (True, True, True),
    (False, True, False),
    (True, False, False),
])
def test_morai_right_duplicate_stopline(
        tmp_path, same_line, same_arc, expected_clear):

    from edgenode_planning.route_stopline_fallback import entry_key

    control, route, _ = shared_fixture(tmp_path)

    route['points'] = [
        [0., 0.],
        [18., 0.],
        [18., -6.],
        [18., -14.],
    ]

    gate = control.gate
    gate.morai_unprotected_right = True

    for i, station in enumerate(
        [10., 11., 12., 13., 14., 14.8]
    ):
        result = shared_tick(
            control, route, i, 'red',
            station=station, speed=5.,
        )
        assert result['phase'] == 'MORAI_RIGHT_ENTRY', result

    result = shared_tick(
        control, route, 6, 'red',
        station=15.2, speed=5.,
    )

    assert result['crossing_verified'], result
    assert gate.traversal['unprotected_right']

    line = gate.traversal['stopline']
    arc = gate.traversal['stop_arc_m']

    duplicate = dict(
        blocker='UNREVIEWED_SIGNAL_LINK',
        signal_id=None,
        stop_line_id=None,
        physical_stopline_id=(
            line if same_line else 'NEXT_STOPLINE'
        ),
        stop_arc_m=arc if same_arc else arc + 2.,
        route_link_index=1,
        controlled_link_id=route['link_ids'][0],
        outgoing_link_id=route['link_ids'][1],
        front_offset_m=3.81,
        buffer_m=1.19,
        geometric_movement='right',
        geometric_turn_deg=-90.,
    )

    key = entry_key(duplicate)

    gate._fallback_cache[1].append(duplicate)

    result = shared_tick(
        control, route, 7, None,
        station=15.4, speed=5.,
    )

    assert (key in gate.cleared) == expected_clear, result

    if expected_clear:
        assert not result['hold'], result
        assert result['crossing_verified']
        assert result['entry_cap_kmh'] == 20.
        assert result['right_duplicate_stopline_cleared']


# Reference path fixture from planning 347b846 for the crossing tests.
class TrackingPath:
    """A stable control reference indexed by the original map arc length."""

    def __init__(self, points, stations):
        from bisect import bisect_right

        self.length = stations[-1]
        count = max(1, math.ceil(self.length / .5))
        self.step = self.length / count
        samples = [points[0]]
        for j in range(1, count):
            s = j*self.step
            i = bisect_right(stations, s)
            t = (s-stations[i-1]) / (stations[i]-stations[i-1])
            samples.append([a+t*(b-a) for a, b in zip(points[i-1], points[i])])
        samples.append(points[-1])

        # Symmetric metric filter. Never extrapolate across a route endpoint
        # or allow a corner to move by more than 20 cm at a sample.
        self.points = []
        for j, point in enumerate(samples):
            radius = min(j, count-j, 12)
            weights = [math.exp(-.5*(i*self.step/2.)**2)
                       for i in range(-radius, radius+1)]
            window = samples[j-radius:j+radius+1]
            xy = [sum(w*p[axis] for w, p in zip(weights, window))/sum(weights)
                  for axis in (0, 1)]
            scale = min(1., .20/max(1e-9, math.dist(xy, point[:2])))
            self.points.append([point[0]+scale*(xy[0]-point[0]),
                                point[1]+scale*(xy[1]-point[1]), point[2]])

    def segment(self, start, horizon):
        # At low remaining distance the original planner uses finer spacing
        # for the endpoint. Keep the same surveyed final target.
        end = min(self.length, start+horizon)
        def at(s):
            u = s/self.step
            i = min(int(u), len(self.points)-2)
            return [a+(u-i)*(b-a) for a, b in zip(self.points[i], self.points[i+1])]

        result = [at(start)]
        for i in range(math.floor(start/self.step)+1, math.ceil(end/self.step)):
            if start+.05 < i*self.step < end-.05:
                result.append(self.points[i])
        result.append(at(end))
        return result
