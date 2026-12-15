import json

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


@pytest.mark.parametrize('crossing_problem', [None, 'lamp_lost', 'path_invalid', 'stale_authorization', 'red_at_crossing'])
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
    if crossing_problem == 'lamp_lost':
        stopped = tick_at(1_440_000_000, 7.7, None)
        assert stopped['stop_requested'] and stopped['intersection_stage'] == 'VERIFYING_DIRECTION'
    crossing_time = 1_900_000_000 if crossing_problem == 'stale_authorization' else 1_550_000_000
    crossed = tick_at(crossing_time, 8.1, 'red' if crossing_problem == 'red_at_crossing' else None, path_verified=crossing_problem != 'path_invalid')
    if crossing_problem:
        assert crossed['intersection_stage'] == 'CROSSING_UNVERIFIED'
        assert crossed['hold'] and crossed['speed_cap_kmh'] == 0.
        return
    assert crossed['intersection_stage'] == 'STOP_LINE_CROSSED'
    assert crossed['intersection_crossing']['crossed_at_m'] == 8.1
    for i, progress in enumerate((9., 10., 11., 12., 13., 14.), 1):
        inside = tick_at(1_550_000_000 + i * 100_000_000, progress, None,
                         link='connector' if progress >= 10. else 'approach')
        assert inside['intersection_stage'] == 'INTERSECTION_TRAVERSAL'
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
