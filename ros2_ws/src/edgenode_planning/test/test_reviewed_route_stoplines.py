import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.route_stopline_fallback import REVIEWED_MODE
from edgenode_planning.traffic_light_gate import TrafficLightGate, route_digest


WAYPOINTS = ['finish']
ROUTE = dict(points=[[0., 0.], [100., 0.], [200., 0.]],
             link_ids=['approach', 'junction'], goal_node_id='finish')


def make_gate(movement):
    return TrafficLightGate(dict(
        schema=4, mode=REVIEWED_MODE, route_node_ids=WAYPOINTS,
        ego_roi=dict(camera_topic='/camera/image/compressed', camera_frame_id='Camera-1',
                     image_size=[640, 480], roi_xyxy_norm=[.45, 0, .70, .45], min_confidence=.5),
        stop_policy=dict(deceleration_mps2=1.5, reaction_sec=1.,
                         reference_stop_margin_m=5., approach_m=50.),
        stop_lines={'line': dict(directed_link_pair=ROUTE['link_ids'], movement=movement,
                                 xy=[[100., -3.], [100., 3.]], signal_candidates=[])},
        routes=[dict(sha256=route_digest(ROUTE['points']), link_ids=ROUTE['link_ids'],
                     stops=[dict(id='line', link_index=0, arc_m=100., heading_rad=0.)])],
    ))


def tick(gate, now, label, progress=95., speed=0., second=None, route=ROUTE, y=50.):
    detections = []
    for x, value in ((330., label), (400., second)):
        if value:
            detections.append(dict(label=value, confidence=.8, x=x, y=y, w=24., h=12.))
    gate.observe_detector(json.dumps(dict(
        stamp=dict(sec=now // 10**9, nanosec=now % 10**9), frame_id='Camera-1',
        image_width=640, image_height=480, predictions=detections)), now)
    return gate.decision(True, route, progress, speed, now, route_node_ids=WAYPOINTS)


@pytest.mark.parametrize(('movement', 'green', 'wrong'), [
    ('straight', 'green', 'left_green'), ('left', 'left_green', 'green'),
])
def test_directional_release_requires_fresh_unambiguous_frames(movement, green, wrong):
    gate = make_gate(movement)
    for i, label in enumerate(('Left_red', None, wrong, green, green, green)):
        t = 10**9 + i * 150_000_000
        result = tick(gate, t, label)
        assert result['hold'] == (i < 5)
    assert result['reason'] == 'GREEN_RELEASE'
    result = tick(gate, t + 150_000_000, green, second='red')
    assert result['hold'] and result['ambiguous']


def test_yellow_feasible_stop_and_late_commit_after_green():
    gate = make_gate('straight')
    assert tick(make_gate('straight'), 10**9, 'yellow', progress=70., speed=5.5)['reason'] == 'YELLOW_STOP'
    for i in range(3):
        result = tick(gate, 1_150_000_000 + i * 150_000_000, 'green', progress=90., speed=5.5)
    assert result['reason'] == 'GREEN_RELEASE'
    assert tick(gate, 1_600_000_000, 'yellow', progress=91., speed=5.5)['phase'] == 'YELLOW_COMMITTED'
    assert tick(gate, 1_750_000_000, 'red', progress=92., speed=5.5)['speed_cap_kmh'] is None


def test_reviewed_duplicate_heads_require_agreement_for_release():
    gate = make_gate('straight')
    gate.config['stop_lines']['line']['unanimous_signal_group'] = True
    for i in range(3):
        result = tick(gate, 10**9 + i * 150_000_000, 'green', second='green')
    assert result['reason'] == 'GREEN_RELEASE'
    result = tick(gate, 1_450_000_000, 'green', second='red')
    assert result['hold'] and result['ambiguous']


def test_red_at_stop_target_tolerance_holds_after_restart():
    result = tick(make_gate('straight'), 10**9, 'red', progress=94.82)
    assert result['reason'] == 'RED_ACTIVE_STOPLINE'
    assert result['hold'] and result['speed_cap_kmh'] == 0.


def test_left_arrow_cannot_release_an_unverified_signal_binding():
    gate = make_gate('left')
    gate.config['stop_lines']['line']['signal_release_pending'] = True
    for i in range(4):
        result = tick(gate, 10**9 + i * 150_000_000, 'left_green')
    assert result['movement'] == 'left'
    assert result['reason'] == 'LEFT_SIGNAL_BINDING_UNVERIFIED'
    assert result['hold'] and result['speed_cap_kmh'] == 0.


@pytest.mark.parametrize(('missing_label','speed','y','allowed'), [
    (None, 2.5, 10., True), (None, 0., 10., False), ('red', 2.5, 10., False),
    ('green', 2.5, 6.5, True), ('green', 2.5, 12., False), ('green', 0., 6.5, False),
])
def test_left_overhead_signal_exit_only_after_moving_on_confirmed_arrow(missing_label, speed, y, allowed):
    gate = make_gate('left')
    gate.config['stop_lines']['line']['signal_visible_until_m'] = 2.1
    for i in range(3):
        result = tick(gate, 10**9 + i*150_000_000, 'left_green',
                      progress=98., speed=speed, y=10.)
    assert result['reason'] == 'GREEN_RELEASE'
    result = tick(gate, 1_450_000_000, missing_label, progress=98.2, speed=speed, y=y)
    assert (result['reason']=='LEFT_SIGNAL_OUT_OF_VIEW_AT_ENTRY') is allowed
    if not allowed:
        assert result['hold']


def test_left_overhead_signal_exit_expires_before_a_stopline_not_reached():
    gate = make_gate('left')
    gate.config['stop_lines']['line']['signal_visible_until_m'] = 2.1
    for i in range(3):
        tick(gate, 10**9 + i*150_000_000, 'left_green', progress=98., speed=2.5, y=10.)
    for now in (1_450_000_000, 1_900_000_000, 2_350_000_001):
        result = tick(gate, now, None, progress=98.2, speed=2.5)
    assert result['hold']


@pytest.mark.parametrize(('red_box','permitted'), [
    ([330., 6., 24., 10.], True),
    ([330., 15., 24., 24.], False),
    ([420., 6., 24., 10.], False),
])
def test_straight_entry_distinguishes_clipped_same_head_from_red_signal(red_box,permitted):
    gate = make_gate('straight')
    gate.config['stop_lines']['line']['signal_visible_until_m'] = 2.1
    for i in range(3):
        now = 10**9 + i*150_000_000
        frame = dict(stamp=dict(sec=now//10**9,nanosec=now%10**9),frame_id='Camera-1',
                     image_width=640,image_height=480,
                     predictions=[dict(label='green',confidence=.9,x=330.,y=12.5,w=24.,h=24.)])
        gate.observe_detector(json.dumps(frame),now)
        result = gate.decision(True,ROUTE,98.1,2.5,now,route_node_ids=WAYPOINTS)
    assert result['reason']=='GREEN_RELEASE'
    now += 150_000_000
    x,y,w,h = red_box
    frame.update(stamp=dict(sec=now//10**9,nanosec=now%10**9),
                 predictions=[dict(label='red',confidence=.9,x=x,y=y,w=w,h=h)])
    gate.observe_detector(json.dumps(frame),now)
    result = gate.decision(True,ROUTE,98.4,2.5,now,route_node_ids=WAYPOINTS)
    assert (result['reason']=='STRAIGHT_SIGNAL_OUT_OF_VIEW_AT_ENTRY') is permitted
    if not permitted:
        assert result['hold']


def test_scoped_morai_right_trial_requires_fresh_empty_scene_stop_and_camera():
    gate = make_gate('right')
    gate.config['morai_empty_scene_right_trial'] = True
    gate.config['stop_lines']['B219BS010026'] = gate.config['stop_lines'].pop('line')
    gate.config['routes'][0]['stops'][0]['id'] = 'B219BS010026'
    for i in range(11):
        now = 10**9 + i*200_000_000
        message = SimpleNamespace(
            header=SimpleNamespace(frame_id='ObjectInfo',
                stamp=SimpleNamespace(sec=now//10**9, nanosec=now%10**9)),
            num_of_npcs=0,num_of_pedestrian=0,num_of_obstacle=0,
            npc_list=[],pedestrian_list=[],obstacle_list=[])
        gate.observe_morai_objects(message, now)
    assert tick(gate, now, None, progress=94., speed=1.)['reason']=='RIGHT_CROSSING_CLEARANCE_UNVERIFIED'
    assert tick(gate, now+50_000_000, 'red')['hold']
    assert tick(gate, now+100_000_000, None)['reason']=='MORAI_RIGHT_EMPTY_SCENE_RELEASE'
    assert tick(gate, now+410_000_000, None)['hold']
    message.num_of_pedestrian=1
    gate.observe_morai_objects(message, now+100_000_000)
    assert not gate.morai_scene_clear(now+100_000_000)


def test_right_turn_waits_for_clearance_and_route_change_cannot_permit_entry():
    gate = make_gate('right')
    for i in range(4):
        result = tick(gate, 10**9 + i * 150_000_000, 'green')
        assert result['hold'] and result['reason'] == 'RIGHT_CROSSING_CLEARANCE_UNVERIFIED'
    result = tick(gate, 1_600_000_000, 'green', route=dict(ROUTE, link_ids=['elsewhere', 'junction']))
    assert result['hold'] and result['reason'] == 'ROUTE_NOT_REVIEWED_FOR_SIGNALS'


def test_kcity_catalog_resolves_all_reviewed_routes():
    path = Path(__file__).resolve()
    map_dir = path.parents[4] / 'local_data/kcity_mgeo'
    if not map_dir.exists():
        pytest.skip('K-City map is unavailable')
    config = json.loads((path.parents[1] / 'config/traffic_light_associations.kcity_demo.json').read_text())
    planner = DijkstraPlanner(map_dir)
    gate = TrafficLightGate(config)
    for review in config['routes']:
        route = planner.plan_route(review['link_ids'][0], config['route_node_ids'])
        for stop in review['stops']:
            gate.reset()
            result = gate.decision(True, route, stop['arc_m'] - 5., 0., 10**9,
                                   route_node_ids=config['route_node_ids'])
            assert result['binding_failure_reason'] is None
            assert result['stop_line_id'] == stop['id']
            assert result['hold']
