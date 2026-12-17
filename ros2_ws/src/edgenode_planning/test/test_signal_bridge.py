import json
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock

import pytest
import yaml

from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.map_matcher import MapMatcher
from edgenode_planning.route_resume import mission_suffix
from edgenode_planning.route_stopline_fallback import connector_geometry
from edgenode_planning.signal_bridge import SignalBridge
from edgenode_planning.vehicle_geometry import morai_sonata_collision_envelope


def test_passing_lane_requires_current_selected_dynamic_path():
    from edgenode_behavior_msgs.msg import BehaviorPlan
    from geometry_msgs.msg import PoseStamped

    bridge = object.__new__(SignalBridge)
    bridge.clock = Mock()
    bridge.clock.now.return_value.nanoseconds = 1_100_000_000
    bridge.matcher = MapMatcher('/workspace/local_data/kcity_mgeo')
    bridge.control = Mock()
    bridge.control.gate.road_limits.vehicle_signal_heads = []
    original, adjacent = 'A219BS010301', 'A219BS010302'
    bridge.route = dict(link_ids=[original], link_point_ranges=[(0, 100)])
    pose = (206.4382676583, 1471.8009284648, -1.58794993)
    plan = BehaviorPlan(module_id='phase_d_dynamic', active=True,
                        valid=True, control_state='D_PASS')
    plan.header.frame_id = 'map'
    plan.header.stamp.sec = 1
    plan.path.header = plan.header
    for y in (1480., 1460.):
        p = PoseStamped()
        p.pose.position.x, p.pose.position.y = 206.45, y
        plan.path.poses.append(p)
    bridge.observe_plan(plan)
    match = bridge.route_match(pose, 15, adjacent)
    assert match['link_id'] == original and match['distance'] == pytest.approx(.35, abs=.01)
    for link in ('A219BS010318', 'A219BS010323', None):
        with pytest.raises(ValueError, match='GEOMETRY_UNVERIFIED'):
            bridge.route_match(pose, 15, link)
    bridge.control.gate.road_limits.vehicle_signal_heads = [{'link_id': adjacent}]
    with pytest.raises(ValueError, match='GEOMETRY_UNVERIFIED'):
        bridge.route_match(pose, 15, adjacent)
    bridge.control.gate.road_limits.vehicle_signal_heads = []
    bridge.clock.now.return_value.nanoseconds = 1_600_000_001
    with pytest.raises(ValueError, match='GEOMETRY_UNVERIFIED'):
        bridge.route_match(pose, 15, adjacent)
    bridge.clock.now.return_value.nanoseconds = 1_100_000_000
    plan.module_id = 'phase_b_static'
    bridge.observe_plan(plan)
    with pytest.raises(ValueError, match='GEOMETRY_UNVERIFIED'):
        bridge.route_match(pose, 15, adjacent)


def test_default_route_and_common_connector_origin():
    cfg = Path('/workspace/config/s4_a/planning-normal-only-v3.yaml')
    profile = yaml.safe_load(cfg.read_text())['/planning_node']['ros__parameters']
    mgeo = profile['mgeo_dir']
    planner = DijkstraPlanner(mgeo)
    route = planner.plan_route(profile['route_start_link_id'], profile['route_node_ids'])
    node = Mock()
    node.map_matcher = MapMatcher(mgeo)
    now = 1_000_000_000
    node.get_clock.return_value.now.return_value.nanoseconds = now
    bridge = SignalBridge(node, Path(__file__).parents[1]/'config/signal_catalog.json',
                          mgeo, profile['avoidance_boundary_dir'])
    assert bridge.control.reviewed and bridge.control.gate.camera_first_unreviewed
    assert not bridge.control.gate.require_lamp_fusion
    assert bridge.control.gate.morai_unprotected_right
    assert not bridge.control.gate.morai_small_signal_recovery
    bridge.observe_velocity(0.)
    image = dict(frame_id='Camera-4', stamp=dict(sec=1, nanosec=0),
                 image_width=640, image_height=480, state='UNKNOWN', predictions=[],
                 position_frame='image_pixels', valid=False,
                 intersection_view=dict(visible=True, stripe=False,
                                        lamp_veto=False, lamp_components=[]))
    bridge.observe_camera(SimpleNamespace(data=json.dumps(image)))
    points = route['points']
    def decide(index, link):
        # Simulate the stamped Ego update that precedes each planning tick.
        bridge.speed_ns = now
        x, y = points[index][:2]
        x2, y2 = points[index+1][:2]
        yaw = math.atan2(y2-y, x2-x)
        arc = sum(math.dist(a[:2], b[:2]) for a, b in zip(points[:index], points[1:]))
        return bridge.evaluate(
            route, planner.links_by_id, profile['route_node_ids'], arc, (x, y, yaw),
            now, 'MATCHED', 'GLOBAL_PATH_READY', link, 0., 0., points[index:index+40], index)
    start = min(range(len(points)), key=lambda i: math.dist(points[i][:2], (13.53, 1100.04)))
    with pytest.raises(ValueError, match='SIGNAL_ROUTE_PREPARING'):
        decide(start, route['link_ids'][0])
    bridge.pending.result(timeout=20)
    assert bridge.control.limit(53.4, decide(start, route['link_ids'][0])) > 0
    first, last = bridge.route['link_point_ranges'][1]
    assert planner.links_by_id['A219BS010670']['from_node_idx'] == planner.links_by_id[
        route['link_ids'][1]]['from_node_idx']
    bridge.observe_velocity(5.)
    for i in range(start+1, first+2):
        now += 100_000_000
        node.get_clock.return_value.now.return_value.nanoseconds = now
        image['stamp'] = dict(sec=now//10**9, nanosec=now%10**9)
        bridge.observe_camera(SimpleNamespace(data=json.dumps(image)))
        turn = decide(i, 'A219BS010670' if i >= first else route['link_ids'][0])
    assert turn['signal_route_link'] == route['link_ids'][1]
    assert bridge.control.limit(30., turn) > 0, turn['reason']
    assert node.map_matcher.previous_link_id is None
    with pytest.raises(ValueError, match='GEOMETRY_UNVERIFIED'):
        bridge.route_match((0., 0., 0.), first)
    assert len(bridge.control.gate.route_stopline_index) == 12
    check_surveyed_approaches(bridge, planner)
    # A genuine jump must keep the original hold, even on a clear camera.
    now += 100_000_000
    node.get_clock.return_value.now.return_value.nanoseconds = now
    jump = decide(first+10, route['link_ids'][1])
    assert jump['reason'] == 'PROGRESS_DISCONTINUITY' and jump['hold']
    assert jump['input_values']['elapsed_s'] == pytest.approx(.1)
    assert jump['input_values']['delta_m'] > 2.
    assert bridge.control.limit(30., jump) == 0.
    node.get_clock.return_value.now.return_value.nanoseconds = now + 500_000_001
    with pytest.raises(ValueError, match='CAMERA_STALE'):
        decide(last-1, 'A219BS010670')


def check_surveyed_approaches(bridge, planner):
    from shapely.geometry import LineString, Point

    gate = bridge.control.gate
    # 347b846 morai_integrated_ko.md and the control vehicle profile both
    # reference the rear axle. The forward body extent is part of the 5 m.
    body = morai_sonata_collision_envelope()
    front = max(x for x, _ in body.polygon(0., 0., 0.))
    policy = gate.config['stop_policy']
    assert policy['front_offset_m'] == pytest.approx(front)
    assert front + policy['reference_stop_margin_m'] == pytest.approx(5.)
    limits = gate.road_limits
    entries = gate._fallback_cache[1]
    keyed = {row['controlled_link_id']: row for row in entries}
    # Each of these links touches a single line at its origin. Its incoming
    # approach still owns the decision, even if the next camera frame is red.
    origins = {
        'A219BS010638': ('A219BS010393', 'B219BS010139'),
        'A219BS010469': ('A219BS010404', 'B219BS010024'),
        'A219BS010586': ('A219BS010073', 'B219BS010026'),
    }
    no_head = {'A219BS010408', 'A219BS010411'}
    assert set(gate.config['uncontrolled_link_ids']) == set(origins) | no_head
    for key in gate.config['uncontrolled_link_ids']:
        assert key not in keyed
        assert not any(h['link_id'] == key for h in limits.vehicle_signal_heads)
        path = LineString([p[:2] for p in planner.links_by_id[key]['points']])
        touched = [line for line in limits.stopline_index.values()
                   if path.distance(LineString(line['xy'])) <= 2.]
        assert len(touched) == 1
        line = touched[0]
        assert not line['unresolved_heads']
        if key in origins:
            incoming, line_id = origins[key]
            row = keyed[incoming]
            assert row['outgoing_link_id'] == key
            assert (row.get('physical_stopline_id') or row['stop_line_id']) == line_id == line['id']
            assert Point(path.coords[0]).distance(LineString(line['xy'])) < .05
            assert sum(abs(e['stop_arc_m']-row['stop_arc_m']) <= .05 for e in entries) == 1
        else:
            # The entire B144 marking is separate from C039 on lane 407.
            assert line['id'] == 'B219BS010144' and not line['signal_candidates']
            assert all(LineString(line['xy']).distance(Point(head['xy'])) > 30.
                       for head in limits.vehicle_signal_heads)
    row = keyed['A219BS010404']
    line = limits.stopline_index[row['stop_line_id']]
    assert row['stop_line_xy'] == [list(point) for point in line['xy']]
    assert row['map_signal_candidates'] == line['signal_candidates']
    assert [h['owner_line'] for h in line['signal_candidates']] == [line['id']]
    direction, _ = connector_geometry(row['route_heading_rad'],
        planner.links_by_id[row['outgoing_link_id']]['points'])
    assert direction == row['movement'] == 'straight'


def test_camera4_resume_red_green_crossing_and_lost_authority():
    cfg = Path('/workspace/config/s4_a/planning-normal-only-v3.yaml')
    profile = yaml.safe_load(cfg.read_text())['/planning_node']['ros__parameters']
    mgeo = profile['mgeo_dir']
    planner = DijkstraPlanner(mgeo)
    waypoints = profile['route_node_ids']
    route = mission_suffix(planner, profile['route_start_link_id'], waypoints, 'A219BS010638')
    node = Mock()
    node.map_matcher = MapMatcher(mgeo)
    bridge = SignalBridge(node, Path(__file__).parents[1]/'config/signal_catalog.json',
                          mgeo, profile['avoidance_boundary_dir'])
    bridge.camera_subscription.handle = MagicMock()
    inbox = bridge.camera_subscription.handle.take_message
    inbox.return_value = None
    points = route['points']
    stations = [0.]
    for a, b in zip(points, points[1:]):
        stations.append(stations[-1] + math.dist(a[:2], b[:2]))
    now = 1_000_000_000

    def tick(index, color, speed, period=200_000_000):
        nonlocal now
        now += period
        node.get_clock.return_value.now.return_value.nanoseconds = now
        bridge.observe_velocity(speed)
        bridge.speed_ns = now
        frame = dict(position_frame='image_pixels', valid=True, frame_id='Camera-4',
                     image_width=640, image_height=480, state=color.upper(),
                     stamp=dict(sec=now//10**9, nanosec=now%10**9),
                     predictions=[dict(label=color, confidence=.96, x=320., y=151., w=23., h=7.)],
                     intersection_view=dict(visible=True, lamp_veto=True, stripe=False,
                                            lamp_components=[]))
        # A new detection may already be in DDS while the planner owns the
        # callback group. Its source stamp is the only evidence of freshness.
        inbox.return_value = (SimpleNamespace(data=json.dumps(frame)), {})
        x, y = points[index][:2]
        yaw = math.atan2(points[index+1][1]-y, points[index+1][0]-x)
        link = 'A219BS010638' if index == 2 else 'A219BS010404'
        bridge.publish(route, planner.links_by_id, waypoints, stations[index], (x, y, yaw),
                       now, 'MATCHED', 'GLOBAL_PATH_READY', link, 0., 0.,
                       points[index:index+50], index)
        assert bridge.camera_stamp == now
        inbox.return_value = None
        return json.loads(bridge.gate.publish.call_args.args[0].data)

    assert tick(2, 'red', 0.)['reason'] == 'SIGNAL_ROUTE_PREPARING'
    bridge.pending.result(timeout=20)
    resumed = tick(2, 'red', 0.)
    assert resumed['stop_line_id'] == 'B219BS010024' and not resumed['hold']
    line = resumed['stop_arc_m']
    idx = next(i for i, arc in enumerate(stations) if arc >= line-3.81)
    stop = next(i for i, arc in enumerate(stations) if arc >= line-5.)
    for stale in (False, True):
        bridge.control.gate.reset()
        red = tick(stop, 'red', 0.)
        assert red['hold'] and red['reason'] == 'RED_ACTIVE_STOPLINE'
        for _ in range(4):
            green = tick(stop, 'green', 0.)
        assert green['reason'] == 'GREEN_RELEASE' and not green['hold']
        for i in range(stop+1, idx):
            assert tick(i, 'green', 5.)['phase'] == 'GO_ON_GREEN'
        crossed = tick(idx, 'green', 5., 510_000_000 if stale else 200_000_000)
        if not stale:
            assert crossed['crossed_stopline_id'] == 'B219BS010024'
            assert crossed['stop_line_id'] == 'B219BS010018'
            assert tick(idx+1, 'green', 5.)['intersection_stage'] == 'INTERSECTION_TRAVERSAL'
        else:
            assert crossed['hold'] and crossed['reason'] == 'UNVERIFIED_STOP_LINE_CROSSING'
            snapshot = crossed['first_crossing_failure']
            assert snapshot['permission']['source_age_ms'] == 510.
            assert snapshot['previous_ticks'][-1]['reason'] == 'GREEN_RELEASE'
            assert tick(idx+1, 'green', 0.)['first_crossing_failure'] == snapshot
    node.get_clock.return_value.now.return_value.nanoseconds = now + 500_000_001
    bridge.take_pending_camera()
    assert bridge.camera_stamp == now
    inbox.side_effect = RuntimeError('DDS')
    bridge.take_pending_camera()
    assert bridge.camera_error == 'SIGNAL_CAMERA_TRANSPORT_ERROR:RuntimeError'
    assert bridge.camera_stamp == now
