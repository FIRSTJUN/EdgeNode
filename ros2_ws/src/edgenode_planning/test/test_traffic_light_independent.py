import json
from pathlib import Path

import rclpy
from rclpy.context import Context
from rclpy.parameter import Parameter

from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.route_stopline_fallback import map_associations
from edgenode_planning.signal_control import SignalControl
from edgenode_planning.traffic_light_safety_node import TrafficLightSafetyNode


ROOT = Path('/workspace')
ROUTE_NODES = [
    'A119BS010174', 'A119BS010164', 'A119BS010702', 'A119BS010283',
    'A119BS010227', 'A119BS010191', 'A119BS010147', 'A119BS010752',
    'A119BS010142', 'A119BS010145', 'A119BS010206', 'A119BS010299',
    'A119BS010312', 'A119BS010263', 'A119BS010341', 'A119BS010328',
    'A119BS010260', 'A119BS010184',
]


def test_safety_node_accepts_launch_string_array_override():
    context = Context()
    rclpy.init(context=context)
    node = None
    try:
        node = TrafficLightSafetyNode(
            context=context,
            parameter_overrides=[
                Parameter(
                    'association_file', value=str(
                        ROOT / 'ros2_ws/src/edgenode_planning/config/'
                        'kcity_traffic_signals.json')),
                Parameter('mgeo_dir', value=str(ROOT / 'local_data/kcity_mgeo')),
                Parameter('hdmap_dir', value=str(ROOT / 'local_data/kcity_hdmap')),
                Parameter('route_start_link_id', value='A219BS010380'),
                Parameter('route_node_ids', value=ROUTE_NODES),
            ],
        )
        parameter = node.get_parameter('route_node_ids')
        assert parameter.type_ == Parameter.Type.STRING_ARRAY
        assert list(parameter.value) == ROUTE_NODES
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown(context=context)


def route_with_ranges():
    planner = DijkstraPlanner(ROOT / 'local_data/kcity_mgeo')
    route = planner.plan_route('A219BS010380', ROUTE_NODES)
    points, ranges = [], []
    for link_id in route['link_ids']:
        source = planner.links_by_id[link_id]['points']
        first = len(points) - int(bool(points and points[-1] == source[0]))
        for point in source:
            if not points or points[-1] != point:
                points.append(point.copy())
        ranges.append((first, len(points) - 1))
    return dict(route, points=points, link_point_ranges=ranges)


def test_reviewed_catalog_covers_basic_route_without_anonymous_blockers():
    path = ROOT / 'ros2_ws/src/edgenode_planning/config/kcity_traffic_signals.json'
    config = json.loads(path.read_text())
    route = route_with_ranges()
    entries = map_associations(config, route)
    assert [(row['controlled_link_id'], row['outgoing_link_id']) for row in entries] == [
        ('A219BS010395', 'A219BS010656'),
        ('A219BS010419', 'A219BS010632'),
        ('A219BS010429', 'A219BS010607'),
    ]
    assert all(not row.get('blocker') for row in entries)
    control = SignalControl(
        path, mgeo_dir=ROOT / 'local_data/kcity_mgeo',
        boundary_dir=ROOT / 'local_data/kcity_hdmap')
    assert control.reviewed
    assert control._camera_binding() == ('Camera-4', [640, 480])


def test_camera4_green_release_never_raises_existing_target(tmp_path):
    route = dict(points=[[0., 0.], [100., 0.], [120., 0.]],
                 link_ids=['approach', 'connector'], goal_node_id='goal')
    config = {
        'schema': 4,
        'mode': 'REVIEWED_ROUTE_STOPLINES',
        'route_node_ids': ['goal'],
        'ego_roi': {
            'camera_topic': '/camera/image/compressed',
            'camera_frame_id': 'Camera-4',
            'image_size': [640, 480],
            'roi_xyxy_norm': [.1, 0., .9, .55],
            'min_confidence': .5,
        },
        'stop_policy': {
            'deceleration_mps2': 1.5, 'reaction_sec': 1.,
            'reference_stop_margin_m': 5., 'approach_m': 100.,
        },
        'stop_lines': {'line': {
            'directed_link_pair': route['link_ids'], 'movement': 'straight',
            'xy': [[100., -3.], [100., 3.]], 'signal_candidates': [],
        }},
        'routes': [{
            'sha256': __import__(
                'edgenode_planning.traffic_light_gate', fromlist=['route_digest']
            ).route_digest(route['points']),
            'link_ids': route['link_ids'],
            'stops': [{'id': 'line', 'link_index': 0,
                       'arc_m': 100., 'heading_rad': 0.}],
        }],
    }
    path = tmp_path / 'signals.json'
    path.write_text(json.dumps(config))
    control = SignalControl(path)
    result = None
    for now in (1_000_000_000, 1_150_000_000,
                1_300_000_000, 1_450_000_000):
        control.observe_detection(json.dumps({
            'stamp': {'sec': now // 1_000_000_000,
                      'nanosec': now % 1_000_000_000},
            'frame_id': 'Camera-4', 'image_width': 640, 'image_height': 480,
            'position_frame': 'image_pixels', 'valid': True,
            'predictions': [{
                'label': 'green', 'confidence': .9,
                'x': 330., 'y': 50., 'w': 40., 'h': 16.,
            }],
        }), now)
        result = control.decision(
            route=route, progress=95., speed_kmh=0., speed_stamp=now,
            now=now, heading_diff=0., waypoints=['goal'], ego_yaw=0.)
    assert result['reason'] == 'GREEN_RELEASE'
    assert control.limit(0., result) == 0.
    assert control.limit(12., result) <= 12.
