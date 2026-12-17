"""Tiny independent MGeo/HD map fixture. Coordinates are local except SHP."""
import json

import pytest

from edgenode_planning.map_signal_coverage import road_limits


@pytest.fixture
def shapefile():
    return pytest.importorskip('shapefile', reason='Only synthetic SHP writing needs pyshp')


def test_ordinary_road_requires_both_negative_layers(tmp_path, shapefile):
    (tmp_path / 'global_info.json').write_text(json.dumps(dict(local_origin_in_global=[100, 200, 0])))
    links = [dict(idx=name, ngii=dict(LinkType=kind),
                  points=[[0, y], [0, y], [200, y]])
             for name, kind, y in [('plain', '6', 0), ('line', '6', 30), ('head', '6', 60),
                                   ('bound', '6', 90), ('connector', '1', 120)]]
    (tmp_path / 'link_set.json').write_text(json.dumps(links))
    with shapefile.Writer(str(tmp_path / 'B2_SURFACELINEMARK')) as layer:
        layer.field('Kind', 'C')
        layer.line([[[220, 227], [220, 233]]])
        layer.record('530')
    with shapefile.Writer(str(tmp_path / 'C1_TRAFFICLIGHT')) as layer:
        layer.field('LinkID', 'C')
        layer.point(245, 260)
        layer.record('bound')
    limits = road_limits(tmp_path, tmp_path)
    assert limits['plain'] is None
    assert limits['line'] == pytest.approx(120.)
    assert 0 < limits['head'] < 145.
    assert 'bound' not in limits
    assert 'connector' not in limits


def test_unregistered_empty_detection_is_not_permission():
    from edgenode_planning.traffic_light_gate import TrafficLightGate
    gate = TrafficLightGate()
    entry = dict(camera_frame_id='Camera-1', image_size=[640, 480], stop_arc_m=732.)
    frame = dict(frame_id='Camera-1', image_size=[640, 480], state='UNKNOWN', detections=[])
    for i in range(15):
        gate.received = frame['source_stamp_ns'] = (i+1)*100_000_000
        assert not gate.clear_view(gate.received, entry, 'UNKNOWN', frame, 726.)
    frame['intersection_view'] = dict(visible=True, stripe=True, lamp_veto=False)
    for i in range(7):
        gate.received = frame['source_stamp_ns'] = (16+i)*100_000_000
        assert gate.clear_view(gate.received, entry, 'UNKNOWN', frame, 726.) == (i == 6)
    frame['intersection_view']['lamp_veto'] = True
    assert not gate.clear_view(gate.received, entry, 'UNKNOWN', frame, 726.)
    frame['intersection_view']['lamp_veto'] = False
    assert not gate.clear_view(gate.received+600_000_000, entry, 'UNKNOWN', frame, 726.)


def test_remote_green_cannot_grant_or_override_red():
    import math
    from edgenode_planning.traffic_light_gate import TrafficLightGate
    gate = TrafficLightGate()
    gate.camera_pose = (35.51, 1138.94, math.radians(60.55))
    head = dict(id='C119BS010001', xy=[63.705, 1187.783])
    entry = dict(inferred='no_mapped_head', distant_heads=[head])
    row = dict(class_name='green', box_xyxy=[321., 171., 330., 173.],
               lamp_evidence=dict(reason='INSUFFICIENT_RESOLUTION_OR_ASPECT', lamps={}))
    payload = dict(state='GREEN', detections=[row])
    assert gate.remote_green(entry, payload) == head['id']
    assert gate.remote_green(entry, dict(payload, state='RED')) is None
    assert gate.remote_green(entry, dict(payload, detections=[row, row])) is None
    assert gate.remote_green(dict(entry, distant_heads=[head, head]), payload) is None
    assert gate.remote_green(dict(entry, inferred='direct_head'), payload) is None


def test_projected_head_rejects_overlapping_directions():
    from edgenode_planning.map_signal_coverage import projected_head
    head = dict(id='ego', xy=[45., 0.])
    entry = dict(map_signal_candidates=[head], nearby_heads=[head])
    assert projected_head(entry, (0., 0., 0.)) == .5
    entry['nearby_heads'].append(dict(id='other', xy=[45., 2.]))
    assert projected_head(entry, (0., 0., 0.)) is None


@pytest.mark.parametrize('conflict', [False, True])
def test_single_lane_shared_motor_head_requires_unique_owner(tmp_path, conflict, shapefile):
    (tmp_path / 'global_info.json').write_text(json.dumps(dict(local_origin_in_global=[0, 0, 0])))
    links = [dict(idx='in', from_node_idx='start', to_node_idx='stop',
                  ngii=dict(LinkType='6', LaneNo='1'), points=[[0, 0], [18, 0]])]
    for name, end in [('straight', [48, 0]), ('turn', [25, -25])]:
        links.append(dict(idx=name, from_node_idx='stop', to_node_idx=name,
                          ngii=dict(LinkType='1'), points=[[18, 0], end]))
    (tmp_path / 'link_set.json').write_text(json.dumps(links))
    with shapefile.Writer(str(tmp_path / 'B2_SURFACELINEMARK')) as layer:
        layer.field('Kind', 'C')
        layer.field('ID', 'C')
        layer.line([[[18, -2], [18, 2]]])
        layer.record('530', 'line')
    with shapefile.Writer(str(tmp_path / 'C1_TRAFFICLIGHT')) as layer:
        for key in ('ID', 'LinkID', 'Type'):
            layer.field(key, 'C')
        layer.field('Ref_Lane', 'N')
        layer.point(26, -1)
        layer.record('head', 'turn', '1', 1)
        layer.point(26, 2)
        layer.record('second', 'turn', '2' if conflict else '11', 1)
    limits = road_limits(tmp_path, tmp_path)
    assert (('in', 'straight') in limits.shared_heads) == (not conflict)


@pytest.mark.parametrize('case', ['foreign', 'unknown_owner', 'crossing', 'local_line', 'junction', 'mixed'])
def test_exit_road_near_foreign_lamp(tmp_path, case, shapefile):
    (tmp_path / 'global_info.json').write_text(json.dumps(dict(local_origin_in_global=[0, 0, 0])))

    def link(name, kind, start, end, points):
        return dict(idx=name, ngii=dict(LinkType=kind), from_node_idx=start,
                    to_node_idx=end, points=points)

    links = [
        link('entry', '1', 'a', 'b', [[-15, 0], [0, 0]]),
        link('exit', '6', 'b', 'c', [[0, 0], [25, 0]]),
        link('road', '1' if case == 'junction' else '6', 'c', 'd', [[25, 0], [45, 0]]),
        link('other', '1', 'u', 'v', [[5, 6], [5, -6] if case == 'crossing' else [-10, 6]]),
    ]
    (tmp_path / 'link_set.json').write_text(json.dumps(links))
    with shapefile.Writer(str(tmp_path / 'B2_SURFACELINEMARK')) as layer:
        layer.field('Kind', 'C')
        layer.field('ID', 'C')
        layer.line([[[5, 4], [5, 8]]])
        layer.record('530', 'other_line')
        if case == 'local_line':
            layer.line([[[22, -2], [22, 2]]])
            layer.record('530', 'local')
    with shapefile.Writer(str(tmp_path / 'C1_TRAFFICLIGHT')) as layer:
        for field in ('ID', 'LinkID', 'Type'):
            layer.field(field, 'C')
        layer.point(.5, 6)
        layer.record('lamp', 'missing' if case == 'unknown_owner' else 'other', '1')
        if case == 'mixed':
            layer.point(10, 4)
            layer.record('extra', 'unknown', '1')
    limits = road_limits(tmp_path, tmp_path)
    assert (limits['exit'] is None) == (case == 'foreign')


@pytest.mark.parametrize('extra_line', [False, True])
def test_connector_origin_head_requires_clear_interior(tmp_path, extra_line, shapefile):
    (tmp_path / 'global_info.json').write_text(json.dumps(dict(local_origin_in_global=[0, 0, 0])))
    (tmp_path / 'link_set.json').write_text(json.dumps([
        dict(idx='connector', ngii=dict(LinkType='1'), points=[[0, 0], [20, 0]])]))
    with shapefile.Writer(str(tmp_path / 'B2_SURFACELINEMARK')) as layer:
        layer.field('Kind', 'C')
        layer.field('ID', 'C')
        layer.line([[[0, -2], [0, 2]]])
        layer.record('530', 'origin')
        if extra_line:
            layer.line([[[16, -2], [16, 2]]])
            layer.record('530', 'inside')
    with shapefile.Writer(str(tmp_path / 'C1_TRAFFICLIGHT')) as layer:
        for field in ('ID', 'LinkID', 'Type'):
            layer.field(field, 'C')
        layer.point(6, 0)
        layer.record('lamp', 'connector', '1')
    limits = road_limits(tmp_path, tmp_path)
    assert limits.connector_origin_lines == ({} if extra_line else {'connector': 'origin'})
    assert 'connector' not in limits.clear_connector_interiors
