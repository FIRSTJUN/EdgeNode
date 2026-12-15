import json

import pytest

from edgenode_planning.speed_sign_limit import SpeedSignLimit
from edgenode_planning.traffic_light_gate import route_digest

ROUTE = {'points': [[0., 0.], [100., 0.]]}


def binding(name='sign_30', *, link='forward', start=0, end=10):
    return dict(sign_id=name, class_name=name, link_id=link, lane_reviewed=True,
                start_arc_m=start, end_arc_m=end, roi_xyxy_normalized=[.6, .1, .9, .5])


def make_gate(tmp_path, bindings, **options):
    config = tmp_path / 'signs.json'
    config.write_text(json.dumps(dict(schema=1, route_sha256=route_digest(ROUTE['points']), bindings=bindings)))
    return SpeedSignLimit(config, **options)


def detection(name='sign_30', confidence=.95, box=None):
    return dict(class_name=name, class_id={'sign_30': 0, 'sign_50': 1}.get(name, 2),
                confidence=confidence, bbox_xyxy_px=box or [435, 70, 455, 90])


def packet(stamp, detections):
    return json.dumps(dict(timestamp_sec=stamp // 10**9, timestamp_nanosec=stamp % 10**9,
                           frame_id='Camera-1', image_width=640, image_height=480, detections=detections))


def send(gate, stamp, detections, *, link='forward', arc=5, heading=0, distance=.2, now=None, route=ROUTE):
    gate.observe(packet(stamp, detections))
    gate.update(route, arc, link, distance, heading, stamp if now is None else now)


def test_confirm_both_limits_and_retain_other_caps(tmp_path):
    gate = make_gate(tmp_path, [binding(), binding('sign_50', start=10, end=20)])
    send(gate, 1_400_000_000, [detection()])
    assert [gate.limit(value) for value in (60., 30., 20., 0.)] == [30., 30., 20., 0.]
    send(gate, 1_600_000_000, [])
    assert gate.limit(60) == 30
    send(gate, 1_800_000_000, [detection('sign_50')], arc=15, now=2_500_000_000)
    assert gate.limit(60) == 30
    for stamp in (2_600_000_000, 2_800_000_000, 3_000_000_000):
        send(gate, stamp, [detection('sign_50')], arc=15)
    assert [gate.limit(value) for value in (60., 30., 20., 0.)] == [50., 30., 20., 0.]
    gate.update(None, None, '', 0., 0., 8_000_000_000)
    assert gate.limit(60) == 50


@pytest.mark.parametrize('context', [
    {'link': 'opposite'}, {'link': 'parallel'}, {'heading': 175}, {'distance': 2},
    {'route': {'points': [[0., 1.], [100., 1.]]}}, {'arc': 50},
])
def test_wrong_lane_heading_route_or_scope_cannot_change_limit(tmp_path, context):
    gate = make_gate(tmp_path, [binding()])
    for stamp in (10**9, 1_200_000_000, 1_400_000_000):
        send(gate, stamp, [detection()], **context)
    assert gate.limit(60) == 60


@pytest.mark.parametrize('rows', [
    [detection('traffic_cone')], [detection(confidence=.4)], [detection('sign_50')],
    [detection(box=[20, 40, 60, 80])], [detection(), detection('sign_50')],
    [dict(detection(), class_id=99)],
])
def test_invalid_or_ambiguous_detection_cannot_apply_limit(tmp_path, rows):
    gate = make_gate(tmp_path, [binding()])
    for stamp in (10**9, 1_200_000_000, 1_400_000_000):
        send(gate, stamp, rows)
    assert gate.limit(60) == 60


def test_replay_bad_json_and_discontinuous_boxes_do_not_confirm(tmp_path):
    gate = make_gate(tmp_path, [binding('sign_50')])
    for _ in range(5):
        send(gate, 10**9, [detection('sign_50')])
    assert gate.limit(60) == 60
    gate.observe('not JSON')
    gate.update(ROUTE, 5, 'forward', .1, 0, 1_010_000_000)
    assert gate.reason == 'DETECTION_INVALID'
    for i, x in enumerate((435, 520, 435)):
        send(gate, 1_100_000_000 + i * 200_000_000,
             [detection('sign_50', box=[x, 70, x + 20, 90])])
    assert gate.limit(60) == 60 and gate.count == 1


def test_cones_do_not_block_or_replace_a_confirmed_speed_sign(tmp_path):
    gate = make_gate(tmp_path, [binding()])
    cone = detection('traffic_cone')
    for stamp in (10**9, 1_200_000_000, 1_400_000_000):
        send(gate, stamp, [cone, detection()])
    assert gate.limit(60) == 30
    send(gate, 1_600_000_000, [cone])
    assert gate.limit(60) == 30
    assert gate.count == 0


def test_overlapping_map_bindings_cannot_prove_unique_lane(tmp_path):
    gate = make_gate(tmp_path, [binding(), binding('sign_50')])
    send(gate, 10**9, [detection()])
    assert gate.reason == 'NO_UNIQUE_REVIEWED_LANE_BINDING'
    assert gate.limit(60) == 60


def test_map_binding_follows_link_station_across_routes_and_replaces_both_ways(tmp_path):
    from hashlib import sha256

    source = tmp_path / 'link_set.json'
    source.write_text('[]')
    config = tmp_path / 'signs.json'
    config.write_text(json.dumps(dict(
        schema=2, link_set_sha256=sha256(source.read_bytes()).hexdigest(),
        bindings=[binding(), binding('sign_50', link='next', start=1, end=8)],
    )))
    gate = SpeedSignLimit(config, tmp_path)
    route = dict(points=[[-20., 0.], [0., 0.], [10., 0.], [20., 0.]],
                 link_ids=['prefix', 'forward', 'next'], link_point_ranges=[(0, 1), (1, 2), (2, 3)])
    stamp = 10**9
    for name, link, arc, cap in [('sign_30', 'forward', 25, 30.),
                                 ('sign_50', 'next', 35, 50.)]:
        for _ in range(3):
            send(gate, stamp, [detection(name)], link=link, arc=arc, route=route)
            stamp += 200_000_000
        assert gate.limit(60.) == cap
    new_route = dict(points=[[0., 0.], [10., 0.]], link_ids=['forward'], link_point_ranges=[(0, 1)])
    for _ in range(3):
        send(gate, stamp, [detection()], arc=5, route=new_route)
        stamp += 200_000_000
    assert gate.limit(60.) == 30.
    source.write_text('[1]')
    assert not SpeedSignLimit(config, tmp_path).bindings


def test_boundary_conflict_while_holding_fifty_cannot_reaccelerate_on_loss(tmp_path):
    gate = make_gate(tmp_path, [binding('sign_50'), binding(start=10, end=20)])
    for stamp in (10**9, 1_100_000_000, 1_200_000_000):
        send(gate, stamp, [detection('sign_50')])
    assert gate.limit(60) == 50
    send(gate, 1_300_000_000, [detection(box=[385, 70, 420, 95]),
                               detection('sign_50', box=[380, 70, 421, 96])], arc=15)
    assert gate.reason == 'SAME_SIGN_CLASS_CONFLICT'
    assert gate.limit(60) == 30
    send(gate, 1_400_000_000, [], arc=15)
    assert gate.limit(60) == 30
    for stamp in (1_500_000_000, 1_600_000_000, 1_700_000_000):
        send(gate, stamp, [detection()], arc=15)
    assert gate.diagnostics()['sign_id'] == 'sign_30'
    assert gate.limit(60) == 30


def test_distinct_other_sign_outside_lane_is_not_suppressed(tmp_path):
    gate = make_gate(tmp_path, [binding()])
    for stamp in (10**9, 1_100_000_000, 1_200_000_000):
        send(gate, stamp, [detection(), detection('sign_50', box=[180, 70, 210, 90])])
    assert gate.reason == 'LIMIT_CONFIRMED'
    assert gate.limit(60) == 30


def test_single_wrong_fifty_at_a_reviewed_thirty_blocks_retained_fifty(tmp_path):
    gate = make_gate(tmp_path, [binding('sign_50'), binding(start=10, end=20)])
    for stamp in (10**9, 1_100_000_000, 1_200_000_000):
        send(gate, stamp, [detection('sign_50')])
    send(gate, 1_300_000_000, [], arc=15)
    assert gate.limit(60) == 50  # a plain dropout still retains the last limit
    send(gate, 1_400_000_000, [detection('sign_50')], arc=15)
    assert gate.reason == 'REVIEWED_30_CONTRADICTION'
    assert gate.limit(60) == 30


def test_asymmetric_thresholds_and_hold(tmp_path):
    gate = make_gate(tmp_path, [binding(), binding('sign_50', start=10, end=20)])
    send(gate, 1_000_000_000, [detection(confidence=.699999)])
    assert gate.limit(60) == 60
    send(gate, 1_100_000_000, [detection(confidence=.70)])
    assert gate.limit(60) == 30
    send(gate, 1_200_000_000, [detection('sign_50', confidence=.799999)], arc=15)
    assert gate.count == 0
    for stamp in (1_300_000_000, 1_400_000_000):
        send(gate, stamp, [detection('sign_50', confidence=.80)], arc=15)
        assert gate.limit(60) == 30
    send(gate, 1_500_000_000, [detection('sign_50', confidence=.80)], arc=15)
    assert gate.limit(60) == 50
    send(gate, 1_600_000_000, [], arc=15)
    assert gate.limit(60) == 50


def test_asymmetric_policy_rejects_conflict_and_wrong_heading(tmp_path):
    gate = make_gate(tmp_path, [binding(), binding('sign_50', start=10, end=20)])
    send(gate, 10**9, [detection()])
    send(gate, 1_200_000_000,
         [detection('sign_50'), detection(confidence=.66)], arc=15)
    assert gate.limit(60) == 30
    send(gate, 1_400_000_000, [detection('sign_50')], arc=15, heading=175)
    assert gate.limit(60) == 30


@pytest.mark.parametrize('context', [
    {'link': 'parallel'}, {'link': 'opposite'}, {'heading': 175}, {'arc': 25},
])
def test_asymmetric_policy_cannot_raise_speed_outside_reviewed_lane(tmp_path, context):
    gate = make_gate(tmp_path, [binding(), binding('sign_50', start=10, end=20)])
    send(gate, 10**9, [detection()])
    trial_context = {'arc': 15, **context}
    send(gate, 1_200_000_000, [detection('sign_50', confidence=.99)], **trial_context)
    assert gate.limit(60.) == 30.


def distance_scenario(tmp_path, bindings):
    from hashlib import sha256
    source = tmp_path / 'link_set.json'
    source.write_text('[]')
    config = tmp_path / 'signs.json'
    config.write_text(json.dumps(dict(schema=2, link_set_sha256=sha256(source.read_bytes()).hexdigest(),
                                     bindings=bindings)))
    route = dict(points=[[0., 0.], [50., 0.], [240., 0.]], link_ids=['forward', 'next'],
                 link_point_ranges=[(0, 1), (1, 2)])
    gate = SpeedSignLimit(config, tmp_path, hold_distance_m=100.)
    stamp = 10**9

    def tick(arc, rows=None, *, speed=36., release=True, path=route, distance=.2, link=None):
        nonlocal stamp
        stamp += 100_000_000
        if rows is not None:
            gate.observe(packet(stamp, rows))
        gate.update(path, arc, link or ('forward' if arc <= 50 else 'next'), distance, 0., stamp,
                    pose_stamp=stamp, speed_kmh=speed, release_allowed=release)
    return gate, route, tick


def test_distance_window_starts_at_sign_and_stops_counting_during_signal_stop(tmp_path):
    gate, _, tick = distance_scenario(tmp_path, [dict(binding(), sign_arc_m=12.)])
    tick(5., [detection()], speed=0.)
    assert gate.limit(50.) == 30.
    assert gate.diagnostics()['hold_start_m'] == 12.
    assert gate.diagnostics()['hold_end_m'] == 112.
    tick(5.2, [detection()], speed=0., release=False)
    assert gate.diagnostics()['hold_progress_m'] == 5.
    assert gate.diagnostics()['hold_end_m'] == 112.
    for arc in range(6, 112):
        tick(float(arc))
    tick(112., release=False)
    assert gate.limit(50.) == 30. and gate.limit(0.) == 0.
    tick(112., speed=0.)
    assert gate.limit(50.) == 30.
    tick(113.)
    assert gate.reason == 'DISTANCE_HOLD_COMPLETE'
    assert gate.limit(50.) == 50.
    assert gate.limit(30.) == 30.  # upstream school/curve cap still wins
    assert gate.last_confirmed.sign_id == 'sign_30'


def test_new_sign_replaces_end_only_after_three_fifty_frames(tmp_path):
    first = dict(binding(), sign_arc_m=12.)
    second = dict(binding('sign_50', link='next', start=4., end=12.), sign_arc_m=15.)
    gate, _, tick = distance_scenario(tmp_path, [first, second])
    tick(5., [detection()])
    for arc in range(6, 55):
        tick(float(arc))
    for arc in (55., 56.):
        tick(arc, [detection('sign_50')])
        assert gate.limit(50.) == 30.
    tick(57., [detection('sign_50')])
    assert gate.limit(50.) == 50.
    assert gate.diagnostics()['hold_start_m'] == 65.
    assert gate.diagnostics()['hold_end_m'] == 165.


@pytest.mark.parametrize('fault', ['missing_station', 'jump', 'route_change', 'unmatched'])
def test_hold_never_expires_after_pose_or_route_uncertainty(tmp_path, fault):
    first = binding() if fault == 'missing_station' else dict(binding(), sign_arc_m=12.)
    gate, route, tick = distance_scenario(tmp_path, [first])
    tick(5., [detection()])
    if fault == 'jump':
        tick(113.)
    elif fault == 'route_change':
        tick(6., path=dict(route))
    elif fault == 'unmatched':
        tick(6., distance=2.)
    for arc in range(6, 120):
        tick(float(arc))
    assert gate.diagnostics()['hold_frozen'] is True
    assert gate.limit(50.) == 30.


def test_unresolved_downstream_thirty_blocks_return_to_fifty(tmp_path):
    entries = [dict(binding(), sign_arc_m=12.),
               dict(binding(link='next', start=50., end=60.), sign_id='next_30', sign_arc_m=65.)]
    gate, _, tick = distance_scenario(tmp_path, entries)
    tick(5., [detection()])
    for arc in range(6, 117):
        tick(float(arc))
    assert gate.limit(50.) == 30.
