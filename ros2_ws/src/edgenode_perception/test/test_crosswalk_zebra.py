"""Offline geometry regressions. Real recorded scene labels are intentionally limited."""
import json
from pathlib import Path

import cv2
import numpy as np
import pytest

from edgenode_perception.crosswalk_logic import (
    CrosswalkConfig, CrosswalkStability, detect_crosswalk, render_crosswalk_debug)


def zebra(*, centers=(230, 310, 390), width=22, height=70, tilt=0, value=255):
    frame = np.zeros((480, 640, 3), np.uint8)
    for x in centers:
        poly = cv2.boxPoints(((float(x), 275.), (float(width), float(height)), float(tilt)))
        cv2.fillPoly(frame, [poly.astype(np.int32)], (value,)*3)
    return frame


def runtime_config():
    return CrosswalkConfig(crosswalk_roi=(.2, .3, .8, .72), white_min_value=170, white_max_saturation=100)


@pytest.mark.parametrize('tilt', [0, -25, 25])
@pytest.mark.parametrize('width,height', [(18, 70), (22, 70), (34, 80)])
def test_longitudinal_zebra_does_not_use_horizontal_angle_or_thickness_gate(tilt, width, height):
    r = detect_crosswalk(zebra(tilt=tilt, width=width, height=height))
    assert r['detected'] and r['pattern_type'] == 'FORWARD_ZEBRA'
    assert len(r['stripes']) >= 3 and r['score'] >= .8
    assert r['diagnostics']['rejected_angle']+r['diagnostics']['rejected_size'] >= 3
    if width == 18 and tilt == 0:
        assert r['diagnostics']['rejected_angle'] == 3
    assert 0 < r['distance_m'] < 40 and not r['distance_calibrated']


def test_projected_near_square_zebra_is_a_row_not_three_depth_stripes():
    r = detect_crosswalk(zebra(width=35, height=25))
    assert r['detected'] and r['pattern_type'] == 'FORWARD_ZEBRA'


def test_perspective_trapezoids_with_converging_axes_form_one_row():
    f = np.zeros((480, 640, 3), np.uint8)
    for x in (230, 310, 390):
        top = int(x+(320-x)*.15)
        cv2.fillPoly(f, [np.array([[top-8, 240], [top+8, 240],
                                   [x+15, 310], [x-15, 310]])], (255,)*3)
    r = detect_crosswalk(f)
    assert r['detected'] and r['pattern_type'] == 'FORWARD_ZEBRA'


@pytest.mark.parametrize('centers', [(230,), (230, 390), (140, 205, 270), (200, 270, 420)])
def test_single_two_off_center_and_irregular_pieces_fail(centers):
    assert not detect_crosswalk(zebra(centers=centers))['detected']


@pytest.mark.parametrize('kind', ['lane_boundaries', 'stopline', 'arrows', 'bus_marking',
                                  'uniform_road', 'diamonds', 'staggered', 'edge_clipped'])
def test_non_crosswalk_road_marks_rejected(kind):
    f = np.zeros((480, 640, 3), np.uint8)
    if kind == 'lane_boundaries':
        cv2.line(f, (185, 345), (250, 220), (255,)*3, 12)
        cv2.line(f, (455, 345), (390, 220), (255,)*3, 12)
    elif kind == 'stopline':
        cv2.rectangle(f, (140, 280), (500, 295), (255,)*3, -1)
    elif kind == 'arrows':
        for x in (230, 310, 390):
            poly = np.array([[x, 235], [x-20, 260], [x-7, 260], [x-7, 310],
                             [x+7, 310], [x+7, 260], [x+20, 260]])
            cv2.fillPoly(f, [poly], (255,)*3)
    elif kind == 'bus_marking':
        cv2.line(f, (190, 345), (260, 220), (255, 80, 0), 14)
        cv2.line(f, (450, 345), (380, 220), (255, 80, 0), 14)
        cv2.putText(f, 'BUS', (235, 295), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (255,)*3, 5)
    elif kind == 'uniform_road':
        f[:] = 185
    elif kind == 'diamonds':
        for x in (230, 310, 390):
            cv2.fillPoly(f, [np.array([[x, 240], [x-20, 275], [x, 310], [x+20, 275]])], (255,)*3)
    elif kind == 'staggered':
        for x, y in ((230, 235), (310, 275), (390, 315)):
            cv2.rectangle(f, (x-10, y-25), (x+10, y+25), (255,)*3, -1)
    else:
        for x in (230, 310, 390):
            cv2.rectangle(f, (x-10, 300), (x+10, 400), (255,)*3, -1)
    assert not detect_crosswalk(f, runtime_config())['detected']


def test_diagnostics_debug_and_stability_are_serializable_and_do_not_modify_image():
    f = zebra(); original = f.copy()
    r = detect_crosswalk(f)
    d = r['diagnostics']
    assert d['white_pixels'] > 0 and d['morphology_pixels'] > 0 and d['contour_count'] == 3
    assert d['zebra_forward_candidates'] == 3
    assert any(c['reason'] in ('ANGLE', 'SIZE') for c in r['candidates'])
    json.dumps(r, allow_nan=False)
    debug = render_crosswalk_debug(f, r)
    assert np.array_equal(f, original) and not np.array_equal(debug, original)
    s = CrosswalkStability(); cfg = CrosswalkConfig()
    assert not s.update(r, 1_000_000_000, cfg)
    assert not s.update(r, 1_000_000_000, cfg)
    assert not s.update(r, 1_150_000_000, cfg)
    assert s.update(r, 1_300_000_000, cfg)


def test_failure_reasons_distinguish_mask_loss_and_pattern_failure():
    empty = np.zeros((480, 640, 3), np.uint8)
    assert detect_crosswalk(empty)['reason'] == 'NO_WHITE_PIXELS'
    empty[260, 320] = 255
    assert detect_crosswalk(empty)['reason'] == 'MORPHOLOGY_REMOVED_ALL'
    r = detect_crosswalk(zebra(centers=(230, 390)))
    assert r['reason'] == 'NO_CONSISTENT_PATTERN' and r['score'] == 0.


@pytest.mark.parametrize('relative,expected', [
    ('dataset/traffic_light/selected/images/20261103_210154_878_000260.jpg', True),
    ('local_data/drive_diagnostics/traffic_association_20261108/live_evidence/camera_1794109224511000000_1053.compressed', True),
    ('local_data/drive_diagnostics/traffic_light_20261108/camera_smoke/camera.jpg', False),
    ('local_data/apf_frenet_live/capture_02/first_camera.jpg', False),
    ('dataset/traffic_light/selected/images/20261103_205955_874_000033.jpg', False),
    ('dataset/traffic_light/selected/images/20261104_160543_727_000248.jpg', False),
    ('dataset/traffic_light/selected/images/20261103_210152_211_000255.jpg', False),
])
@pytest.mark.parametrize('roi_top', [.30, .45])
def test_visually_reviewed_saved_morai_scenes_with_reported_runtime_parameters(relative, expected, roi_top):
    root = Path(__file__).resolve().parents[4]
    path = root/relative
    if not path.exists():
        pytest.skip('Local recorded MORAI image not installed')
    frame = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
    assert frame is not None
    cfg = runtime_config()
    cfg.crosswalk_roi = (.2, roi_top, .8, .72)
    assert detect_crosswalk(frame, cfg)['detected'] is expected
