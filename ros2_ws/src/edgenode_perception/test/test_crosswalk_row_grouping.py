"""Measured interleaved-depth failure, with unchanged detector thresholds."""
import json
from pathlib import Path

import cv2
import numpy as np
import pytest

from edgenode_perception.crosswalk_logic import CrosswalkConfig, detect_crosswalk


def config():
    return CrosswalkConfig(crosswalk_roi=(.2, .45, .8, .72),
                           white_min_value=170, white_max_saturation=100)


def test_interleaved_depths_do_not_hide_consistent_compressed_zebra_row():
    f = np.zeros((480, 640, 3), np.uint8)
    # In x order: row A, other depth, row A, other depth, row A.
    for x, y in ((230, 275), (270, 240), (310, 275), (350, 310), (390, 275)):
        cv2.rectangle(f, (x-18, y), (x+18, y+8), (255,)*3, -1)
    r = detect_crosswalk(f, config())
    assert r['detected'] and r['pattern_type'] == 'COMPRESSED_ZEBRA_LOCAL_CONTRAST'
    group = next(g for g in r['diagnostics']['zebra_compressed_groups'] if not g['failures'])
    assert group['y_spread_px'] <= 12.
    assert group['gap_cv'] <= .35
    assert len(r['stripes']) == 3


def test_row_partition_does_not_relax_y_alignment_or_bridge_missing_pieces():
    f = np.zeros((480, 640, 3), np.uint8)
    for x, y in ((230, 240), (310, 270), (390, 300)):
        cv2.rectangle(f, (x-18, y), (x+18, y+8), (255,)*3, -1)
    r = detect_crosswalk(f, config())
    assert not r['detected'] and r['score'] == 0.
    assert not r['diagnostics']['zebra_compressed_groups']


def test_numerical_candidate_reasons_and_thresholds_are_json_finite():
    f = np.zeros((480, 640, 3), np.uint8)
    cv2.rectangle(f, (250, 290), (291, 303), (255,)*3, -1)
    r = detect_crosswalk(f, config())
    candidate = next(c for c in r['candidates'] if c['mode'] == 'FORWARD_ZEBRA')
    assert candidate['reason'] == 'SIZE'
    assert 'HEIGHT_WIDTH_RATIO' in candidate['size_failures']
    assert candidate['metrics']['height_width_ratio'] < .4
    assert candidate['metrics']['area_px2'] > 0
    assert r['diagnostics']['zebra_limits']['compressed_max_y_spread_px'] == 12.
    json.dumps(r, allow_nan=False)


def test_forward_row_slope_failure_is_measured_without_relaxing_limit():
    f = np.zeros((480, 640, 3), np.uint8)
    for x, y in ((230, 258), (310, 282), (390, 306)):
        cv2.rectangle(f, (x-10, y-25), (x+10, y+25), (255,)*3, -1)
    r = detect_crosswalk(f, config())
    assert not r['detected'] and r['score'] == 0.
    g = next(g for g in r['diagnostics']['zebra_forward_groups'] if g['failure'] == 'ROW_ALIGNMENT')
    assert any(abs(e['slope']) > .25 for e in g['envelopes'])


@pytest.mark.parametrize('filename,gaps,max_spread', [
    ('20261103_211451_975_000187.jpg', [75., 74.], 2.),
    ('20261104_154741_817_000105.jpg', [77., 66.5], 1.),
])
def test_recorded_morai_row_previously_hidden_by_other_depth_candidates(filename, gaps, max_spread):
    path = Path(__file__).resolve().parents[4]/'dataset/traffic_light/selected/images'/filename
    if not path.exists():
        pytest.skip('Recorded MORAI image not installed')
    r = detect_crosswalk(cv2.imread(str(path)), config())
    assert r['detected'] and r['pattern_type'] == 'COMPRESSED_ZEBRA_LOCAL_CONTRAST'
    group = next(g for g in r['diagnostics']['zebra_compressed_groups'] if not g['failures'])
    assert group['gaps_px'] == pytest.approx(gaps)
    assert group['y_spread_px'] <= max_spread
    assert r['score'] >= .8
    assert r['detector_policy'] == 'OPENCV_ZEBRA_THIN_ROWS_V3'
