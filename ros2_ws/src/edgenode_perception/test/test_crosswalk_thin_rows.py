"""Separate thin-row eligibility; keep longitudinal gates and road-mark negatives."""
from pathlib import Path
import json

import cv2
import numpy as np
import pytest

from edgenode_perception.crosswalk_logic import CrosswalkConfig, detect_crosswalk


def cfg():
    return CrosswalkConfig(white_min_value=170, white_max_saturation=100)


def thin_row(*, centers=(268, 303, 338, 373), height=6):
    f = np.zeros((480, 640, 3), np.uint8)
    for x in centers:
        cv2.rectangle(f, (x-9, 240), (x+9, 240+height-1), (255,)*3, -1)
    return f


@pytest.mark.parametrize('height', [5, 6, 7])
def test_thin_compressed_row_detects_without_lowering_forward_minimums(height):
    r = detect_crosswalk(thin_row(height=height), cfg())
    d = r['diagnostics']
    assert r['detected'] and r['pattern_type'] == 'THIN_COMPRESSED_ZEBRA'
    assert d['zebra_forward_candidates'] == 0
    assert d['zebra_rejected']['SIZE'] > 0
    assert d['zebra_thin_candidates'] == 4  # Two masks cannot double-count pieces.
    assert d['zebra_limits']['height_px'][0] == 12.
    assert d['zebra_limits']['short_side_px'][0] == 7.68
    assert d['zebra_thin_limits']['min_pieces'] == 4
    json.dumps(r, allow_nan=False)


def test_three_small_fragments_do_not_qualify_for_new_thin_branch():
    r = detect_crosswalk(thin_row(centers=(270, 310, 350)), cfg())
    assert not r['detected'] and r['score'] == 0.


@pytest.mark.parametrize('kind', ['broken_alignment', 'irregular_spacing', 'off_center',
    'size_mismatch', 'single_stopline', 'lane_dashes', 'arrows', 'bus_text', 'uniform_road'])
def test_thin_branch_road_mark_negatives(kind):
    f = np.zeros((480, 640, 3), np.uint8)
    centers = (268, 303, 338, 373)
    if kind in ('broken_alignment', 'size_mismatch'):
        for index, x in enumerate(centers):
            y = 240+index*5 if kind == 'broken_alignment' else 240
            height = 12 if kind == 'size_mismatch' and index == 2 else 6
            cv2.rectangle(f, (x-9, y), (x+9, y+height-1), (255,)*3, -1)
    elif kind == 'irregular_spacing':
        f = thin_row(centers=(220, 255, 340, 390))
    elif kind == 'off_center':
        f = thin_row(centers=(160, 195, 230, 265))
    elif kind == 'single_stopline':
        cv2.rectangle(f, (180, 240), (450, 246), (255,)*3, -1)
    elif kind == 'lane_dashes':
        for x in centers:
            cv2.rectangle(f, (x-2, 235), (x+2, 260), (255,)*3, -1)
    elif kind == 'arrows':
        for x in centers:
            cv2.arrowedLine(f, (x, 270), (x, 230), (255,)*3, 4, tipLength=.35)
    elif kind == 'bus_text':
        cv2.putText(f, 'BUS', (265, 250), cv2.FONT_HERSHEY_SIMPLEX, .6, (255,)*3, 2)
        cv2.line(f, (220, 300), (260, 220), (255, 80, 0), 10)
    else:
        f[:] = 180
    r = detect_crosswalk(f, cfg())
    assert not r['detected']
    if kind == 'arrows':
        assert r['diagnostics']['zebra_thin_rejected']['RAW_COMPONENT'] >= 4


def test_configuration_cannot_reduce_thin_row_minimum_to_three():
    with pytest.raises(ValueError, match='MINIMUM_FOUR_THIN_PIECES'):
        CrosswalkConfig(zebra_thin_min_pieces=3).validate()


def test_saved_morai_case_with_matching_contour_and_rejection_counts():
    path = Path(__file__).resolve().parents[4]/'dataset/traffic_light/selected/images/20261104_154741_300_000104.jpg'
    if not path.exists():
        pytest.skip('Recorded MORAI image not installed')
    r = detect_crosswalk(cv2.imread(str(path)), cfg())
    d = r['diagnostics']
    assert r['detected'] and r['pattern_type'] == 'THIN_COMPRESSED_ZEBRA'
    assert r['score'] > .8
    # These remain forward-mode failures, even when the independent thin mode succeeds.
    assert d['zebra_forward_candidates'] == 0 and d['zebra_rejected']['SIZE'] == 60
    assert d['zebra_contour_count'] == 61 and d['contour_count'] == 26
    assert d['zebra_thin_candidates'] >= 4
    group = next(g for g in d['zebra_thin_groups'] if not g['failures'] and len(g['centers_xy']) == 4)
    assert group['gaps_px'] == pytest.approx([34.5, 35., 34.])
    assert group['y_spread_px'] <= 1.


@pytest.mark.parametrize('filename', [
    '20261103_210131_982_000216.jpg', '20261103_210132_515_000217.jpg',
    '20261103_210142_406_000236.jpg', '20261103_210206_583_000282.jpg',
    '20261103_211355_090_000078.jpg', '20261103_211355_623_000079.jpg',
    '20261103_211442_620_000169.jpg', '20261103_211444_204_000172.jpg',
    '20261103_211444_704_000173.jpg', '20261103_211445_221_000174.jpg',
    '20261104_154741_300_000104.jpg',
])
def test_visually_checked_thin_rows_in_saved_morai_images(filename):
    path = Path(__file__).resolve().parents[4]/'dataset/traffic_light/selected/images'/filename
    if not path.exists():
        pytest.skip('Recorded MORAI image not installed')
    r = detect_crosswalk(cv2.imread(str(path)), cfg())
    assert r['detected'] and r['pattern_type'] == 'THIN_COMPRESSED_ZEBRA'
