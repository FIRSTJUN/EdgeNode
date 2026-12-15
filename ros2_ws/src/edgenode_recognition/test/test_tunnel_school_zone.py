"""MORAI exposure, sign, state transition and Planning integration regressions."""
import numpy as np
import pytest

from edgenode_recognition.school_zone_manager import SchoolZoneState
from edgenode_recognition.school_zone_road_node import pavement_observation
from edgenode_recognition.school_zone_yolo_node import sign_score


@pytest.mark.parametrize('color,expected', [
    ((140, 140, 140), 'GRAY'), ((12, 18, 60), 'UNKNOWN'), ((20, 20, 20), 'UNKNOWN'),
    ((255, 255, 255), 'UNKNOWN'), ((35, 50, 180), 'RED')])
def test_exposure(color, expected):
    frame = np.full((480, 640, 3), color, dtype=np.uint8)
    frame[:200] = (0, 0, 240)
    frame[300:] = 0
    assert pavement_observation(frame)[0] == expected


def test_overhead_pair_does_not_suppress_a_sign():
    im = np.full((480, 640, 3), 30, dtype=np.uint8)
    boxes = [[240, 15, 263, 43, .81], [328, 0, 352, 30, .75]]
    for x, y, *_ in boxes:
        im[y+5:y+12, x+5:x+12] = (170, 100, 50)
    assert sign_score(im, boxes) == 0
    assert sign_score(im, boxes[:1]) == .81
    assert sign_score(im, boxes+[[500, 170, 545, 220, .93]]) == .93
    im[15:18, 240:263] = (0, 0, 200)
    assert sign_score(im, boxes) == .81


def tunnel(case):
    zone = SchoolZoneState(True)
    start = 10**9
    zone.pose((0, 0), start)
    if case != 'no_sign':
        zone.sign(True, start)
    if case == 'confirmed':
        zone.color('RED', start)
    for i in range(1, 116):
        stamp = start+i*100_000_000
        x = i*.9 if case != 'stationary' else 0
        if case == 'relocated' and i >= 50:
            x += 120
        if case != 'pose_loss' or i < 80:
            zone.pose((x, 0), stamp)
        if i % 2 == 0 and (case != 'detector_loss' or i < 80):
            zone.sign_clear(0 if case == 'sign_present' else stamp)
        if case == 'repeat_sign' and i == 86:
            zone.sign(True, stamp)
        dark = i < 85 and case != 'no_dark'
        zone.dark_frame(stamp if dark else 0)
        if case == 'camera_loss' and i >= 98:
            continue
        label = 'UNKNOWN' if dark or case == 'unknown' or i == 85 else 'GRAY'
        if case == 'exposure_jump' and i == 102:
            label = 'UNKNOWN'
        if case == 'red' and i >= 90:
            label = 'RED'
        zone.color(label, stamp)
        if i <= 85 and case == 'confirmed':
            assert zone.state == zone.RED_CONFIRMED
        if case == 'recovery' and i < 106:
            assert zone.state == zone.WAITING_FOR_RED
    return zone


@pytest.mark.parametrize('case', ['stationary', 'pose_loss', 'relocated', 'no_dark', 'sign_present',
                                  'repeat_sign', 'camera_loss', 'detector_loss', 'unknown', 'exposure_jump'])
def test_incomplete_exit_evidence_keeps_limit(case):
    zone = tunnel(case)
    assert zone.state == zone.WAITING_FOR_RED


@pytest.mark.parametrize('case', ['recovery', 'confirmed'])
def test_exit_and_red_reentry(case):
    zone = tunnel(case)
    assert zone.state == zone.EXIT_CONFIRMED
    zone.color('RED', 13*10**9)
    assert zone.state == zone.RED_CONFIRMED


def test_tunnel_without_sign():
    zone = tunnel('no_sign')
    assert zone.state == zone.NORMAL


def test_red_overrides_unconfirmed_recovery():
    zone = tunnel('red')
    assert zone.state == zone.RED_CONFIRMED
