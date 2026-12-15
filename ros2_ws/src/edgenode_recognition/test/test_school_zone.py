import numpy as np

from edgenode_recognition.school_zone_manager import SchoolZoneState
from edgenode_recognition.school_zone_road_node import classify_road


GRAY = (110, 110, 110)
RED = (35, 50, 180)


def test_road_roi_excludes_single_side_red_lane():
    frame = np.full((480, 640, 3), GRAY, dtype=np.uint8)
    assert classify_road(frame)[0] == 'GRAY'
    frame[:, :300] = RED
    state, ratio, _, _ = classify_road(frame)
    assert ratio > .25 and state == 'UNKNOWN'
    frame[:] = RED
    assert classify_road(frame)[0] == 'RED'


def test_entry_requires_sign_and_exit_requires_red_gray_and_confirmation():
    zone = SchoolZoneState()
    zone.color('RED', 1)
    zone.color('GRAY', 2)
    assert zone.state == zone.NORMAL
    assert not zone.confirm_exit(2)
    zone.sign(True)
    zone.color('GRAY', 3)
    assert zone.state == zone.WAITING_FOR_RED
    assert not zone.confirm_exit(3)
    zone.color('RED', 4)
    assert zone.state == zone.RED_CONFIRMED
    zone.color('UNKNOWN', 5)
    assert zone.state == zone.RED_CONFIRMED
    for i in range(5):
        zone.color('GRAY', 1_000_000_000 + i * 400_000_000)
    assert zone.state == zone.EXIT_CANDIDATE
    assert not zone.confirm_exit(3_310_000_000)
    zone.color('GRAY', 3_310_000_000)
    assert not zone.confirm_exit(3_310_000_000)
    for i in range(1, 5):
        zone.color('GRAY', 3_310_000_000 + i * 400_000_000)
    assert zone.confirm_exit(4_910_000_000)
    assert zone.state == zone.EXIT_CONFIRMED
    zone.sign(True)
    assert zone.state == zone.WAITING_FOR_RED


def test_morai_pavement_exit_and_reentry():
    zone = SchoolZoneState(pavement_exit=True)
    zone.color('RED', 1)
    assert zone.state == zone.NORMAL
    zone.sign(True)
    zone.color('RED', 2)
    for i in range(4):
        zone.color('GRAY', 100_000_000+i*150_000_000)
        assert zone.state == zone.RED_CONFIRMED
    zone.color('UNKNOWN', 600_000_000)
    zone.color('GRAY', 700_000_000)
    zone.color('GRAY', 2_000_000_000)
    assert zone.state == zone.RED_CONFIRMED
    for i in range(1, 5):
        zone.color('GRAY', 2_000_000_000+i*150_000_000)
    assert zone.state == zone.EXIT_CONFIRMED
    zone.color('RED', 3_000_000_000)
    assert zone.state == zone.RED_CONFIRMED


def test_shadow_stripes_and_lane_paint_do_not_prove_pavement_exit():
    from edgenode_recognition.school_zone_road_node import plain_pavement

    frame = np.full((480, 640, 3), GRAY, dtype=np.uint8)
    rect = classify_road(frame)[3]
    assert plain_pavement(frame, rect)
    for color in (30, 240):
        frame[:] = GRAY
        frame[230:245] = color
        assert not plain_pavement(frame, rect)
    frame[:] = GRAY
    frame[220:288, 192:300] = 255
    assert not plain_pavement(frame, rect)


def test_near_lane_exit_ignores_hood_and_arrow_but_not_crosswalk():
    from edgenode_recognition.school_zone_road_node import pavement_observation

    frame = np.full((480, 640, 3), GRAY, dtype=np.uint8)
    frame[280:] = 230
    frame[220:280, 300:340] = 235
    frame[220:280, 192:220] = RED
    frame[200:230] = RED
    assert pavement_observation(frame)[0] == 'GRAY'
    frame[250:260] = 235
    assert pavement_observation(frame)[0] == 'UNKNOWN'
    frame[220:280] = RED
    assert pavement_observation(frame)[0] == 'RED'
