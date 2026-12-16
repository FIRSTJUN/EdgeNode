import cv2
import numpy as np
import pytest

from edgenode_recognition.signal_lamps import HORIZONTAL_RYLG, SLOTS, inspect_lamps


BOX = dict(x=60, y=40, w=64, h=18)
PALETTE = ((0, 0, 255), (0, 255, 255), (0, 255, 0), (0, 255, 0))


def image(lamps):
    frame = np.full((80, 120, 3), 19, dtype=np.uint8)
    for index in lamps:
        cv2.circle(frame, (36 + index * 16, 40), 5, PALETTE[index], -1)
    return frame


@pytest.mark.parametrize('lamps', [(0,), (1,), (3,), (2,), (0, 2), (2, 3)])
def test_observes_each_lamp_independently(lamps):
    result = inspect_lamps(image(lamps), BOX, HORIZONTAL_RYLG)
    assert result['valid']
    assert [index for index, key in enumerate(SLOTS) if result['lamps'][key]] == list(lamps)


def test_quality_and_layout_are_fail_closed():
    frame = image((2, 3))
    assert not inspect_lamps(frame, dict(BOX, w=20), HORIZONTAL_RYLG)['valid']
    assert not inspect_lamps(frame, BOX, '')['valid']
    assert not inspect_lamps(cv2.GaussianBlur(frame, (19, 19), 5), BOX, HORIZONTAL_RYLG)['valid']
    assert not inspect_lamps(cv2.convertScaleAbs(frame, alpha=.25), BOX, HORIZONTAL_RYLG)['valid']
    assert not inspect_lamps(image(()), BOX, HORIZONTAL_RYLG)['valid']
    dimmed = inspect_lamps(cv2.convertScaleAbs(frame, alpha=.75), BOX, HORIZONTAL_RYLG)
    assert dimmed['valid'] and dimmed['lamps']['green'] and dimmed['lamps']['left_arrow']


@pytest.mark.parametrize('lamp', [0, 1, 3])
def test_fully_visible_overhead_box_preserves_round_lamp_color(lamp):
    frame = np.full((160, 120, 3), 19, dtype=np.uint8)
    cv2.rectangle(frame, (28, 5), (91, 35), (90, 90, 90), 2)
    cv2.circle(frame, (36 + lamp * 16, 20), 6, PALETTE[lamp], -1)
    close = dict(x=60, y=20, w=64, h=32)
    result = inspect_lamps(frame, close, HORIZONTAL_RYLG)
    assert result['valid'] and result['lamps'][SLOTS[lamp]]
    assert not inspect_lamps(frame, dict(close, y=10), HORIZONTAL_RYLG)['valid']
    assert not inspect_lamps(image((lamp,)), dict(close, y=40), HORIZONTAL_RYLG)['valid']


@pytest.mark.parametrize('left_edge, isolated', [(65, True), (72, False)])
def test_weak_arrow_component_is_independent_of_neighboring_slot(left_edge, isolated):
    frame = np.full((160, 120, 3), 19, dtype=np.uint8)
    cv2.rectangle(frame, (28, 5), (91, 35), (90, 90, 90), 2)
    cv2.circle(frame, (84, 20), 6, PALETTE[3], -1)
    cv2.rectangle(frame, (left_edge, 18), (left_edge + 5, 20), PALETTE[3], -1)
    result = inspect_lamps(frame, dict(x=60, y=20, w=64, h=32), HORIZONTAL_RYLG)
    assert result['reason'] == 'WEAK_LAMP'
    assert result['weak_slots'] == ['left_arrow']
    assert result['isolated_arrow'] is isolated


def test_native_inspection_before_camera_coordinate_conversion():
    from edgenode_recognition.traffic_light_detector import inspect_frame

    frame = np.full((960, 1280, 3), 19, dtype=np.uint8)
    frame[:80, :120] = image((3,))
    row = dict(BOX)
    small = inspect_frame(frame, [row], HORIZONTAL_RYLG, native=True)
    assert small.shape == (480, 640, 3)
    assert row['lamp_evidence']['valid'] and row['lamp_evidence']['lamps']['green']
    assert [row[k] for k in ('x', 'y', 'w', 'h')] == [30., 20., 32., 9.]
    assert inspect_lamps(small, row, HORIZONTAL_RYLG)['reason'] == 'INSUFFICIENT_RESOLUTION_OR_ASPECT'


@pytest.mark.parametrize('case', ['round', 'arrow', 'both', 'red', 'yellow', 'speck',
                                  'wrong_label', 'low_contrast', 'layout', 'clipped'])
def test_native_small_head_requires_isolated_round_green(case):
    from edgenode_recognition.traffic_light_detector import inspect_frame

    frame = np.full((960, 1280, 3), 20, dtype=np.uint8)
    row = dict(label='green', x=100, y=50, w=18, h=6)
    frame[49:52, 105:108] = (0, 220, 0)
    if case in ('arrow', 'both'):
        frame[49:52, 101:104] = (0, 220, 0)
        if case == 'arrow':
            frame[49:52, 105:108] = 20
    if case in ('red', 'yellow'):
        frame[49:52, 92:95] = (0, 0 if case == 'red' else 220, 220)
    if case == 'speck':
        frame[49:51, 105:108] = 20
    if case == 'low_contrast':
        frame[:] = np.maximum(frame, 124)
    if case == 'wrong_label':
        row['label'] = 'left_green'
    if case == 'clipped':
        row['x'] = 6
    inspect_frame(frame, [row], 'unknown' if case == 'layout' else HORIZONTAL_RYLG, native=True)
    evidence = row['lamp_evidence']
    assert not evidence['valid']
    assert ('native_round_green' in evidence) == (case == 'round')
