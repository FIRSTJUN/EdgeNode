import json

from edgenode_construction.construction_state import ConstructionState


def detection(stamp, rows, frame='Camera-4'):
    return json.dumps({
        'frame_id': frame,
        'timestamp_sec': stamp // 1_000_000_000,
        'timestamp_nanosec': stamp % 1_000_000_000,
        'image_width': 640,
        'image_height': 480,
        'detections': rows,
    })


def row(name, confidence=0.9, box=None):
    classes = {'sign_30': 0, 'sign_50': 1, 'traffic_cone': 2}
    return {
        'class_id': classes[name],
        'class_name': name,
        'confidence': confidence,
        'bbox_xyxy_px': box or [250.0, 100.0, 310.0, 220.0],
    }


def send(state, stamp, rows):
    assert state.observe(detection(stamp, rows), stamp)


def test_position_alone_and_one_transient_sign_do_not_activate():
    state = ConstructionState()
    state.observe_pose(202.595, 1344.610)
    assert not state.active
    send(state, 1_000_000_000, [row('sign_30')])
    assert not state.active


def test_two_sign_frames_then_one_visible_cone_activate_without_all_five():
    state = ConstructionState()
    state.observe_pose(220.0, 1370.0)
    send(state, 1_000_000_000, [row('sign_30')])
    send(state, 1_200_000_000, [row('sign_30')])
    assert state.state == 'APPROACH'
    assert state.cap_kmh == 30.0
    send(state, 1_400_000_000, [row('traffic_cone')])
    assert state.state == 'INSIDE'
    assert state.latest_cone_count == 1


def test_duplicate_frame_does_not_advance_confirmation():
    state = ConstructionState()
    state.observe_pose(220.0, 1370.0)
    raw = detection(1_000_000_000, [row('sign_30')])
    assert state.observe(raw, 1_000_000_000)
    assert not state.observe(raw, 1_000_000_001)
    assert not state.active


def test_missing_camera_does_not_release_an_active_cap():
    state = ConstructionState()
    state.observe_pose(220.0, 1370.0)
    send(state, 1_000_000_000, [row('sign_30')])
    send(state, 1_200_000_000, [row('sign_30')])
    send(state, 1_400_000_000, [row('traffic_cone')])
    state.observe_pose(202.595, 1344.610, 20_000_000_000)
    state.observe_pose(270.0, 1344.610, 30_000_000_000)
    assert state.active
    assert state.cap_kmh == 30.0


def test_fresh_clear_frames_and_passed_geometry_release_after_inside():
    state = ConstructionState()
    state.observe_pose(220.0, 1370.0)
    send(state, 1_000_000_000, [row('sign_30')])
    send(state, 1_200_000_000, [row('sign_30')])
    send(state, 1_400_000_000, [row('traffic_cone')])
    state.observe_pose(202.595, 1344.610, 1_500_000_000)
    state.observe_pose(270.0, 1344.610, 1_600_000_000)
    for index in range(5):
        stamp = 1_700_000_000 + index * 100_000_000
        send(state, stamp, [])
    assert state.state == 'CLEAR'
    assert state.cap_kmh is None


def test_conflicting_sign_classes_cannot_confirm_entry():
    state = ConstructionState()
    state.observe_pose(220.0, 1370.0)
    rows = [row('sign_30'), row('sign_50')]
    send(state, 1_000_000_000, rows)
    send(state, 1_200_000_000, rows)
    assert not state.active
    assert state.reason == 'SIGN_CLASS_CONFLICT'
