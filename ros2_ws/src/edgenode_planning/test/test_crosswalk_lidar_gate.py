import json

from edgenode_planning.crosswalk_lidar_gate import CrosswalkLidarGate
from edgenode_planning.hdmap_surface_marks import load_crosswalk_areas


MGEO = '/workspace/local_data/kcity_mgeo'
HDMAP = '/workspace/local_data/kcity_hdmap'


def frame(stamp, center=None):
    points, objects = [], []
    if center is not None:
        x, y = center
        points = [
            [x-.15, y-.15], [x, y-.15], [x+.15, y-.15],
            [x+.15, y], [x+.15, y+.15], [x, y+.15],
            [x-.15, y+.15], [x-.15, y]]
        objects = [{
            'center_xy': [x, y], 'footprint_indices': [0],
            'point_count': 8}]
    return {
        'schema_version': 1, 'frame_id': 'map',
        'status': {'state': 'READY_OBSTACLES' if objects else 'READY_EMPTY',
                   'source_stamp_ns': stamp},
        'points': points, 'objects': objects}


def test_official_crosswalk_geometry_and_camera_free_hold_release_reentry():
    areas, hashes = load_crosswalk_areas(MGEO, HDMAP)
    target = next(area for area in areas
                  if 'B319BS010056' in area.identifiers)
    assert set(target.identifiers) == {
        'B319BS010056', 'B319BS010057'}
    assert target.link_id == 'A219BS010412'
    assert all(len(value) == 64 for value in hashes.values())

    gate = CrosswalkLidarGate(areas)
    path = [(143., 1360.), (143., 1450.)]
    ego = (143., 1360.)
    stamp = 10_000_000_000
    risk = gate.update(
        frame(stamp, (143., 1416.)), path, ego, 40., stamp,
        pose_received_ns=stamp, speed_received_ns=stamp)
    assert risk['state'] == 'DECELERATING'
    assert 0. < risk['cap_kmh'] < 40.
    assert risk['risk_object_count'] == 1
    assert risk['crosswalk_ids'] == [
        'B319BS010056', 'B319BS010057']

    # A short disappearance is retained by source-time tracking and then by
    # the unique-frame/time clear confirmation.  It cannot release the cap.
    for index in range(1, 16):
        now = stamp + index * 100_000_000
        clearing = gate.update(
            frame(now), path, ego, 0., now,
            pose_received_ns=now, speed_received_ns=now)
        assert clearing['active'] is True
        assert clearing['cap_kmh'] == 0.
    now = stamp + 1_700_000_000
    clear = gate.update(
        frame(now), path, ego, 0., now,
        pose_received_ns=now, speed_received_ns=now)
    assert clear['state'] == 'CLEAR'
    assert clear['active'] is False
    assert clear['cap_kmh'] is None

    now += 100_000_000
    repeated = gate.update(
        frame(now, (143., 1416.)), path, ego, 5., now,
        pose_received_ns=now, speed_received_ns=now)
    assert repeated['active'] is True
    assert repeated['state'] in ('APPROACH', 'DECELERATING', 'HOLD')
    assert repeated['cap_kmh'] is not None


def test_invalid_or_stale_input_is_never_clearance():
    areas, _ = load_crosswalk_areas(MGEO, HDMAP)
    gate = CrosswalkLidarGate(areas)
    result = gate.update({}, (), (), float('nan'), 2_000_000_000,
                         pose_received_ns=-1, speed_received_ns=-1)
    assert result['state'] == 'HOLD'
    assert result['active'] is True
    assert result['cap_kmh'] == 0.
