import json
from types import SimpleNamespace

from shapely.geometry import box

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


def footprint_frame(stamp, bounds):
    x0, y0, x1, y1 = bounds
    points = [
        [x0, y0], [(x0+x1)/2, y0], [x1, y0], [x1, (y0+y1)/2],
        [x1, y1], [(x0+x1)/2, y1], [x0, y1], [x0, (y0+y1)/2]]
    return {
        'schema_version': 1, 'frame_id': 'map',
        'status': {'state': 'READY_OBSTACLES',
                   'source_stamp_ns': stamp},
        'points': points,
        'objects': [{
            'center_xy': [(x0+x1)/2, (y0+y1)/2],
            'footprint_indices': [0], 'point_count': 8}]}


def test_vehicle_beside_path_does_not_block_but_corridor_conflict_does():
    area = SimpleNamespace(geometry=box(-6., 19., 6., 26.), key='crosswalk',
                           identifiers=('crosswalk',), link_id='test_link')
    stamp = 10_000_000_000
    path = [(0., 0.), (0., 40.)]
    for bounds, expected_active in (
        ((2.55, 20., 4.23, 23.78), False),  # Measured K7 dimensions off path.
        ((-.84, 20., .84, 23.78), True),   # Same vehicle in the corridor.
        ((3., 20., 3.4, 20.4), True),      # Small object on the markings.
        ((3., 20., 3.6, 23.78), True),     # Partial vehicle or unknown object.
    ):
        gate = CrosswalkLidarGate([area])
        result = gate.update(footprint_frame(stamp, bounds), path, (0., 0.),
                             20., stamp, pose_received_ns=stamp,
                             speed_received_ns=stamp)
        assert result['active'] is expected_active, result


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


def test_pedestrian_free_crosswalk_does_not_stop():
    areas, _ = load_crosswalk_areas(MGEO, HDMAP)
    gate = CrosswalkLidarGate(areas)
    stamp = 20_000_000_000
    result = gate.update(
        frame(stamp), [(143., 1360.), (143., 1450.)],
        (143., 1360.), 40., stamp,
        pose_received_ns=stamp, speed_received_ns=stamp)
    assert result['state'] == 'CLEAR'
    assert result['active'] is False
    assert result['cap_kmh'] is None


def test_recorded_endpoint_pedestrian_brakes_before_normal_emergency():
    areas, _ = load_crosswalk_areas(MGEO, HDMAP)
    target = next(area for area in areas
                  if 'B319BS010056' in area.identifiers)
    gate = CrosswalkLidarGate(areas)
    # A219BS010411 is the actual route lane through this crossing. The
    # recorded footprint is inside the official entry buffer and vehicle
    # corridor, but does not intersect the painted B3 polygons themselves.
    path = [(140.59, 1360.), (140.62, 1450.)]
    ego = (140.59, 1360.)
    stamp = 30_000_000_000
    recorded_bounds = (
        138.89232697328808, 1414.341925063263,
        139.3998201910121, 1414.816357250727)
    result = gate.update(
        footprint_frame(stamp, recorded_bounds), path, ego,
        40.89418000487408, stamp,
        pose_received_ns=stamp, speed_received_ns=stamp)
    assert result['active'] is True
    assert result['state'] in ('APPROACH', 'DECELERATING')
    assert result['entry_conflict_count'] == 1
    assert result['prediction_horizon_sec'] > 7.
    assert target.geometry.distance(box(*recorded_bounds)) > 0.
    assert 0. < result['cap_kmh'] < 40.89418000487408

    # At the issued ceiling, the unchanged NORMAL_BRAKING_DISTANCE envelope
    # (0.3 s reaction, 4 m/s^2) remains shorter than crosswalk distance.
    cap_mps = result['cap_kmh'] / 3.6
    normal_required = cap_mps * .3 + cap_mps * cap_mps / 8.
    assert normal_required < result['crosswalk_distance_m']
    # Actual failure evidence: the unchanged emergency gate correctly blocked
    # once only 13.36 m remained at 40.89 km/h. The crosswalk cap above is
    # issued at full lookahead, before that envelope is crossed.
    actual_failure_speed = 40.89418000487408 / 3.6
    actual_failure_required = (
        actual_failure_speed * .3 + actual_failure_speed ** 2 / 8.)
    assert 13.360369585960118 < actual_failure_required


def test_stopped_gate_keeps_accepting_lidar_and_releases_without_plan():
    """Regression for the observed 62.69 s frozen source timestamp."""
    areas, _ = load_crosswalk_areas(MGEO, HDMAP)
    gate = CrosswalkLidarGate(areas)
    path = [(143., 1360.), (143., 1450.)]
    ego = (143., 1410.)
    stamp = 40_000_000_000
    risk = gate.update(
        frame(stamp, (143., 1416.)), path, ego, 0., stamp,
        pose_received_ns=stamp, speed_received_ns=stamp)
    assert risk['state'] == 'HOLD'
    assert risk['cap_kmh'] == 0.

    # A stop/common-stop selected plan can temporarily have no usable path.
    # Every unique LiDAR source frame must still be accepted for 63 seconds,
    # and the retained stop geometry must support safe clear confirmation.
    result = risk
    for index in range(1, 631):
        now = stamp + index * 100_000_000
        result = gate.update(
            frame(now), (), ego, 0., now,
            pose_received_ns=now, speed_received_ns=now)
    assert gate.last_source_ns == stamp + 63_000_000_000
    assert result['source_stamp_ns'] == gate.last_source_ns
    assert result['state'] == 'CLEAR'
    assert result['active'] is False
    assert result['cap_kmh'] is None

    # Re-entry while the selected path is still refreshing is detected from
    # the retained crossing geometry and returns to HOLD.
    now = gate.last_source_ns + 100_000_000
    repeated = gate.update(
        frame(now, (143., 1416.)), (), ego, 0., now,
        pose_received_ns=now, speed_received_ns=now)
    assert repeated['state'] == 'HOLD'
    assert repeated['active'] is True
    assert repeated['cap_kmh'] == 0.


def test_stopped_pedestrian_and_sensor_loss_remain_fail_safe_then_recover():
    areas, _ = load_crosswalk_areas(MGEO, HDMAP)
    gate = CrosswalkLidarGate(areas)
    path = [(143., 1360.), (143., 1450.)]
    ego = (143., 1410.)
    stamp = 120_000_000_000
    for index in range(8):
        now = stamp + index * 100_000_000
        result = gate.update(
            frame(now, (143., 1416.)), path, ego, 0., now,
            pose_received_ns=now, speed_received_ns=now)
        assert result['state'] == 'HOLD'
        assert result['cap_kmh'] == 0.

    disconnected = gate.stale(now + 700_000_000)
    assert disconnected['state'] == 'HOLD'
    assert disconnected['reason'] == 'LIDAR_SOURCE_STALE'
    assert disconnected['cap_kmh'] == 0.

    # Recovery alone does not release.  Five unique frames and one full second
    # of current source-time clearance are both required.
    for index in range(1, 12):
        recovered_ns = now + 700_000_000 + index * 100_000_000
        recovered = gate.update(
            frame(recovered_ns), path, ego, 0., recovered_ns,
            pose_received_ns=recovered_ns,
            speed_received_ns=recovered_ns)
        if index < 11:
            assert recovered['active'] is True
            assert recovered['cap_kmh'] == 0.
    assert recovered['state'] == 'CLEAR'
    assert recovered['active'] is False
    assert recovered['cap_kmh'] is None
