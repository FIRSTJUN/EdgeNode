import json

from shapely.geometry import Polygon

from edgenode_planning.sensor_readiness import footprint_digest
from edgenode_static_avoidance.dynamic_static_selection import (
    ExactStaticTargetSelector,
)


def box(x0, x1, y0, y1):
    return [
        [x0, y0], [(x0 + x1) / 2, y0], [x1, y0],
        [x1, (y0 + y1) / 2], [x1, y1],
        [(x0 + x1) / 2, y1], [x0, y1],
        [x0, (y0 + y1) / 2],
    ]


def source_frame(source_ns=1_000_000_000):
    points = box(20.0, 22.0, -1.0, 1.0) + box(30.0, 32.0, -1.0, 1.0)
    digest = footprint_digest('map', source_ns, points)
    frame = {
        'schema_version': 1,
        'frame_id': 'map',
        'status': {
            'state': 'READY_OBSTACLES',
            'source_stamp_ns': source_ns,
            'obstacle_digest': digest,
        },
        'points': points,
        'objects': [
            {'center_xy': [21.0, 0.0], 'footprint_indices': [0]},
            {'center_xy': [31.0, 0.0], 'footprint_indices': [1]},
        ],
    }
    return json.dumps(frame, separators=(',', ':')), digest


def tracking(source_ns, digest, first_motion='STATIC'):
    def row(identifier, motion, index):
        return {
            'id': identifier,
            'motion': motion,
            'usable': True,
            'missed': False,
            'velocity_valid': motion != 'UNKNOWN',
            'observed_ns': source_ns,
            'state_source_ns': source_ns,
            'source_object_keys': [[index]],
        }
    return json.dumps({
        'schema_version': 1,
        'mode': 'C_LIDAR_TRACKING_ONLY',
        'ready': True,
        'reason': '',
        'source_stamp_ns': source_ns,
        'source_obstacle_digest': digest,
        'tracks': [row(1, first_motion, 0), row(2, 'MOVING', 1)],
    }, separators=(',', ':'))


def high_body_frame(source_ns=1_000_000_000):
    points = box(50.0, 50.1, -1.0, 1.0)
    digest = footprint_digest('map', source_ns, points)
    return json.dumps({
        'schema_version': 1,
        'frame_id': 'map',
        'source_stamp_ns': source_ns,
        'observation_digest': digest,
        'points': points,
        'objects': [
            {'center_xy': [50.05, 0.0], 'footprint_indices': [0]},
        ],
    }, separators=(',', ':')), digest


def test_exact_source_membership_selects_only_static_raw_piece_across_arrival_order():
    selector = ExactStaticTargetSelector(600_000_000, 200_000_000)
    frame, digest = source_frame()
    assert selector.receive_tracking(
        tracking(1_000_000_000, digest),
        1_100_000_000, 2_000_000_000)
    assert selector.receive_frame(frame, 1_100_000_000, 2_010_000_000)
    targets = selector.static_targets(
        1_150_000_000, 2_020_000_000, 1_000_000_000, digest)
    assert len(targets) == 1
    assert targets[0].identifier == 1
    assert targets[0].memberships == ((0,),)
    assert targets[0].observed_shapes[0].bounds == (20.0, -1.0, 22.0, 1.0)
    assert targets[0].occupancy_shapes == targets[0].observed_shapes
    assert selector.last_source_stamp_ns == 1_000_000_000


def test_moving_unknown_or_wrong_frame_membership_never_becomes_static_target():
    frame, digest = source_frame()
    selector = ExactStaticTargetSelector(600_000_000, 200_000_000)
    assert selector.receive_frame(frame, 1_100_000_000, 2_000_000_000)
    assert selector.receive_tracking(
        tracking(1_000_000_000, digest, first_motion='UNKNOWN'),
        1_100_000_000, 2_010_000_000)
    assert selector.static_targets(
        1_150_000_000, 2_020_000_000, 1_000_000_000, digest) == ()

    invalid = json.loads(tracking(1_000_000_000, digest))
    invalid['tracks'][0]['source_object_keys'] = [[2]]
    assert selector.receive_tracking(
        json.dumps(invalid), 1_100_000_000, 2_030_000_000)
    assert selector.static_targets(
        1_150_000_000, 2_040_000_000, 1_000_000_000, digest) == ()
    assert selector.last_reason == 'TRACK_MEMBERSHIP_NOT_IN_SOURCE_FRAME'


def test_exact_pair_respects_rear_sync_runtime_and_current_identity_contracts():
    frame, digest = source_frame()
    selector = ExactStaticTargetSelector(600_000_000, 200_000_000)
    assert selector.receive_frame(frame, 1_100_000_000, 2_000_000_000)
    assert selector.receive_tracking(
        tracking(1_000_000_000, digest),
        1_100_000_000, 2_010_000_000)

    # An exact C/raw pair may trail the latest LiDAR frame by at most 0.2 s.
    assert len(selector.static_targets(
        1_150_000_000, 2_020_000_000,
        1_200_000_000, 'newer-frame-digest')) == 1
    assert selector.static_targets(
        1_150_000_000, 2_030_000_000,
        1_200_000_001, 'newer-frame-digest') == ()

    # At the same source stamp the current raw digest must be identical, and
    # no pair survives the existing 0.6 s runtime freshness contract.
    assert selector.static_targets(
        1_150_000_000, 2_040_000_000,
        1_000_000_000, 'wrong-current-digest') == ()
    assert selector.static_targets(
        1_600_000_001, 2_050_000_000,
        1_000_000_000, digest) == ()


def test_static_high_body_track_selects_only_exact_measured_surface():
    selector = ExactStaticTargetSelector(600_000_000, 200_000_000)
    frame, digest = source_frame()
    high_frame, high_digest = high_body_frame()
    result = json.loads(tracking(1_000_000_000, digest))
    result['source_high_body_digest'] = high_digest
    result['tracks'] = [{
        'id': 1,
        'motion': 'STATIC',
        'usable': True,
        'missed': False,
        'velocity_valid': True,
        'observed_ns': 1_000_000_000,
        'state_source_ns': 1_000_000_000,
        'source_object_keys': [],
        'source_high_body_keys': [[0]],
    }]
    assert selector.receive_frame(frame, 1_100_000_000, 2_000_000_000)
    conservative = Polygon(box(50.0, 62.1, -1.0, 1.0))
    assert selector.receive_high_body(
        high_frame, 1_100_000_000, 2_005_000_000,
        (conservative,))
    assert selector.receive_tracking(
        json.dumps(result), 1_100_000_000, 2_010_000_000)
    targets = selector.static_targets(
        1_150_000_000, 2_020_000_000, 1_000_000_000, digest)
    assert len(targets) == 1
    assert targets[0].identifier == 1
    assert targets[0].high_body_memberships == ((0,),)
    assert targets[0].observed_shapes[0].bounds == (50.0, -1.0, 50.1, 1.0)
    assert targets[0].occupancy_shapes[0].bounds == (50.0, -1.0, 62.1, 1.0)

    # A newer conservative observation for the same exact object replaces
    # pose/OBB jitter instead of accumulating a cross-frame convex hull.  The
    # retained planner profile, not selector geometry, owns monotonic return.
    revised = Polygon(box(50.0, 61.5, -0.8, 0.8))
    assert selector.receive_high_body(
        high_frame, 1_100_000_000, 2_015_000_000,
        (revised,))
    targets = selector.static_targets(
        1_150_000_000, 2_020_000_000, 1_000_000_000, digest)
    assert targets[0].occupancy_shapes[0].bounds == (
        50.0, -0.8, 61.5, 0.8)

    # A later exact raw-only frame for the same C object retains the prior
    # conservative extent instead of shrinking to the newest visible piece.
    result.pop('source_high_body_digest')
    result['tracks'][0]['source_object_keys'] = [[0]]
    result['tracks'][0]['source_high_body_keys'] = []
    assert selector.receive_tracking(
        json.dumps(result), 1_150_000_000, 2_025_000_000)
    targets = selector.static_targets(
        1_150_000_000, 2_026_000_000, 1_000_000_000, digest)
    assert len(targets) == 1
    bounds = [shape.bounds for shape in targets[0].occupancy_shapes]
    assert bounds == [
        (20.0, -1.0, 22.0, 1.0),
        (50.0, -0.8, 61.5, 0.8),
    ]

    # A current MOVING classification invalidates the remembered STATIC
    # occupancy. A subsequent STATIC frame starts from its exact raw shape.
    result['tracks'][0]['motion'] = 'MOVING'
    assert selector.receive_tracking(
        json.dumps(result), 1_150_000_000, 2_030_000_000)
    assert selector.static_targets(
        1_150_000_000, 2_040_000_000, 1_000_000_000, digest) == ()
    result['tracks'][0]['motion'] = 'STATIC'
    assert selector.receive_tracking(
        json.dumps(result), 1_150_000_000, 2_050_000_000)
    targets = selector.static_targets(
        1_150_000_000, 2_060_000_000, 1_000_000_000, digest)
    assert len(targets) == 1
    assert targets[0].occupancy_shapes[0].bounds == (20.0, -1.0, 22.0, 1.0)
