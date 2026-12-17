import math
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace

import numpy as np
from shapely.geometry import Polygon

from edgenode_planning.lane_geometry import PolylineIndex
from edgenode_perception.pose_history import PoseHistory
from edgenode_static_avoidance.high_body_obstacles import HighBodyObstacleDetector
from edgenode_static_avoidance.dynamic_static_selection import StaticTarget
from edgenode_static_avoidance.node import (
    ActivePlan, PreparedPlan, StaticAvoidanceNode,
    _initialize_candidate_worker, newest_motion_pair)
from edgenode_static_avoidance.path_shifter import ShiftProfile, quintic_blend
from edgenode_static_avoidance.planner import (
    StaticAvoidancePathGenerator, StaticAvoidancePlan)
from edgenode_static_avoidance.reference_path import (
    ReferenceLanePair, live_route_links, multi_hop_adjacent, reference_slice,
    resolve_route_index)


def test_observed_approach_reaches_twenty_only_near_shift_entry():
    generator = StaticAvoidancePathGenerator()
    pair = StraightLanePair()
    obstacle = box(100., 105., -1., 1.)
    station = generator.path_conflict_station(pair, 0., [obstacle])
    assert station == 100.
    far = generator.observed_approach_speed(pair, 0., station, 60., 60.)
    middle = generator.observed_approach_speed(pair, 30., station, 60., 60.)
    near = generator.observed_approach_speed(pair, 73., station, 20., 60.)
    assert 20. < middle < far <= 60.
    assert near == 20.


def test_prepared_entry_revalidates_next_candidate_when_primary_is_rejected():
    node = object.__new__(StaticAvoidanceNode)
    pair = StraightLanePair()
    primary, backup = object(), object()
    node.prepared = PreparedPlan(primary, pair, None, None, (
        PreparedPlan(backup, pair, None, None),))
    node._prepared_target = lambda prepared, targets: None
    node._dynamic_selector = None
    node._prepared_entry_compatible = lambda plan, station, pose: True
    node._prepared_speed_compatible = lambda plan, speed: speed <= 21.
    node.road = road()
    node.network = SimpleNamespace(boundaries=SimpleNamespace(swept_reason=lambda _: ''))
    revalidated = []

    def revalidate(plan, *_args, **_kwargs):
        revalidated.append(plan)
        return plan if plan is backup else None

    node.generator = SimpleNamespace(
        revalidate_retained=revalidate,
        remaining_path_clear=lambda plan, *_: plan is backup,
        target_speed=lambda *_: 20.0)
    node.generation = 0
    node.nominal_speed_kmh = 60.0
    node.motion_speed_kmh = 44.0
    published = []
    node._publish_approach = lambda: published.append('approach')
    node._publish_active = lambda plan, station, speed: published.append((plan, speed))

    pose = (0.0, 0.0, 0.0)
    assert node._admit_prepared(pose, (), ())
    assert published == ['approach']
    assert not revalidated

    published.clear()
    node.motion_speed_kmh = 20.0
    assert node._admit_prepared(pose, (), ())
    assert revalidated == [primary, backup]
    assert node.active.plan is backup
    assert published == [(node.active, 20.0)]


class StraightLanePair:
    def __init__(self, side='left', length=220.0, separation=4.0):
        self.side = side
        self.length = length
        sign = 1.0 if side == 'left' else -1.0
        self.original = [[0.0, 0.0, 0.0], [length, 0.0, 0.0]]
        self.adjacent = [[0.0, sign * separation, 0.0], [length, sign * separation, 0.0]]
        self.original_index = PolylineIndex(self.original)
        self.adjacent_index = PolylineIndex(self.adjacent)
        self.separation = sign * separation
        self.ids = (('original', 'adjacent'),)

    def at(self, station):
        if not 0.0 <= station <= self.length:
            return None
        return {
            'original': ([station, 0.0, 0.0], (1.0, 0.0)),
            'adjacent': ([station, self.separation, 0.0], (1.0, 0.0)),
            'separation': self.separation,
        }


def box(x0, x1, y0, y1):
    return Polygon([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])


def classified_target(identifier, observed, occupancy):
    return StaticTarget(
        identifier, (observed,), (occupancy,), 1_000_000_000,
        'a' * 64, None, ((0,),), ())


def road():
    return box(-10.0, 230.0, -6.0, 6.0)


def body_face(include_low=True, x=50.0):
    high = [[x, y, 0.8] for y in (-0.8, -0.4, 0.0, 0.4, 0.8)]
    low = [[x, y, -0.8] for y in (-0.8, -0.4, 0.0, 0.4, 0.8)]
    return np.asarray(high + (low if include_low else []), dtype=float)


def test_high_body_detector_requires_vertical_body_evidence_and_extends_occlusion():
    detector = HighBodyObstacleDetector()
    assert detector.detect(body_face(False, x=20.0), (0.0, 0.0, 0.0)) == ()
    detections = detector.detect_with_surfaces(
        body_face(), (0.0, 0.0, 0.0))
    assert len(detections) == 1
    assert detections[0].observed_shape.bounds[2] < 52.0
    obstacles = tuple(row.collision_shape for row in detections)
    assert len(obstacles) == 1
    assert obstacles[0].bounds[0] >= 51.0
    assert obstacles[0].bounds[2] >= 63.0
    assert obstacles[0].area > 15.0
    assert detections[0].occupancy_shape.covers(obstacles[0])


def test_distant_sparse_vehicle_face_survives_missing_lower_lidar_beams():
    detector = HighBodyObstacleDetector()
    face = np.asarray([
        [75.7, y, 1.36]
        for y in np.linspace(-1.05, 1.05, 9)
    ])
    obstacles = detector.detect(face, (0.0, 0.0, 0.0))
    assert len(obstacles) == 1
    assert obstacles[0].bounds[2] >= 88.0

    narrow_pole = np.asarray([
        [75.7, y, 1.0]
        for y in np.linspace(-0.2, 0.2, 9)
    ])
    wide_structure = np.asarray([
        [75.7, y, 1.0]
        for y in np.linspace(-2.5, 2.5, 12)
    ])
    assert detector.detect(narrow_pole, (0.0, 0.0, 0.0)) == ()
    assert detector.detect(wide_structure, (0.0, 0.0, 0.0)) == ()


def test_distant_sparse_low_passenger_face_survives_after_ground_removal():
    detector = HighBodyObstacleDetector()
    measured_k7_face = np.asarray([
        [57.36, y, -0.97]
        for y in np.linspace(-0.705, 0.705, 8)
    ])
    obstacles = detector.detect(
        measured_k7_face, (0.0, 0.0, 0.0))
    assert len(obstacles) == 1
    assert obstacles[0].bounds[2] >= 67.0

    near_face = measured_k7_face.copy()
    near_face[:, 0] = 30.0
    below_ground_band = measured_k7_face.copy()
    below_ground_band[:, 2] = -1.2
    vertically_diffuse = measured_k7_face.copy()
    vertically_diffuse[:, 2] = np.linspace(-1.0, -0.7, len(vertically_diffuse))
    radial_road_chain = np.asarray([
        [55.0 + x, 0.0, -0.9]
        for x in np.linspace(-1.5, 1.5, 9)
    ])
    assert detector.detect(near_face, (0.0, 0.0, 0.0)) == ()
    assert detector.detect(below_ground_band, (0.0, 0.0, 0.0)) == ()
    assert detector.detect(vertically_diffuse, (0.0, 0.0, 0.0)) == ()
    assert detector.detect(radial_road_chain, (0.0, 0.0, 0.0)) == ()


def test_high_body_surface_uses_observed_direction_not_sensor_axis_aabb():
    detector = HighBodyObstacleDetector()
    x = np.linspace(22.0, 50.0, 71)
    y = -2.0 - 0.2 * (x - 22.0)
    high = np.column_stack((x, y, np.full_like(x, 0.8)))
    low = np.column_stack((x, y, np.full_like(x, -0.8)))

    detections = detector.detect_with_surfaces(
        np.vstack((high, low)), (0.0, 0.0, 0.0))

    assert len(detections) == 1
    # A sensor-axis box would occupy about 157 m² between distant returns.
    # Keep every return while avoiding that invented diagonal occupancy.
    assert detections[0].observed_shape.area < 3.0
    assert detections[0].occupancy_shape.covers(
        detections[0].collision_shape)


def test_high_body_occlusion_extends_along_measured_line_of_sight():
    detector = HighBodyObstacleDetector()
    center = np.asarray((30.0, -3.0))
    tangent = np.asarray((3.0, 30.0))
    tangent /= np.linalg.norm(tangent)
    offsets = np.linspace(-1.0, 1.0, 9)
    face = center + offsets[:, None] * tangent
    high = np.column_stack((face, np.full(len(face), 0.8)))
    low = np.column_stack((face, np.full(len(face), -0.8)))

    detection, = detector.detect_with_surfaces(
        np.vstack((high, low)), (0.0, 0.0, 0.0))

    lidar_origin = np.asarray((detector.lidar_config.lidar_offset_x_m, 0.0))
    observed = np.asarray(
        detection.observed_shape.centroid.coords[0]) - lidar_origin
    collision = np.asarray(
        detection.collision_shape.centroid.coords[0]) - lidar_origin
    # A fixed sensor +X extrusion moves sideways as Ego turns during a shift.
    # The unmeasured depth must remain behind the measured face from LiDAR.
    assert abs(np.cross(observed, collision)) < 1e-6
    assert np.dot(collision - observed, observed) > 0.0


def test_motion_pairing_uses_newest_complete_source_time_pair_not_arrival_order():
    poses = PoseHistory(max_gap_sec=0.2)
    poses.add(1_000_000_000, (0.0, 0.0, 0.0))
    poses.add(1_100_000_000, (1.0, 0.0, 0.0))
    speeds = [
        (1_050_000_000, 12.0, 2_000_000_000),
        # This newer DDS sample arrived first but is not bracketed by poses yet.
        (1_120_000_000, 13.0, 2_050_000_000),
    ]

    pose, speed, stamp = newest_motion_pair(
        poses, speeds,
        ros_now_ns=1_150_000_000,
        steady_now_ns=2_100_000_000,
        timeout_ns=600_000_000,
        sync_ns=200_000_000,
        aligned_pose_stamp_ns=1_050_000_000)

    assert pose == (0.5, 0.0, 0.0)
    assert speed == 12.0
    assert stamp == 1_050_000_000


def test_pending_candidate_generation_runs_once_and_becomes_prepared():
    class Generator:
        def __init__(self):
            self.calls = 0

        def plan_candidates(self, *args, **kwargs):
            self.calls += 1
            return (SimpleNamespace(
                side='left', target_obstacle_index=0),)

    node = object.__new__(StaticAvoidanceNode)
    node._candidate_executor = ThreadPoolExecutor(max_workers=1)
    node._candidate_future = None
    node._candidate_future_context = None
    node._candidate_epoch = 0
    node._candidate_attempt_identity = None
    node.generator = Generator()
    node.motion_speed_kmh = 20.0
    node.nominal_speed_kmh = 30.0
    node.road = object()
    node.network = SimpleNamespace(boundaries=SimpleNamespace(
        swept_reason=lambda shape: ''))
    node.prepared = None
    pair = object()
    identity = ('tracker-session', 7)
    _initialize_candidate_worker(
        node.generator, node.road, node.network.boundaries)

    node._start_candidate_plan(
        {'left': pair}, 10.0, (Polygon(),), identity)
    node._start_candidate_plan(
        {'left': pair}, 10.0, (Polygon(),), identity)
    node._candidate_future.result(timeout=1.0)
    node._collect_candidate_plan()

    assert node.generator.calls == 1
    assert node.prepared.pair is pair
    assert node.prepared.target_identity == identity
    assert node.prepared.target_snapshot.geom_type == 'GeometryCollection'
    node._candidate_executor.shutdown()


def test_prepared_target_rekeys_unique_overlapping_static_promotion():
    node = object.__new__(StaticAvoidanceNode)
    node.generator = SimpleNamespace(config=SimpleNamespace(
        obstacle_margin_m=0.25))
    pending = StaticTarget(
        1, (box(10.0, 12.0, -1.0, 1.0),),
        (box(10.0, 12.0, -1.0, 1.0),), 1, 'pending', None,
        ((0,),), (), 'session')
    promoted = StaticTarget(
        2, (box(10.1, 12.1, -1.0, 1.0),),
        (box(10.1, 12.1, -1.0, 1.0),), 2, 'static', None,
        ((0,),), (), 'session')
    unrelated = StaticTarget(
        3, (box(20.0, 22.0, -1.0, 1.0),),
        (box(20.0, 22.0, -1.0, 1.0),), 2, 'static', None,
        ((1,),), (), 'session')
    prepared = SimpleNamespace(
        target_identity=pending.identity, target_snapshot=pending)

    assert node._prepared_target(prepared, (promoted, unrelated)) is promoted
    assert node._prepared_target(prepared, (unrelated,)) is None

    raw_prepared = SimpleNamespace(
        target_identity=('RAW_CONFLICT',),
        target_snapshot=box(10.0, 12.0, -1.0, 1.0))
    assert node._prepared_target(
        raw_prepared, (promoted, unrelated)) is promoted


def test_prepared_raw_path_uses_latest_occupancy_when_identity_rekeys():
    generator = StaticAvoidancePathGenerator()
    pair = StraightLanePair('left')
    target = box(95.0, 101.0, -1.0, 1.0)
    plan = generator.plan(
        {'left': pair}, 0.0, 20.0, [target], road(), 60.0)
    assert plan is not None
    unrelated = classified_target(
        9, box(150.0, 156.0, -1.0, 1.0),
        box(150.0, 156.0, -1.0, 1.0))

    def make_node(obstacles):
        node = object.__new__(StaticAvoidanceNode)
        node.generator = generator
        node.road = road()
        node.network = SimpleNamespace(boundaries=SimpleNamespace(
            swept_reason=lambda shape: ''))
        node.active = None
        node.prepared = PreparedPlan(
            plan, pair, ('RAW_CONFLICT',), target)
        node._candidate_future = None
        node._candidate_logger = None
        node._active_previous_pose = None
        node._approach_active = False
        node._normal_conflict_until_ns = 0
        node._dynamic_selected = False
        node._moving_confirmed = set()
        node._moving_evidence = SimpleNamespace(fixed_surface=set())
        node._traffic = ()
        node._dynamic_selector = None
        node._handoff_heading_tolerance_rad = math.radians(7.)
        node.motion_pose = (10.0, 0.0, 0.0)
        node.motion_speed_kmh = plan.target_speed_kmh
        node.nominal_speed_kmh = 60.0
        node.generation = 0
        node._collect_candidate_plan = lambda: None
        node._now_ns = lambda: 1
        node._set_obstacle_perception_enabled = lambda enabled: None
        node._acquisition_inputs_ready = lambda now_ns: True
        node._obstacles = lambda now_ns, targets: (
            tuple(obstacles), (unrelated,))
        node._lane_pairs = lambda: {}
        node._publish_approach = lambda: None
        node._publish_inactive = lambda reason: None
        node.published = []
        node._publish_active = lambda active, station, speed: (
            node.published.append((active, station, speed)))
        return node

    clear = make_node((target,))
    clear._plan()
    assert clear.active is not None
    assert clear.active.target_identity is None
    assert clear.published and clear.published[-1][2] > 0.0
    assert generator.remaining_path_clear(
        clear.active.plan, 10.0, (target,))

    blocked = make_node((target, box(70.0, 90.0, 2.8, 5.2)))
    blocked._plan()
    assert blocked.active is None
    assert not blocked.published

    moving = make_node((target,))
    moving._dynamic_selector = SimpleNamespace(
        classification_state=lambda *_: 'MOVING')
    moving._classified_targets = lambda _: ()
    moving.sensor = SimpleNamespace(matched=(
        {'source_stamp_ns': 1, 'obstacle_digest': 'frame'},))
    moving._approach_active = True
    moving._moving_confirmed = {1}
    moving._traffic = (dict(id=1, center_xy=[98., 0.], motion='MOVING'),)
    reasons = []
    moving._publish_handoff = reasons.append
    moving._plan()
    assert reasons == ['STATIC_CLASSIFICATION_CLEARED']
    assert moving.active is None and moving.prepared is None
    assert not moving.published

    unmatched = make_node((target,))
    unmatched._dynamic_selector = object()
    unmatched._traffic = moving._traffic
    assert not unmatched._admit_prepared(
        unmatched.motion_pose, (target,), (unrelated,))
    assert not unmatched.published

    # Fitted centre drift over a measured stationary rear face must not
    # discard a valid prepared lattice or yield the approach to D.
    parked = make_node((target,))
    parked._dynamic_selector = moving._dynamic_selector
    parked._classified_targets = lambda _: ()
    parked._traffic = moving._traffic
    parked._moving_evidence.fixed_surface = {1}
    parked._plan()
    assert parked.active is not None and parked.published


def test_prepared_entry_requires_current_path_tracking_compatibility():
    node = object.__new__(StaticAvoidanceNode)
    node._handoff_heading_tolerance_rad = 0.12
    plan = SimpleNamespace(
        profile=SimpleNamespace(entry_start_m=4.0),
        stations_m=(0.0, 10.0),
        points=((0.0, 0.0, 0.0), (10.0, 0.0, 0.0)),
    )

    assert node._prepared_entry_compatible(plan, 5.0, (5.0, 0.15, 0.0))
    assert not node._prepared_entry_compatible(plan, 5.0, (5.0, 0.151, 0.0))
    assert not node._prepared_entry_compatible(plan, 5.0, (5.0, 0.0, 0.121))


def test_pending_approach_speed_stays_before_precomputed_entry():
    generator = StaticAvoidancePathGenerator()
    plan = StaticAvoidancePlan(
        side='left', points=(), stations_m=(),
        profile=ShiftProfile(20.0, 45.0, 60.0, 85.0),
        target_obstacle_index=0, target_speed_kmh=20.0,
        minimum_clearance_m=1.0, swept_solids=(), swept_shapes=(),
    )

    far = generator.pending_approach_speed(plan, -80.0, 60.0)
    near = generator.pending_approach_speed(plan, 15.0, 60.0)
    gate = generator.pending_approach_speed(plan, 18.0, 60.0)

    assert far == 60.0
    assert 0.0 < near < 20.0
    assert gate == 0.0


def test_candidate_is_prepared_while_approach_is_still_decelerating():
    generator = StaticAvoidancePathGenerator()
    plan = generator.plan(
        {'right': StraightLanePair('right')}, 0.0, 39.7,
        [box(59.6, 64.6, -1.0, 1.0)], road(), 60.0)

    assert plan is not None
    assert plan.profile.entry_start_m < 30.0
    assert plan.target_speed_kmh == 20.0


def test_prepared_path_waits_for_avoidance_speed_before_activation():
    node = object.__new__(StaticAvoidanceNode)
    plan = StaticAvoidancePlan(
        side='right', points=(), stations_m=(),
        profile=ShiftProfile(20.0, 45.0, 60.0, 85.0),
        target_obstacle_index=0, target_speed_kmh=20.0,
        minimum_clearance_m=1.0, swept_solids=(), swept_shapes=(),
    )

    assert node._prepared_speed_compatible(plan, 21.0)
    assert not node._prepared_speed_compatible(plan, 21.01)


def test_quintic_shift_has_fixed_endpoints():
    assert quintic_blend(0.0) == 0.0
    assert quintic_blend(1.0) == 1.0
    profile = ShiftProfile(20.0, 50.0, 80.0, 110.0)
    assert profile.fraction(20.0) == 0.0
    assert profile.fraction(50.0) == 1.0
    assert profile.fraction(80.0) == 1.0
    assert profile.fraction(110.0) == 0.0


def test_off_path_object_does_not_activate_avoidance():
    generator = StaticAvoidancePathGenerator()
    pair = StraightLanePair()
    assert not generator.has_path_conflict(
        pair, 0.0, [box(95.0, 102.0, 4.5, 5.5)])
    assert generator.has_path_conflict(
        pair, 0.0, [box(95.0, 102.0, -1.0, 1.0)])
    plan = generator.plan(
        {'left': pair}, 0.0, 60.0,
        [box(95.0, 102.0, 4.5, 5.5)], road(), 60.0)
    assert plan is None


def test_generates_one_continuous_entry_pass_return_path():
    generator = StaticAvoidancePathGenerator()
    obstacle = box(95.0, 101.0, -1.0, 1.0)
    plan = generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
        [obstacle], road(), 60.0)
    assert plan is not None
    assert plan.side == 'left'
    assert 20.0 <= plan.target_speed_kmh <= 60.0
    assert plan.profile.entry_start_m >= 5.0
    assert plan.profile.entry_end_m < 95.0
    assert plan.profile.return_start_m > 101.0
    assert max(point[1] for point in plan.points) == 4.0
    assert abs(plan.points[0][1]) < 1e-9
    assert abs(plan.points[-1][1]) < 1e-9
    assert max(math.dist(a[:2], b[:2]) for a, b in zip(plan.points, plan.points[1:])) < 0.6


def test_adjacent_lane_occupancy_rejects_candidate_without_zero_speed_plan():
    generator = StaticAvoidancePathGenerator()
    plan = generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
        [box(95.0, 101.0, -1.0, 1.0), box(89.0, 112.0, 3.0, 5.0)],
        road(), 60.0)
    assert plan is None


def test_dynamic_classification_filters_only_acquisition_not_collision_space():
    generator = StaticAvoidancePathGenerator()
    static_target = box(95.0, 101.0, -1.0, 1.0)
    adjacent_moving = box(89.0, 112.0, 3.0, 5.0)
    assert generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
        [static_target, adjacent_moving], road(), 60.0,
        target_obstacles=[static_target]) is None
    assert generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
        [static_target], road(), 60.0,
        target_obstacles=[]) is None


def test_static_target_uses_measured_piece_for_trigger_and_occupancy_for_return():
    generator = StaticAvoidancePathGenerator()
    observed = box(95.0, 96.0, -1.0, 1.0)
    occupancy = box(95.0, 112.0, -1.0, 1.0)
    target = classified_target(7, observed, occupancy)
    plan = generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
        [observed], road(), 60.0, target_obstacles=[target])

    assert plan is not None
    assert plan.profile.return_start_m > occupancy.bounds[2]
    off_path = classified_target(
        8, box(95.0, 96.0, 4.5, 5.5), occupancy)
    assert generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
        [observed], road(), 60.0,
        target_obstacles=[off_path]) is None


def test_later_same_object_observation_monotonically_extends_unstarted_return():
    generator = StaticAvoidancePathGenerator()
    pair = StraightLanePair()
    observed = box(95.0, 101.0, -1.0, 1.0)
    initial = classified_target(7, observed, observed)
    plan = generator.plan(
        {'left': pair}, 0.0, 60.0, [observed], road(), 60.0,
        target_obstacles=[initial])
    assert plan is not None

    enlarged = classified_target(
        7, observed, box(95.0, 116.0, -1.0, 1.0))
    extended = generator.extend_return(
        plan, pair, 80.0, [observed], road(), enlarged)
    assert extended is not None
    assert extended.profile.entry_start_m == plan.profile.entry_start_m
    assert extended.profile.entry_end_m == plan.profile.entry_end_m
    assert extended.profile.return_start_m > plan.profile.return_start_m
    assert extended.profile.return_start_m > 116.0
    assert generator.extend_return(
        plan, pair, plan.profile.return_start_m,
        [observed], road(), enlarged) is None


def test_chooses_clear_side_and_never_emits_stop_target():
    generator = StaticAvoidancePathGenerator()
    plan = generator.plan(
        {'left': StraightLanePair('left'), 'right': StraightLanePair('right')},
        0.0, 60.0,
        [box(95.0, 101.0, -1.0, 1.0), box(87.0, 117.0, 2.8, 5.2)],
        road(), 60.0)
    assert plan is not None
    assert plan.side == 'right'
    assert plan.target_speed_kmh >= 20.0


def test_new_downstream_obstacle_switches_to_preserved_clear_side_before_entry():
    generator = StaticAvoidancePathGenerator()
    pairs = {
        'left': StraightLanePair('left'),
        'right': StraightLanePair('right'),
    }
    target = box(95.0, 101.0, -1.0, 1.0)
    plans = generator.plan_candidates(
        pairs, 0.0, 60.0, [target], road(), 60.0)

    primary = plans[0]
    alternative = next(plan for plan in plans if plan.side == 'right')
    blocker = box(85.0, 92.0, 2.8, 5.2)
    obstacles = [target, blocker]
    station = primary.profile.entry_start_m - 0.1
    pose = (station, 0.0, 0.0)
    assert generator.remaining_path_conflict(
        primary, station, obstacles) is not None
    assert generator.remaining_path_conflict(
        alternative, station, obstacles) is None

    node = object.__new__(StaticAvoidanceNode)
    node.generator = generator
    node._lane_pairs = lambda: {}
    node.road = road()
    node.network = SimpleNamespace(boundaries=SimpleNamespace(
        swept_reason=lambda shape: ''))
    node.motion_speed_kmh = 20.0
    node.nominal_speed_kmh = 60.0
    node._handoff_heading_tolerance_rad = math.radians(7.0)
    node.generation = 1
    node.prepared = None
    node._active_previous_pose = None
    prepared = PreparedPlan(
        alternative, pairs['right'], None, target)
    node.active = ActivePlan(
        primary, pairs['left'], 1, None, (prepared,))
    published = []
    logs = []
    node._publish_active = lambda active, current, speed: published.append(
        (active.plan.side, current, speed))
    node.get_logger = lambda: SimpleNamespace(info=logs.append)

    assert node._switch_to_validated_alternative(
        pose, obstacles, ())
    assert node.active.plan.side == 'right'
    assert published and published[-1][0] == 'right'
    assert logs and 'RIGHT' in logs[-1]


def test_new_downstream_object_switches_to_prevalidated_short_return():
    generator = StaticAvoidancePathGenerator()
    pair = StraightLanePair('left')
    target = box(95.0, 101.0, -1.0, 1.0)
    plans = generator.plan_candidates(
        {'left': pair}, 0.0, 60.0, [target], road(), 60.0)

    primary = plans[0]
    variants = tuple(
        plan for plan in plans[1:]
        if plan.side == primary.side
        and plan.profile.entry_start_m == primary.profile.entry_start_m
        and plan.profile.entry_end_m == primary.profile.entry_end_m
        and plan.profile.return_end_m < primary.profile.return_end_m)
    assert variants

    selected = None
    for offset in range(1, 41):
        start = primary.profile.return_end_m - 0.5 * offset
        blocker = box(start, start + 10.0, 2.8, 5.2)
        if generator.remaining_path_conflict(
                primary, 0.0, [target, blocker]) is None:
            continue
        clear = tuple(
            plan for plan in variants
            if generator.remaining_path_conflict(
                plan, 0.0, [target, blocker]) is None)
        if clear:
            selected = blocker, clear
            break
    assert selected is not None
    blocker, clear = selected
    classified = classified_target(7, target, target)

    station = primary.profile.entry_start_m - 5.0
    node = object.__new__(StaticAvoidanceNode)
    node.generator = generator
    node._lane_pairs = lambda: {}
    node.road = road()
    node.network = SimpleNamespace(boundaries=SimpleNamespace(
        swept_reason=lambda shape: ''))
    node.motion_speed_kmh = primary.target_speed_kmh
    node.nominal_speed_kmh = 60.0
    node._handoff_heading_tolerance_rad = math.radians(7.0)
    node.generation = 1
    node.prepared = None
    node._active_previous_pose = None
    node.active = ActivePlan(
        primary, pair, 1, classified.identity,
        tuple(PreparedPlan(
            plan, pair, classified.identity, classified)
            for plan in variants))
    published = []
    logs = []
    node._publish_active = lambda active, current, speed: published.append(
        (active.plan.profile.return_end_m, current, speed))
    node.get_logger = lambda: SimpleNamespace(info=logs.append)

    assert node._switch_to_validated_alternative(
        (station, 0.0, 0.0), [target, blocker], (classified,))
    assert generator.remaining_path_conflict(
        node.active.plan, station, [target, blocker]) is None
    assert node.active.exact_return
    assert node.active.plan.profile.return_end_m < primary.profile.return_end_m
    assert node.active.plan.target_speed_kmh < primary.target_speed_kmh
    assert published and published[-1][2] > 0.0
    assert logs and 'replanned lattice' in logs[-1]
    assert not generator.can_decelerate_before_return(
        node.active.plan,
        node.active.plan.profile.return_start_m - 0.1,
        60.0)


def test_full_body_must_fit_inside_drivable_area():
    generator = StaticAvoidancePathGenerator()
    plan = generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
        [box(95.0, 101.0, -1.0, 1.0)],
        box(-10.0, 230.0, -5.0, 5.0), 60.0)
    assert plan is None


def test_retained_plan_speed_and_latest_obstacle_validation_are_progress_based():
    generator = StaticAvoidancePathGenerator()
    original = box(95.0, 101.0, -1.0, 1.0)
    plan = generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0, [original], road(), 60.0)
    assert plan is not None
    assert generator.target_speed(plan, plan.profile.entry_start_m - 20.0, 60.0) > 20.0
    assert generator.target_speed(plan, plan.profile.entry_start_m, 60.0) == 20.0
    assert generator.remaining_path_clear(plan, 0.0, [original])
    assert not generator.remaining_path_clear(
        plan, 0.0, [original, box(85.0, 90.0, 3.0, 5.0)])
    assert generator.remaining_path_clear(
        plan, plan.profile.return_end_m + 2.0,
        [box(0.0, 4.0, 3.0, 5.0)])


def test_live_phase_a_reference_is_paired_to_mgeo_adjacent_geometry():
    native = StraightLanePair('left', length=220.0, separation=4.0)
    phase_a = [[float(x), 0.1, 0.0] for x in range(221)]
    sliced = reference_slice(phase_a, 20.0, 180.0, 0.5)
    pair = ReferenceLanePair(sliced, native)
    row = pair.at(30.0)
    assert pair.length >= 150.0
    assert row is not None
    assert row['original'][0][1] == 0.1
    assert math.isclose(row['separation'], 3.9, abs_tol=1e-6)


def test_multi_hop_adjacent_uses_two_mutually_validated_lane_changes():
    def link(identifier, y, from_node, to_node):
        return {
            'idx': identifier,
            'from_node_idx': from_node,
            'to_node_idx': to_node,
            'points': [[0.0, y, 0.0], [100.0, y, 0.0]],
        }

    network = SimpleNamespace(
        links={
            'route': link('route', 0.0, 'a', 'b'),
            'left_1': link('left_1', 4.0, 'c', 'd'),
            'left_2': link('left_2', 8.0, 'e', 'f'),
        })
    neighbors = {
        ('route', 'left'): 'left_1',
        ('left_1', 'left'): 'left_2',
    }
    network.neighbor = lambda identifier, side: neighbors.get(
        (identifier, side))

    native = multi_hop_adjacent(
        network, 'route', 'left', ['route'],
        route_link_index=0, hops=2)
    pair = ReferenceLanePair(
        [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]], native)
    row = pair.at(50.0)

    assert native.ids == (('route', 'left_1'), ('left_1', 'left_2'))
    assert row is not None
    assert math.isclose(row['separation'], 8.0, abs_tol=1e-9)


def test_outer_lane_delays_return_until_downstream_inner_lane_object_is_passed():
    generator = StaticAvoidancePathGenerator()
    inner = StraightLanePair('left', separation=4.0)
    outer = StraightLanePair('left', separation=8.0)
    outer.hops = 2
    target = box(65.0, 71.0, -1.0, 1.0)
    downstream = box(82.0, 94.0, 2.8, 5.2)

    plans = generator.plan_candidates(
        {'left': inner, 'left_2': outer},
        0.0, 60.0, [target, downstream],
        box(-10.0, 230.0, -6.0, 11.0), 60.0)
    outer_plans = tuple(plan for plan in plans if plan.side == 'left_2')

    assert outer_plans
    assert all(
        plan.profile.return_start_m >= downstream.bounds[2]
        for plan in outer_plans)
    assert generator.remaining_path_clear(
        outer_plans[0], 0.0, [target, downstream])
    compressed = min(
        outer_plans,
        key=lambda plan: (
            plan.profile.entry_end_m - plan.profile.entry_start_m))
    assert compressed.lane_hops == 2
    assert compressed.target_speed_kmh <= 20.0
    assert generator.tracking_acceleration_safe(compressed, 20.0)
    assert not generator.tracking_acceleration_safe(compressed, 60.0)


def test_replan_from_measured_pose_builds_continuous_outer_lane_entry():
    generator = StaticAvoidancePathGenerator()
    inner = StraightLanePair('left', separation=4.0)
    outer = StraightLanePair('left', separation=8.0)
    outer.hops = 2
    target = box(65.0, 71.0, -1.0, 1.0)
    downstream = box(82.0, 94.0, 2.8, 5.2)
    drivable = box(-10.0, 230.0, -6.0, 11.0)
    seed = next(
        plan for plan in generator.plan_candidates(
            {'left': inner, 'left_2': outer},
            0.0, 60.0, [target, downstream], drivable, 60.0)
        if plan.side == 'left_2')
    measured_pose = (20.0, 0.8, 0.0)

    replanned = generator.replan_from_pose(
        seed, outer, measured_pose, 20.0, 20.0,
        [target, downstream], drivable, 60.0, target)

    assert replanned
    assert replanned[0].lane_hops == 2
    assert replanned[0].points[0][:2] == measured_pose[:2]
    assert replanned[0].profile.entry_start_m == 20.0
    assert replanned[0].profile.return_start_m >= downstream.bounds[2]
    assert generator.remaining_path_clear(
        replanned[0], 20.0, [target, downstream])


def test_retained_conflict_reenumerates_current_legal_lanes_from_ego_pose():
    generator = StaticAvoidancePathGenerator()
    inner = StraightLanePair('left', separation=4.0)
    outer = StraightLanePair('left', separation=8.0)
    outer.hops = 2
    target = box(65.0, 71.0, -1.0, 1.0)
    downstream = box(82.0, 94.0, 2.8, 5.2)
    drivable = box(-10.0, 230.0, -6.0, 11.0)
    primary = generator.plan(
        {'left': inner}, 0.0, 20.0, [target], drivable, 60.0)
    measured_pose = (20.0, 0.8, 0.0)
    conflict = generator.remaining_path_conflict(
        primary, 20.0, [target, downstream])
    classified = classified_target(7, target, target)

    node = object.__new__(StaticAvoidanceNode)
    node.generator = generator
    node._lane_pairs = lambda: {'left_2': outer}
    node.road = drivable
    node.network = SimpleNamespace(boundaries=SimpleNamespace(
        swept_reason=lambda shape: ''))
    node.motion_speed_kmh = 20.0
    node.nominal_speed_kmh = 60.0
    node._handoff_heading_tolerance_rad = math.radians(7.0)
    node.generation = 1
    node.prepared = None
    node._active_previous_pose = None
    node.active = ActivePlan(
        primary, inner, 1, classified.identity, ())
    published = []
    node._publish_active = lambda active, current, speed: published.append(
        (active.plan.side, current, speed))
    node.get_logger = lambda: SimpleNamespace(info=lambda message: None)

    assert conflict is not None
    assert node._switch_to_validated_alternative(
        measured_pose, [target, downstream], (classified,), conflict)
    assert node.active.plan.side == 'left_2'
    assert node.active.plan.points[0][:2] == measured_pose[:2]
    assert published and published[-1][2] > 0.0


def test_post_return_tail_uses_original_path_after_adjacent_lane_ends():
    native = StraightLanePair('left', length=140.0, separation=4.0)
    phase_a = [[float(x), 0.0, 0.0] for x in range(181)]
    pair = ReferenceLanePair(phase_a, native)
    plan = StaticAvoidancePathGenerator().plan(
        {'left': pair}, 0.0, 20.0,
        [box(84.0, 96.0, -1.0, 1.0)], road(), 60.0)
    assert plan is not None
    assert plan.profile.return_end_m <= pair.length
    assert plan.stations_m[-1] > pair.length
    assert math.isclose(plan.points[-1][1], 0.0, abs_tol=1e-9)


def test_return_itself_still_requires_adjacent_lane_correspondence():
    native = StraightLanePair('left', length=115.0, separation=4.0)
    phase_a = [[float(x), 0.0, 0.0] for x in range(181)]
    pair = ReferenceLanePair(phase_a, native)
    assert StaticAvoidancePathGenerator().plan(
        {'left': pair}, 0.0, 20.0,
        [box(84.0, 96.0, -1.0, 1.0)], road(), 60.0) is None


def test_forbidden_map_boundary_rejects_otherwise_clear_candidate():
    generator = StaticAvoidancePathGenerator()
    obstacle = box(95.0, 101.0, -1.0, 1.0)

    def forbidden(solid):
        return 'FORBIDDEN' if max(point[1] for point in solid) > 2.0 else ''

    assert generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
        [obstacle], road(), 60.0, boundary_reason=forbidden) is None


def test_overlapping_observations_are_checked_individually():
    generator = StaticAvoidancePathGenerator()
    observations = (
        box(10.0, 14.0, -1.0, 1.0),
        box(12.0, 16.0, -1.0, 1.0),
    )
    assert generator._obstacle_clearance(
        box(0.0, 2.0, -1.0, 1.0), observations) > 0.0
    assert generator._obstacle_clearance(
        box(11.0, 13.0, -1.0, 1.0), observations) is None


def test_fast_candidate_is_prepared_but_cannot_activate_before_deceleration():
    generator = StaticAvoidancePathGenerator()
    plan = generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
        [box(78.0, 84.0, -1.0, 1.0)], road(), 60.0)
    node = object.__new__(StaticAvoidanceNode)

    assert plan is not None
    assert not node._prepared_speed_compatible(plan, 60.0)


def test_handoff_requires_clear_original_lane_body_corridor():
    generator = StaticAvoidancePathGenerator()
    pair = StraightLanePair()
    assert generator.handoff_path_clear(pair, 150.0, [], road())
    assert not generator.handoff_path_clear(
        pair, 150.0, [box(155.0, 160.0, -1.0, 1.0)], road())


def test_unique_full_route_link_resolves_with_suffix_progress_origin():
    class Planner:
        links_by_id = {
            'passed': {'points': [[0.,0.],[100.,0.]]},
            'current': {'points': [[100.,0.],[200.,0.]]},
        }
    route={'link_ids':['passed','current']}
    assert resolve_route_index(route, Planner(), 'current', 5.) == 1
    assert resolve_route_index(
        {'link_ids': ['current', 'passed', 'current']},
        Planner(), 'current', 105.) is None


def test_live_route_follows_only_connected_branch_matching_current_global_path():
    links = {
        'current': {
            'from_node_idx': 'n0', 'to_node_idx': 'n1',
            'points': [[0., 0., 0.], [50., 0., 0.]],
        },
        'straight': {
            'from_node_idx': 'n1', 'to_node_idx': 'n2',
            'points': [[50., 0., 0.], [100., 0., 0.]],
        },
        'branch': {
            'from_node_idx': 'n1', 'to_node_idx': 'n3',
            'points': [[50., 0., 0.], [50., 50., 0.]],
        },
        'disconnected': {
            'from_node_idx': 'other', 'to_node_idx': 'n4',
            'points': [[50., 0.1, 0.], [100., 0.1, 0.]],
        },
    }
    network = SimpleNamespace(links=links, valid=set(links))
    reference = tuple((float(x), 0., 0.) for x in range(101))

    assert live_route_links(network, 'current', reference) == (
        'current', 'straight')
