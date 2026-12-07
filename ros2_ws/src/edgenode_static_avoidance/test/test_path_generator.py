import math

import numpy as np
from shapely.geometry import Polygon

from edgenode_planning.lane_geometry import PolylineIndex
from edgenode_planning.lattice_path import curvatures
from edgenode_perception.pose_history import PoseHistory
from edgenode_static_avoidance.high_body_obstacles import HighBodyObstacleDetector
from edgenode_static_avoidance.dynamic_static_selection import StaticTarget
from edgenode_static_avoidance.node import newest_motion_pair
from edgenode_static_avoidance.path_shifter import ShiftProfile, quintic_blend
from edgenode_static_avoidance.planner import StaticAvoidancePathGenerator
from edgenode_static_avoidance.reference_path import (
    ReferenceLanePair, reference_slice, resolve_route_index)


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
    plan = generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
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
    maximum_curvature = max(map(abs, curvatures(extended.points)))
    lateral_acceleration = (
        extended.target_speed_kmh / 3.6) ** 2 * maximum_curvature
    assert lateral_acceleration <= generator.config.lateral_acceleration_limit_mps2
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


def test_forbidden_map_boundary_rejects_otherwise_clear_candidate():
    generator = StaticAvoidancePathGenerator()
    obstacle = box(95.0, 101.0, -1.0, 1.0)

    def forbidden(solid):
        return 'FORBIDDEN' if max(point[1] for point in solid) > 2.0 else ''

    assert generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
        [obstacle], road(), 60.0, boundary_reason=forbidden) is None


def test_rejects_candidate_when_actual_speed_cannot_reach_twenty_before_shift():
    generator = StaticAvoidancePathGenerator()
    assert generator.plan(
        {'left': StraightLanePair()}, 0.0, 60.0,
        [box(78.0, 84.0, -1.0, 1.0)], road(), 60.0) is None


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
