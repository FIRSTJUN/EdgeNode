from copy import deepcopy
import runpy
from shapely.geometry import Polygon
from shapely.strtree import STRtree

from edgenode_dynamic_overtake.cached_normal import (
    CachedNormalSafetyPlanner,
    line,
    obstacle_polygons,
    polygon,
    prepared_obstacle_groups,
)
from edgenode_dynamic_overtake.scene_memory import SceneMemory


def _planner(value):
    fixture = runpy.run_path(
        '/workspace/ros2_ws/src/edgenode_normal_experiment/test/'
        'test_normal_safety.py')
    planner = CachedNormalSafetyPlanner.from_existing(fixture['planner']())
    planner.occupancy = SceneMemory(
        lambda: value, cached_observation_properties=True)
    return planner, fixture


def _without_elapsed(result):
    result = deepcopy(result)
    result.get('phase_a_normal_safety', {}).pop('elapsed_ms', None)
    return result


def test_precomputed_groups_are_the_exact_already_validated_hull_tuple():
    groups = (
        ((10., -1.), (12., -1.), (11., 0.), (12., 1.), (10., 1.)),
        ((30., 4.), (32., 4.), (32., 6.), (30., 6.)),
    )
    polygons = obstacle_polygons(groups)
    assert obstacle_polygons(prepared_obstacle_groups(polygons)) is polygons


def test_precomputed_groups_preserve_normal_memory_and_safety_result():
    value = dict(source_stamp_ns=1, tracker_session_id='session',
        observation_scene=dict(source_ns=1, points=[]), tracks=[])
    original, fixture = _planner(value)
    prepared, _ = _planner(value)
    path = fixture['PATH']
    groups = (fixture['box'](30., 8.), fixture['box'](55., -1., 2., 4.))
    polygons = obstacle_polygons(groups)
    kwargs = dict(speed_kmh=20., now_sec=0., observation_stamp_ns=1)
    expected = original.plan(path, groups, (0., 0., 0.), **kwargs)
    actual = prepared.plan(path, prepared_obstacle_groups(polygons),
        (0., 0., 0.), **kwargs)
    assert _without_elapsed(actual) == _without_elapsed(expected)
    assert prepared.occupancy.geometry.wkb == original.occupancy.geometry.wkb
    assert prepared.occupancy.debug == original.occupancy.debug


def test_path_sweep_clear_proof_never_excludes_an_original_distance_hit():
    memory = SceneMemory(lambda: {})
    body = polygon(((0., -1.), (2., -1.), (2., 1.), (0., 1.)))
    axle = line(((0., 0.), (2., 0.)))
    rows = ((0, body, axle),)
    obstacles = (
        Polygon(((.9, 1.249999), (1.1, 1.249999),
                 (1.1, 1.35), (.9, 1.35))),
        Polygon(((2.141421, .141421), (2.16, .141421),
                 (2.16, .16), (2.141421, .16))),
        Polygon(((.9, .199999), (1.1, .199999),
                 (1.1, .25), (.9, .25))),
    )
    for obstacle in obstacles:
        assert body.distance(obstacle) <= .25 or axle.distance(obstacle) <= .2
        memory.tree = STRtree((obstacle,))
        assert not memory.exact_path_sweeps_clear(rows, .25, .2, .15)

    far = Polygon(((.9, 1.4), (1.1, 1.4), (1.1, 1.5), (.9, 1.5)))
    memory.tree = STRtree((far,))
    assert memory.exact_path_sweeps_clear(rows, .25, .2, .15)


def test_path_sweep_proof_uses_the_same_paired_physical_face_margin():
    memory = SceneMemory(lambda: {})
    body = polygon(((0., -1.), (2., -1.), (2., 1.), (0., 1.)))
    axle = line(((0., 0.), (2., 0.)))
    rows = ((0, body, axle),)
    obstacle = Polygon(((.9, 1.2), (1.1, 1.2), (1.1, 1.3), (.9, 1.3)))
    memory.tree = STRtree((obstacle,))
    memory.collision_metadata_by_identity = {id(obstacle): dict(
        solid_source='MAPPED_CURRENT_RAW',
        paired_physical_face_proof=True)}
    assert abs(body.distance(obstacle)-.2) < 1e-12
    assert memory.exact_path_sweeps_clear(rows, .25, .2, .15)
    assert memory.exact_first_path_conflict(
        rows, .25, .2, .15)['clear'] is True

    memory.collision_metadata_by_identity = {}
    assert not memory.exact_path_sweeps_clear(rows, .25, .2, .15)
    conflict=memory.exact_first_path_conflict(rows, .25, .2, .15)
    assert conflict['verified'] is True
    assert conflict['clear'] is False
    assert conflict['gate']=='BODY_DISTANCE'
    assert conflict['distance_m']==body.distance(obstacle)
    assert conflict['required_m']==.25


def test_dense_path_join_preserves_first_segment_and_exact_distance():
    memory = SceneMemory(lambda: {})
    rows = (
        (3, polygon(((0., -1.), (2., -1.), (2., 1.), (0., 1.))),
            line(((0., 0.), (2., 0.)))),
        (4, polygon(((3., -1.), (5., -1.), (5., 1.), (3., 1.))),
            line(((3., 0.), (5., 0.)))),
    )
    far = tuple(Polygon(((100.+i, 100.), (100.1+i, 100.),
        (100.1+i, 100.1), (100.+i, 100.1))) for i in range(32))
    obstacle = Polygon(((3.9, 1.2), (4.1, 1.2),
        (4.1, 1.3), (3.9, 1.3)))
    solids = far+(obstacle,)
    memory.tree = STRtree(solids)
    memory._indexed_collision_shapes = solids
    result = memory.exact_first_path_conflict(rows, .25, .2, .15)
    assert result['verified'] is True
    assert result['clear'] is False
    assert result['segment_index'] == 4
    assert result['gate'] == 'BODY_DISTANCE'
    assert result['distance_m'] == rows[1][1].distance(obstacle)
    assert result['required_m'] == .25


def test_possible_batch_hit_falls_back_to_original_first_conflict_context():
    value = dict(source_stamp_ns=1, tracker_session_id='session',
        observation_scene=dict(source_ns=1, points=[]), tracks=[])
    planner, fixture = _planner(value)
    result = planner.plan(fixture['PATH'],
        (fixture['box'](8., -1., 2., 4.),), (0., 0., 0.),
        speed_kmh=60., now_sec=0., observation_stamp_ns=1)
    assert not result['blocked']
    assert result['points'] == fixture['PATH']
    assert result['speed_cap_kmh'] == 0.
    assert result['reason'] == 'NORMAL_CURRENT_RAW_REVALIDATION_HOLD'
    conflict = result['failure_context']['path_conflict']
    assert conflict['phase'] == 'PATH_SWEEP'
    assert conflict['segment_index'] >= 0
    assert conflict['solid_metadata']['solid_source'] == 'CURRENT_RAW'
    assert result['failure_context']['original_reason'] == \
        'NORMAL_BRAKING_DISTANCE'
    assert result['failure_context']['next_fresh_source_required'] is True
    assert result['failure_context']['zero_speed_required'] is True
    assert result['failure_context']['terminal_latch'] is False
