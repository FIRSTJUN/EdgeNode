from copy import deepcopy
import runpy

from edgenode_dynamic_overtake.cached_normal import (
    CachedNormalSafetyPlanner,
    obstacle_polygons,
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
