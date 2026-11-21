import dataclasses
import numpy as np
import pytest
from scipy.spatial import cKDTree
from edgenode_dynamic_overtake.throughput_roof import LazyForestKDTree, bounded_ground, detect_clusters
from edgenode_dynamic_overtake.radius_components import ForestKDTree, detect_clusters as original
from edgenode_perception.lidar_obstacles import LidarObstacleConfig, _seeded_ground


def test_native_forest_uses_identical_edges_without_building_unused_tree():
    points = np.random.default_rng(82).normal(size=(400, 3))
    lazy, old = LazyForestKDTree(points), ForestKDTree(points)
    assert lazy._tree is None
    assert np.array_equal(lazy.query_pairs(.8, output_type='ndarray'), old.query_pairs(.8, output_type='ndarray'))
    assert lazy._tree is None
    a, b = lazy.query([[0., 0., 0.]]), old.query([[0., 0., 0.]])
    assert np.array_equal(a[0], b[0]) and np.array_equal(a[1], b[1])
    assert lazy._tree is not None


@pytest.mark.parametrize('points', [[[0., float('nan')]], [1., 2., 3.]])
def test_invalid_tree_data_still_rejected(points):
    with pytest.raises(ValueError): LazyForestKDTree(points)


def test_original_inclusive_ground_radius_and_seed_order_survive_broad_phase():
    rng = np.random.default_rng(83)
    config = LidarObstacleConfig(ground_plane_filter_enabled=True)
    for i in range(60):
        selected = np.c_[rng.uniform(-1, 1, (15, 2)), np.zeros(15)]
        ground = np.c_[rng.uniform(-20, 20, (500, 2)), np.zeros(500)]
        ground = np.r_[ground, np.c_[selected[:, :2]+[config.ground_plane_neighbor_m, 0.], np.zeros(15)]]
        if i % 2: selected[:, 2] += .2
        tree = cKDTree(ground[:, :2])
        assert bounded_ground(selected, ground, tree, config) == _seeded_ground(selected, ground, tree, config)


def test_complete_dense_detector_outputs_and_diagnostics_are_unchanged():
    rng = np.random.default_rng(84)
    config = LidarObstacleConfig(native_geometry=True, ground_plane_filter_enabled=True,
                oriented_footprints=True, clipped_footprints=True, footprint_tile_size_m=3.,
                tiled_minimum_area_bounds=True, min_cluster_points=5)
    for center in [(-15., 3.), (15., 0.), (28., -2.)]:
        vehicle = rng.uniform((-2., -.8, -.8), (2., .8, -.1), (1200, 3))+[*center, 0.]
        ground = rng.uniform((-40., -20., -1.5), (40., 20., -1.4), (4000, 3))
        points = np.r_[vehicle, ground];a={};b={}
        x=original(points, config, diagnostics=a, footprint_tile_pose=(202., 1490., .3))
        y=detect_clusters(points, config, diagnostics=b, footprint_tile_pose=(202., 1490., .3))
        assert [dataclasses.asdict(v)for v in x] == [dataclasses.asdict(v)for v in y]
        assert a == b
