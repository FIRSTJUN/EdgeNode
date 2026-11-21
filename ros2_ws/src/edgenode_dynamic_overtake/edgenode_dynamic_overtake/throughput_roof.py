"""Opt-in D roof throughput; identical points, neighbours and detector rules."""
import math
from types import FunctionType

import numpy as np
from scipy.spatial import cKDTree
from edgenode_perception import lidar_obstacles
from .radius_components import ForestKDTree, detect_clusters as forest_detect


class LazyForestKDTree(ForestKDTree):
    """The exact native forest never queries the otherwise unused SciPy tree."""
    def __init__(self, points, *args, **kwargs):
        self.points = np.ascontiguousarray(points, dtype=np.float64)
        if self.points.ndim != 2 or not np.isfinite(self.points).all():
            raise ValueError('finite two-dimensional tree data required')
        self._tree = cKDTree(self.points, *args, **kwargs) if args or kwargs else None

    @property
    def tree(self):
        if self._tree is None:
            self._tree = cKDTree(self.points)
        return self._tree


def bounded_ground(selected, ground, tree, config):
    # A ground seed within Euclidean radius r must lie in this bounding box.
    # Keep its original row order and widen each rounded endpoint outward.
    # The original nearest-neighbour, inclusive radius and full plane fit run
    # unchanged on all possibly relevant ORIGINAL seeds and ALL cluster points.
    radius = config.ground_plane_neighbor_m
    xy = selected[:, :2]
    low = np.nextafter(np.min(xy, axis=0)-radius, -math.inf)
    high = np.nextafter(np.max(xy, axis=0)+radius, math.inf)
    possible = ground[np.all((ground[:, :2] >= low) & (ground[:, :2] <= high), axis=1)]
    return lidar_obstacles._seeded_ground(selected, possible, tree, config)


_namespace = dict(forest_detect.__globals__, cKDTree=LazyForestKDTree,
                  _seeded_ground=bounded_ground)
detect_clusters = FunctionType(forest_detect.__code__, _namespace, 'detect_clusters',
                              forest_detect.__defaults__, forest_detect.__closure__)
detect_clusters.__kwdefaults__ = forest_detect.__kwdefaults__
