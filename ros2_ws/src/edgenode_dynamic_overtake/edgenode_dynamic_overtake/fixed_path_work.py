"""Exact immutable-path cache retained from the successful Phase D code."""

from collections import OrderedDict

from edgenode_planning.lane_geometry import PolylineIndex
from edgenode_planning.lattice_path import control_local_path as original_window
from edgenode_planning.local_path_planner import LocalPathPlanner, PreparedPath


_paths = OrderedDict()
_indices = OrderedDict()
_LIMIT = 8


def immutable(points):
    return (
        type(points) is tuple
        and all(
            type(point) is tuple
            and all(type(value) in (int, float) for value in point)
            for point in points)
    )


def prepare(points):
    if isinstance(points, PreparedPath):
        return points
    key = id(points)
    cached = _paths.get(key)
    if cached is not None and cached[0] is points:
        _paths.move_to_end(key)
        return cached[1]
    if not immutable(points):
        return LocalPathPlanner().prepare(points)
    result = LocalPathPlanner().prepare(points)
    if result is not None:
        _paths[key] = (points, result)
        if len(_paths) > _LIMIT:
            _paths.popitem(last=False)
    return result


def control_local_path(points, pose, horizon_m=20.0):
    prepared = prepare(points)
    return original_window(
        points if prepared is None else prepared, pose, horizon_m)


def polyline_index(points):
    key = id(points)
    cached = _indices.get(key)
    if cached is not None and cached[0] is points:
        _indices.move_to_end(key)
        return cached[1]
    if not immutable(points):
        return PolylineIndex(points)
    result = PolylineIndex(points)
    _indices[key] = (points, result)
    if len(_indices) > _LIMIT:
        _indices.popitem(last=False)
    return result
