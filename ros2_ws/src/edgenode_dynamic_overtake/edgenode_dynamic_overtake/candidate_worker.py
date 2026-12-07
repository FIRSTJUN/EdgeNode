"""Thread-local GEOS ownership for the expensive Phase-D admission gate.

Shapely 1.x uses one re-entrant GEOS context per Python thread.  A geometry
created by the ROS executor thread must therefore not be queried by the
candidate worker.  This module transfers only WKB and plain coordinate data
and rebuilds every persistent geometry inside the single worker thread.
"""

from dataclasses import dataclass
import threading
import time

from shapely import wkb
from shapely.geometry import LineString

from edgenode_planning.hdmap_boundaries import HDMapBoundaries
from edgenode_planning.road_corridor import VerifiedRoadCorridor

from .planner import DynamicOvertakePlanner


@dataclass(frozen=True)
class StaticGeometrySnapshot:
    road_wkb: bytes
    physical_wkb: bytes | None
    physical_lines: tuple
    forbidden: tuple
    cells: tuple


_worker = threading.local()


def static_geometry_snapshot(road, boundaries):
    """Serialize immutable map evidence on its owning ROS thread."""
    geometry = getattr(road, '_exact_geometry', None)
    if geometry is None or geometry.is_empty or not geometry.is_valid:
        raise ValueError('Phase D requires the exact surveyed road geometry')
    physical = getattr(boundaries, '_physical_geometry', None)
    lines = tuple(
        (identifier, tuple(tuple(map(float, point)) for point in line.coords))
        for identifier, line in getattr(boundaries, '_physical_lines', ()))
    return StaticGeometrySnapshot(
        road_wkb=bytes(geometry.wkb),
        physical_wkb=(None if physical is None else bytes(physical.wkb)),
        physical_lines=lines,
        forbidden=tuple(boundaries.forbidden),
        cells=tuple(
            (tuple(key), tuple(sorted(indices)))
            for key, indices in boundaries.cells.items()),
    )


def obstacle_wkb(obstacles):
    """Copy source-frame solids without sharing their GEOS pointers."""
    return tuple(bytes(obstacle.wkb) for obstacle in obstacles)


def _context(snapshot, config, body):
    key = id(snapshot)
    context = getattr(_worker, 'context', None)
    if context is not None and context['key'] == key:
        return context

    road = VerifiedRoadCorridor.__new__(VerifiedRoadCorridor)
    road._exact_geometry = wkb.loads(snapshot.road_wkb)

    boundaries = HDMapBoundaries.__new__(HDMapBoundaries)
    boundaries.forbidden = list(snapshot.forbidden)
    boundaries.cells = {
        tuple(key): set(indices) for key, indices in snapshot.cells}
    if snapshot.physical_wkb is not None:
        boundaries._physical_geometry = wkb.loads(snapshot.physical_wkb)
        boundaries._physical_lines = tuple(
            (identifier, LineString(points))
            for identifier, points in snapshot.physical_lines)

    context = {
        'key': key,
        'planner': DynamicOvertakePlanner(config=config, body=body),
        'road': road,
        'boundaries': boundaries,
    }
    _worker.context = context
    return context


def initialize(snapshot, config, body):
    """Build the worker-owned static GEOS objects before driving starts."""
    context = _context(snapshot, config, body)
    return (
        threading.get_ident(), id(context['road']._exact_geometry),
        id(getattr(context['boundaries'], '_physical_geometry', None)))


def build_maneuver(snapshot, config, body, args, kwargs):
    """Run the unchanged planner using only worker-created geometries."""
    started = time.perf_counter_ns()
    context = _context(snapshot, config, body)
    (
        pairs, pose, curvature, ego_speed_kmh, lead, tracks,
        raw_wkb, fixed_wkb, rear_evidence, rear_tracks,
    ) = args
    raw_obstacles = tuple(wkb.loads(value) for value in raw_wkb)
    fixed_obstacles = tuple(wkb.loads(value) for value in fixed_wkb)
    evidence = dict(rear_evidence)
    evidence['road'] = context['road']
    result = context['planner'].build_maneuver(
        pairs, pose, curvature, ego_speed_kmh, lead, tracks,
        raw_obstacles, fixed_obstacles, context['road'],
        context['boundaries'].swept_reason, evidence, rear_tracks,
        **kwargs)
    return result, (time.perf_counter_ns() - started) / 1e6
