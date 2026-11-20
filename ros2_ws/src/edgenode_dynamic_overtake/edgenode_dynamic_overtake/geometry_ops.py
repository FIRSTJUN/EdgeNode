"""D-only exact acceleration of the preserved convex geometry operations."""
from functools import lru_cache
from edgenode_planning.avoidance_geometry import inflate as original_inflate


@lru_cache(maxsize=8192)
def _inflate(points, margin):
    return original_inflate(points, margin, native=True)


def inflate(points, margin):
    return _inflate(tuple(map(tuple, points)), margin)
