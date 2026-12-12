"""Run the unchanged A observation-memory body with exact D geometry reuse."""
from types import FunctionType
from shapely.geometry import Polygon as _Polygon
from edgenode_normal_experiment.observation_memory import NormalObservationMemory
from .geometry_ops import inflate


def _reuse_prepared_inflate(piece,padding):
    """Accept a D-owned immutable padded polygon without rebuilding it."""
    if isinstance(piece,_Polygon):return piece
    return inflate(piece,padding)


def _reuse_prepared_polygon(value):
    if isinstance(value,_Polygon):return value
    return _Polygon(value)


_original=NormalObservationMemory.update
_namespace=dict(_original.__globals__,inflate=_reuse_prepared_inflate,
    Polygon=_reuse_prepared_polygon)
_update=FunctionType(_original.__code__,_namespace,'update',_original.__defaults__,_original.__closure__)
_update.__kwdefaults__=_original.__kwdefaults__


class DStaticObservationMemory(NormalObservationMemory):
    accepts_prepared_shapes=True
    update=_update
