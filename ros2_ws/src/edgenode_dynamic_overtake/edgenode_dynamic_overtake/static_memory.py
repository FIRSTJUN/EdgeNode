"""Run the unchanged A observation-memory body with exact D geometry reuse."""
from types import FunctionType
from edgenode_normal_experiment.observation_memory import NormalObservationMemory
from .geometry_ops import inflate
from .cached_normal import polygon

_original=NormalObservationMemory.update
_namespace=dict(_original.__globals__,inflate=inflate,Polygon=polygon)
_update=FunctionType(_original.__code__,_namespace,'update',_original.__defaults__,_original.__closure__)
_update.__kwdefaults__=_original.__kwdefaults__


class DStaticObservationMemory(NormalObservationMemory):
    update=_update
