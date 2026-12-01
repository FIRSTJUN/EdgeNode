"""D-only exact GEOS reuse for the preserved NORMAL safety function."""
from functools import lru_cache
from types import FunctionType
from shapely.geometry import Polygon,LineString
from shapely.prepared import prep
from edgenode_normal_experiment.normal_safety import NormalSafetyPlanner
from edgenode_planning.avoidance_geometry import (
    obstacle_polygons as _obstacle_polygons,
    swept_body,
)
from .geometry_ops import inflate


class PreparedObstacleGroups:
    """Carry convex hulls already validated in this Planning transaction.

    ``DynamicPlanner`` needs the same exact hull tuple for its measured-body,
    retained-NORMAL and future-static checks.  NORMAL still owns every later
    memory, body, path and visibility predicate; this wrapper only prevents a
    second conversion of the unchanged raw groups in the same serial callback.
    """
    __slots__ = ('polygons',)

    def __init__(self, polygons):
        self.polygons = polygons


def prepared_obstacle_groups(polygons):
    return PreparedObstacleGroups(polygons)


def obstacle_polygons(groups):
    if isinstance(groups, PreparedObstacleGroups):
        return groups.polygons
    return _obstacle_polygons(groups)

class BufferedPolygon(Polygon):
    def __init__(self,points):
        super().__init__(points);object.__setattr__(self,'_d_key',points)
    def buffer(self,distance,*args,**kwargs):
        return super().buffer(distance,*args,**kwargs) if args or kwargs else cached_buffer('polygon',self._d_key,float(distance))
    def prepared_buffer(self,distance):
        return cached_prepared_buffer('polygon',self._d_key,float(distance))
class BufferedLine(LineString):
    def __init__(self,points):
        super().__init__(points);object.__setattr__(self,'_d_key',points)
    def buffer(self,distance,*args,**kwargs):
        return super().buffer(distance,*args,**kwargs) if args or kwargs else cached_buffer('line',self._d_key,float(distance))
    def prepared_buffer(self,distance):
        return cached_prepared_buffer('line',self._d_key,float(distance))
@lru_cache(maxsize=8192)
def cached_polygon(points):return BufferedPolygon(points)
@lru_cache(maxsize=8192)
def cached_line(points):return BufferedLine(points)
@lru_cache(maxsize=8192)
def cached_buffer(kind,points,distance):
    if kind=='polygon':return Polygon.buffer(cached_polygon(points),distance)
    return LineString.buffer(cached_line(points),distance)
@lru_cache(maxsize=8192)
def cached_prepared_buffer(kind,points,distance):
    geometry=cached_buffer(kind,points,distance)
    return geometry,prep(geometry)
def polygon(points):return cached_polygon(tuple(tuple(float(v) for v in p) for p in points))
def line(points):return cached_line(tuple(tuple(float(v) for v in p) for p in points))
@lru_cache(maxsize=8192)
def cached_swept(body,first,second):return swept_body(body,first,second)
def swept(body,first,second):return cached_swept(body,tuple(first),tuple(second))
_namespace=dict(NormalSafetyPlanner.plan.__globals__,Polygon=polygon,
    LineString=line,swept_body=swept,inflate=inflate,
    obstacle_polygons=obstacle_polygons)
_plan=FunctionType(NormalSafetyPlanner.plan.__code__,_namespace,'plan',NormalSafetyPlanner.plan.__defaults__,NormalSafetyPlanner.plan.__closure__)
_plan.__kwdefaults__=NormalSafetyPlanner.plan.__kwdefaults__
class CachedNormalSafetyPlanner(NormalSafetyPlanner):
    def plan(self,reference,groups,pose,**kwargs):
        result=_plan(self,reference,groups,pose,**kwargs)
        # Traffic-free NORMAL first evaluates the complete current raw scene.
        # If that conservative pass finds a collision, immediately ask the
        # provider for the same-source surveyed-infrastructure view and repeat
        # every unchanged NORMAL gate before publishing anything.  A genuine
        # obstacle remains in raw collision geometry and blocks both passes.
        if (not result.get('blocked') or result.get('reason') not in (
                'NORMAL_BODY_OR_REFERENCE_COLLISION',
                'NORMAL_BRAKING_DISTANCE')):
            return result
        provider=getattr(getattr(self,'occupancy',None),'provider',None)
        owner=getattr(provider,'__self__',None)
        retry=getattr(owner,'_retry_mapped_normal_conflict',None)
        if retry is None or not retry():return result
        self.state='NORMAL';self.reason='';self._failure_context={}
        retried=_plan(self,reference,groups,pose,**kwargs)
        safety=retried.get('phase_a_normal_safety')
        if isinstance(safety,dict):safety['mapped_conflict_retry']=True
        return retried
    @classmethod
    def from_existing(cls,original):
        result=cls.__new__(cls);result.__dict__.update(original.__dict__);return result
