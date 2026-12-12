"""D-only acceleration of the unchanged native-link scalar projection.

Bounding boxes select work only. Every possible winner still runs the original
scalar function in original segment order, retaining its distance, heading and
first-segment tie rule. Unsupported/large numeric inputs use the original path.
"""
from collections import OrderedDict
import math
from types import FunctionType
import numpy as np
from edgenode_planning.map_matcher import closest_point_on_link as original_closest,point_to_segment
from edgenode_dynamic_tracking.vehicle_observation import nearest_native as original_nearest,vehicle_observation as original_vehicle

BASIS='EXACT_BBOX_PRUNED_ORIGINAL_SCALAR_NATIVE_PROJECTION_V1'


class ExactSegmentProjection:
    def __init__(self):
        self.cache=OrderedDict();self.queries=0;self.scalar_segments=0;self.original_segments=0

    def closest(self,px,py,link):
        points=link['points'];self.queries+=1
        if len(points)<2:return original_closest(px,py,link)
        # Type participates in the key: an equal-valued float32/custom scalar
        # must not reuse a validated built-in float's prepared bounds.
        coordinates=tuple((type(p[0]),p[0],type(p[1]),p[1])for p in points)
        if not all(isinstance(v,(int,float,np.float64))and math.isfinite(v)and abs(v)<=1e7 for v in (px,py)):
            return original_closest(px,py,link)
        try:prepared=self.cache.get(coordinates)
        except TypeError:return original_closest(px,py,link)
        if prepared is None:
            if not all(t in(int,float)and math.isfinite(v)and abs(v)<=1e7
                       for p in coordinates for t,v in ((p[0],p[1]),(p[2],p[3]))):
                return original_closest(px,py,link)
            vertices=np.asarray([(p[1],p[3])for p in coordinates],dtype=float)
            low=np.minimum(vertices[:-1],vertices[1:]);high=np.maximum(vertices[:-1],vertices[1:])
            prepared=(np.nextafter(low,-math.inf),np.nextafter(high,math.inf))
            self.cache[coordinates]=prepared
            if len(self.cache)>256:self.cache.popitem(last=False)
        low,high=prepared;point=np.asarray((px,py),dtype=float)
        lower=np.maximum(np.maximum(low-point,point-high),0.).max(axis=1)
        first=int(np.argmin(lower));a,b=points[first],points[first+1]
        upper,_=point_to_segment(px,py,a[0],a[1],b[0],b[1])
        # A millimetre is deliberately retained ONLY in the work selector.
        # At the bounded coordinate scale this dominates floating projection
        # roundoff. It can retain extra segments; it never changes a gate or
        # the exact scalar answer. Other scales take the original path.
        candidates=np.flatnonzero(lower<=upper+.001)
        best=float('inf');heading=0.
        for i in candidates:
            a,b=points[i],points[i+1]
            distance,direction=point_to_segment(px,py,a[0],a[1],b[0],b[1])
            if distance<best:best,heading=distance,direction
        self.scalar_segments+=len(candidates)+1;self.original_segments+=len(points)-1
        return best,heading


def enable(matcher):
    matcher._d_exact_native_projection=ExactSegmentProjection()
    return matcher._d_exact_native_projection


def nearest_native(matcher,center):
    projection=getattr(matcher,'_d_exact_native_projection',None)
    if projection is None:return original_nearest(matcher,center)
    x,y=center;rows=[]
    for link in matcher.links:
        if matcher.bbox_candidate(x,y,link['_bbox']):
            distance,heading=projection.closest(x,y,link);rows.append((distance,heading,link['idx']))
    return min(rows)if rows else None


# Clone only this D callable's namespace. Completed C code and its module
# globals remain unchanged, including callers in every other ROS process.
vehicle_observation=FunctionType(original_vehicle.__code__,
    dict(original_vehicle.__globals__,nearest_native=nearest_native),
    original_vehicle.__name__,original_vehicle.__defaults__,original_vehicle.__closure__)
vehicle_observation.__kwdefaults__=original_vehicle.__kwdefaults__
