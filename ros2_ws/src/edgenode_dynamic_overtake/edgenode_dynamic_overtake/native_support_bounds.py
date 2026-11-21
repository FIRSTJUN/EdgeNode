"""D-only support arithmetic; original points, hull angles, floors and rules."""
import math
from types import FunctionType
import numpy as np
from edgenode_perception import lidar_obstacles as original
from . import _bounds_native

BASIS='ALL_ORIGINAL_POINT_SUPPORTS_NATIVE_V1'


def oriented_bounds(xy,min_extent_m=.05,*,native_geometry=False):
    if not native_geometry:return original.oriented_bounds(xy,min_extent_m,native_geometry=False)
    xy=np.asarray(xy,dtype=float)
    if xy.ndim!=2 or xy.shape[1]!=2 or not len(xy) or not np.isfinite(xy).all():
        raise ValueError('finite observed XY points required')
    center=xy.mean(axis=0);relative=xy-center
    hull=np.array(original._geometry_native.convex_hull(np.ascontiguousarray(relative,dtype=np.float64)))
    edges=np.roll(hull,-1,axis=0)-hull
    angles=np.unique(np.mod(np.arctan2(edges[:,1],edges[:,0]),math.pi/2))
    axes=np.array([((math.cos(a),-math.sin(a)),(math.sin(a),math.cos(a)))for a in angles])
    extrema=np.asarray(_bounds_native.ranges(np.ascontiguousarray(relative),axes))
    low,high=extrema[:,:2],extrema[:,2:]
    padding=np.maximum(0.,(min_extent_m-(high-low))/2)+1e-9
    low=low-padding;high=high+padding;areas=np.prod(high-low,axis=1)
    # Native projections can differ from BLAS by a few ulps. Re-evaluate
    # every numerically competing minimum with the ORIGINAL operation, so
    # floating-point ties keep the existing angle and exact winning box.
    scale=max(1.,float(np.max(np.abs(relative)))**2,float(np.max(areas)))
    tolerance=256*np.finfo(float).eps*scale
    contenders=np.flatnonzero(areas<=float(np.min(areas))+tolerance)
    if not np.isfinite(tolerance):contenders=np.arange(len(angles))
    for i in contenders:
        local=relative@axes[i];lo=local.min(axis=0);hi=local.max(axis=0)
        pad=np.maximum(0.,(min_extent_m-(hi-lo))/2)+1e-9
        low[i]=lo-pad;high[i]=hi+pad;areas[i]=float(np.prod(high[i]-low[i]))
    best=min(contenders,key=lambda i:(float(areas[i]),float(angles[i])))
    lo,hi=low[best],high[best]
    corners=np.array(((lo[0],lo[1]),(hi[0],lo[1]),(hi[0],hi[1]),(lo[0],hi[1])))@axes[best].T+center
    return tuple(tuple(float(v)for v in row)for row in corners)


def clipped_bounds(xy,corners,min_extent_m=.05):
    return _bounds_native.clip(np.ascontiguousarray(xy,dtype=np.float64),
        np.ascontiguousarray(corners,dtype=np.float64),float(min_extent_m))


def detector_variant(detector):
    namespace=dict(detector.__globals__,oriented_bounds=oriented_bounds,clipped_bounds=clipped_bounds)
    function=FunctionType(detector.__code__,namespace,detector.__name__,detector.__defaults__,detector.__closure__)
    function.__kwdefaults__=detector.__kwdefaults__
    return function
