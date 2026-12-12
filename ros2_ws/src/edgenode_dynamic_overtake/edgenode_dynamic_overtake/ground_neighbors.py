"""D 선택적 지면 seed 검색. 원본점·seed 순서·평면 적합과 임계값 보존."""
import math
from types import FunctionType
import weakref
import numpy as np
from scipy.spatial import cKDTree
from edgenode_perception import lidar_obstacles as original
from . import _ground_native

BASIS='ALL_ORIGINAL_GROUND_SEEDS_EXACT_RADIUS_V1'


# ``detect_clusters`` reuses one immutable ground array for every component
# and tile in a frame.  The old bounded seed gate nevertheless scanned all
# ground rows for each call (91 scans of 27k rows in the measured rear view).
# Keep only the latest frame's stable x-order.  Candidate indices are sorted
# back into original row order before any unchanged radius/plane predicate.
_ground_range_index=(None,None,None)


def bounded_ground_indices(ground,low,high):
    ground=np.asarray(ground)
    if (ground.ndim!=2 or ground.shape[1]<2 or
            not np.isfinite(ground[:,:2]).all() or
            not np.isfinite(low).all() or not np.isfinite(high).all()):
        return np.flatnonzero(np.all(
            (ground[:,:2]>=low)&(ground[:,:2]<=high),axis=1))
    global _ground_range_index
    reference,order,x_values=_ground_range_index
    if reference is None or reference() is not ground:
        order=np.argsort(ground[:,0],kind='stable')
        x_values=ground[order,0]
        reference=weakref.ref(ground)
        _ground_range_index=(reference,order,x_values)
    start=np.searchsorted(x_values,low[0],side='left')
    finish=np.searchsorted(x_values,high[0],side='right')
    candidates=order[start:finish]
    y=ground[candidates,1]
    candidates=candidates[(y>=low[1])&(y<=high[1])]
    return np.sort(candidates,kind='stable')


def seed_indices(selected,ground,radius):
    xy=np.ascontiguousarray(selected[:,:2],dtype=np.float64)
    seeds=np.ascontiguousarray(ground[:,:2],dtype=np.float64)
    supported=(1e-6<=radius<=1e4 and np.isfinite(xy).all() and np.isfinite(seeds).all()
               and np.max(np.abs(xy),initial=0.)<=1e4 and np.max(np.abs(seeds),initial=0.)<=1e4)
    if not supported:
        distances=cKDTree(xy).query(seeds,k=1,distance_upper_bound=np.nextafter(radius,math.inf))[0]
        return np.flatnonzero(distances<=radius)
    mask=np.asarray(_ground_native.membership(xy,seeds,radius),dtype=np.int8)
    boundary=np.flatnonzero(mask<0)
    if len(boundary):
        distances=cKDTree(xy).query(seeds[boundary],k=1,distance_upper_bound=np.nextafter(radius,math.inf))[0]
        mask[boundary]=(distances<=radius).astype(np.int8)
    return np.flatnonzero(mask==1)


def seeded_ground(selected,ground,tree,config):
    radius=config.ground_plane_neighbor_m
    low=np.nextafter(np.min(selected[:,:2],axis=0)-radius,-math.inf)
    high=np.nextafter(np.max(selected[:,:2],axis=0)+radius,math.inf)
    possible=ground[bounded_ground_indices(ground,low,high)]
    near=seed_indices(selected,possible,radius)
    if len(near)<config.ground_plane_min_seed_points:return False
    seeds=possible[near];combined=np.concatenate((selected,seeds))
    weights=np.r_[np.full(len(selected),1/math.sqrt(len(selected))),
                  np.full(len(seeds),1/math.sqrt(len(seeds)))]
    design=np.c_[combined[:,:2],np.ones(len(combined))]
    coefficient,_,rank,_=np.linalg.lstsq(design*weights[:,None],combined[:,2]*weights,rcond=None)
    if rank<3 or np.linalg.norm(coefficient[:2])>config.ground_plane_max_slope:return False
    return bool(np.max(np.abs(combined[:,2]-design@coefficient))<=config.ground_plane_tolerance_m)


def detector_variant(detector):
    function=FunctionType(detector.__code__,dict(detector.__globals__,_seeded_ground=seeded_ground),
                          detector.__name__,detector.__defaults__,detector.__closure__)
    function.__kwdefaults__=detector.__kwdefaults__
    return function
