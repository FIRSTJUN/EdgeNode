"""D filter with the same predicates, points and order as the C reference.

Apply cheap independent predicates together before computing radial distance.
The configuration, inclusive/strict boundaries and scalar point values stay
unchanged. Only this process's cloned detector namespace uses the variant.
"""
from types import FunctionType
import numpy as np

BASIS='EXACT_ORIGINAL_POINT_PREDICATES_ROI_FIRST_V1'


def filter_points(points,config,*,keep_ground=False):
    xyz=np.asarray(points,dtype=float)
    if xyz.size==0:return np.empty((0,3),dtype=float)
    if xyz.ndim!=2 or xyz.shape[1]!=3:
        raise ValueError('Expected an N x 3 XYZ array')
    x,y,z=xyz[:,0],xyz[:,1],xyz[:,2]
    keep=(np.isfinite(x)&np.isfinite(y)&np.isfinite(z)
          &(x>=config.roi_min_x)&(x<=config.roi_max_x)
          &(y>=config.roi_min_y)&(y<=config.roi_max_y))
    if config.obstacle_height_filter_enabled:keep&=z<=config.obstacle_max_z_m
    if not keep_ground:keep&=z>config.ground_z_threshold
    keep&=~((x>config.self_mask_min_x)&(x<config.self_mask_max_x)
            &(np.abs(y)<config.self_mask_half_width_y))
    xyz=xyz[keep]
    return xyz[np.hypot(xyz[:,0],xyz[:,1])>=config.near_origin_radius_m]


def detector_variant(detector):
    function=FunctionType(detector.__code__,dict(detector.__globals__,filter_points=filter_points),
                          detector.__name__,detector.__defaults__,detector.__closure__)
    function.__kwdefaults__=detector.__kwdefaults__
    return function
