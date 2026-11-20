"""Same complete Perception detector with exact radius-forest connectivity.

An isolated function namespace changes only cKDTree.query_pairs in D's roof
process. Ground fitting, all input points, counts, bounds, tiling, transforms
and status clocks are the completed Perception implementation unchanged.
"""
from types import FunctionType
import numpy as np
from scipy.spatial import cKDTree
from edgenode_perception import lidar_obstacles
from . import _radius_native

class ForestKDTree:
    def __init__(self,points,*args,**kwargs):
        self.points=np.ascontiguousarray(points,dtype=np.float64)
        self.tree=cKDTree(self.points,*args,**kwargs)
    def __getattr__(self,name):return getattr(self.tree,name)
    def query_pairs(self,r,*,output_type='set',**kwargs):
        if self.points.ndim!=2 or self.points.shape[1]!=3 or kwargs or output_type!='ndarray':
            raise ValueError('D exact forest expects unmodified 3D Euclidean radius detector')
        return np.asarray(_radius_native.radius_forest(self.points,r),dtype=np.int64).reshape((-1,2))

_namespace=dict(lidar_obstacles.detect_clusters.__globals__,cKDTree=ForestKDTree)
detect_clusters=FunctionType(lidar_obstacles.detect_clusters.__code__,_namespace,'detect_clusters',lidar_obstacles.detect_clusters.__defaults__,lidar_obstacles.detect_clusters.__closure__)
detect_clusters.__kwdefaults__=lidar_obstacles.detect_clusters.__kwdefaults__
