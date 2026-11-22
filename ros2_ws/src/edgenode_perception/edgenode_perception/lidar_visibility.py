"""Configured LiDAR optical field/range clipping; no inference of empty rays."""
import numpy as np


def in_sensor_view(cells, evidence, plane):
    model=evidence['lidar_model'];transform=np.asarray(evidence['base_from_lidar'],float)
    result=np.ones(len(cells),bool)
    normal=np.asarray(plane['normal']);offset=plane['offset_m']
    for dx,dy in ((0,0),(0,1),(1,0),(1,1)):
        xy=(cells+np.array([dx,dy]))*.5
        z=-(xy@normal[:2]+offset)/normal[2]
        base=np.c_[xy,z]
        sensor=(base-transform[:3,3])@transform[:3,:3]
        distance=np.linalg.norm(sensor,axis=1);yaw=np.degrees(np.arctan2(sensor[:,1],sensor[:,0]))
        pitch=np.degrees(np.arctan2(sensor[:,2],np.linalg.norm(sensor[:,:2],axis=1)))
        lo,hi=model['horizontal_fov_deg'];vlo,vhi=model['vertical_fov_deg']
        angle=((yaw>=lo)&(yaw<=hi)) if lo<=hi else ((yaw>=lo)|(yaw<=hi))
        margin=evidence['range_error_bound_m']
        result &= angle & (pitch>=vlo)&(pitch<=vhi)&(distance>=model['min_range_m']+margin)&(distance<=model['max_effective_range_m']-margin)
    return result
