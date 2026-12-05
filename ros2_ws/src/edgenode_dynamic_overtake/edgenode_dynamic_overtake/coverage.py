"""Measured raw LiDAR ray support; an empty object list is not free space."""
import math
import numpy as np

class RaySupport:
    def __init__(self,xyz,source_ns,*,azimuth_sorted=False):
        xyz=np.asarray(xyz,dtype=float)
        if xyz.ndim!=2 or xyz.shape[1]!=3 or type(source_ns)is not int or source_ns<=0:raise ValueError('finite XYZ source frame required')
        finite=np.isfinite(xyz).all(axis=1);self.source_ns=source_ns
        if azimuth_sorted:
            # The producer already filtered these immutable, hashed rows.
            # Fail closed on a malformed declaration instead of copying the
            # complete roof cloud merely to discard no points.
            if not finite.all():raise ValueError('declared finite ray rows are invalid')
        else:xyz=xyz[finite]
        azimuth=np.arctan2(xyz[:,1],xyz[:,0])
        if azimuth_sorted:
            if len(azimuth)>1 and np.any(azimuth[1:]<azimuth[:-1]):
                raise ValueError('declared ray azimuth order is invalid')
            self.xyz=xyz;self.azimuth=azimuth
        else:
            order=np.argsort(azimuth);self.xyz=xyz[order];self.azimuth=azimuth[order]
        self.ranges=np.sqrt(
            self.xyz[:,0]*self.xyz[:,0]+self.xyz[:,1]*self.xyz[:,1])
    def support(self,target_xy,*,now_ns,angular_tolerance_rad=.006,minimum_belt_z=-.9,maximum_belt_z=-.4):
        if not -.05<=(now_ns-self.source_ns)/1e9<=.6:return dict(proven=False,reason='RAW_RAY_SOURCE_STALE')
        distance=float(np.linalg.norm(target_xy))
        if distance<=0:return dict(proven=False,reason='INVALID_RAY_TARGET')
        azimuth=math.atan2(target_xy[1],target_xy[0]);indices=[]
        for turn in (-2*math.pi,0.,2*math.pi):
            lo,hi=np.searchsorted(self.azimuth,(azimuth-angular_tolerance_rad+turn,azimuth+angular_tolerance_rad+turn));indices.extend(range(lo,hi))
        index=np.asarray(indices,dtype=int);index=index[self.ranges[index]>=distance+1.]
        z=self.xyz[index,2]*distance/self.ranges[index]
        good=index[(z>=minimum_belt_z)&(z<=maximum_belt_z)]
        return dict(proven=len(good)>=2,reason='MEASURED_BODY_BELT_RAY_SUPPORT' if len(good)>=2 else 'BODY_BELT_RAY_SUPPORT_UNPROVEN',ray_count=len(good),target_sensor_xy=list(map(float,target_xy)),minimum_endpoint_range_m=float(self.ranges[good].min()) if len(good) else None)
    def support_many(self,targets_xy,*,now_ns,angular_tolerance_rad=.006,
            minimum_belt_z=-.9,maximum_belt_z=-.4):
        """Evaluate one immutable ray epoch for many targets exactly once.

        The scalar predicate above remains the contract. This method uses the
        same ``searchsorted`` windows and comparisons, but concatenates their
        small ragged index sets so range, projected-Z, count and minimum
        reductions run in one NumPy pass.
        """
        raw=tuple(targets_xy)
        if not raw:return []
        targets=np.asarray(raw,dtype=float)
        if targets.ndim!=2 or targets.shape[1]!=2:
            raise ValueError('2D ray targets required')
        if not -.05<=(now_ns-self.source_ns)/1e9<=.6:
            return [dict(proven=False,reason='RAW_RAY_SOURCE_STALE')
                    for _ in raw]
        distances=np.linalg.norm(targets,axis=1)
        results=[None]*len(raw)
        invalid=np.flatnonzero(distances<=0.)
        for index in invalid:
            results[int(index)]=dict(
                proven=False,reason='INVALID_RAY_TARGET')
        active=np.flatnonzero(~(distances<=0.))
        owners=[];ray_indices=[]
        if len(active):
            azimuth=np.arctan2(targets[active,1],targets[active,0])
            for turn in (-2*math.pi,0.,2*math.pi):
                lower=np.searchsorted(self.azimuth,
                    azimuth-angular_tolerance_rad+turn)
                upper=np.searchsorted(self.azimuth,
                    azimuth+angular_tolerance_rad+turn)
                for owner,lo,hi in zip(active,lower,upper):
                    if hi<=lo:continue
                    ray_indices.append(np.arange(lo,hi,dtype=int))
                    owners.append(np.full(hi-lo,owner,dtype=int))
        counts=np.zeros(len(raw),dtype=int)
        minimum=np.full(len(raw),np.inf,dtype=float)
        if ray_indices:
            ray_index=np.concatenate(ray_indices)
            owner_index=np.concatenate(owners)
            far=self.ranges[ray_index]>=distances[owner_index]+1.
            ray_index=ray_index[far];owner_index=owner_index[far]
            if len(ray_index):
                z=(self.xyz[ray_index,2]*distances[owner_index]
                   /self.ranges[ray_index])
                good=(z>=minimum_belt_z)&(z<=maximum_belt_z)
                good_rays=ray_index[good];good_owners=owner_index[good]
                if len(good_rays):
                    counts=np.bincount(good_owners,minlength=len(raw))
                    np.minimum.at(minimum,good_owners,
                        self.ranges[good_rays])
        for index in active:
            count=int(counts[index]);proven=count>=2
            results[int(index)]=dict(proven=proven,
                reason=('MEASURED_BODY_BELT_RAY_SUPPORT' if proven else
                        'BODY_BELT_RAY_SUPPORT_UNPROVEN'),
                ray_count=count,
                target_sensor_xy=list(map(float,targets[index])),
                minimum_endpoint_range_m=(float(minimum[index])
                    if math.isfinite(minimum[index]) else None))
        return results
    def rear_strip(self,rear_m,lateral_m,*,now_ns,width_m=2.12):
        rows=[]
        for x in np.arange(-rear_m,-1.99,2.):
            for y in (lateral_m-width_m/2,lateral_m,lateral_m+width_m/2):rows.append(self.support((x-1.19,y),now_ns=now_ns))
        return dict(proven=bool(rows) and all(r['proven'] for r in rows),rear_m=rear_m,lateral_m=lateral_m,targets=len(rows),supported_targets=sum(r['proven'] for r in rows),missing_targets=[r for r in rows if not r['proven']])
