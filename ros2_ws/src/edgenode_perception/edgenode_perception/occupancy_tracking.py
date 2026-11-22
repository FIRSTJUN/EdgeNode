"""Time-aligned ego-compensated obstacle tracking; uncertainty is never zeroed."""
from collections import deque
import math
import numpy as np
from scipy.optimize import linear_sum_assignment
from .person_fusion import fit_velocity


from edgenode_planning.odometry_alignment import aligned_pose

class CompensatedTracker:
    def __init__(self):
        self.tracks={};self.next_id=1;self.last_stamp=None

    def update(self, objects, ego, stamp, model=None):
        if self.last_stamp is not None and stamp<=self.last_stamp:raise ValueError('NON_MONOTONIC_STAMP')
        model=model or {};c,s=math.cos(ego[2]),math.sin(ego[2]);rotation=np.array([[c,-s],[s,c]])
        observations=[]
        for obj in objects:
            base=np.asarray(obj['center'][:2]);xy=rotation@base+ego[:2];distance=float(np.linalg.norm(base))
            calibrated=all(k in model for k in ('range_error_bound_m','localization_xy_error_bound_m','localization_yaw_error_bound_rad','size_error_bound_m','velocity_error_bound_mps'))
            error=(model['range_error_bound_m']+model['localization_xy_error_bound_m']+distance*model['localization_yaw_error_bound_rad']+model.get('scan_motion_bound_m',0.)) if calibrated else None
            observations.append(dict(xy=xy,base=base,object=obj,error=error,distance=distance))
        ids=[k for k,t in self.tracks.items() if stamp-t['stamp']<=.5];matched={};ambiguous=set()
        if ids and observations:
            cost=np.empty((len(ids),len(observations)))
            for i,key in enumerate(ids):
                t=self.tracks[key];dt=stamp-t['stamp']
                prediction=t['xy']+np.asarray(t.get('velocity',[0.,0.]))*dt
                for j,o in enumerate(observations):cost[i,j]=np.linalg.norm(prediction-o['xy'])
            rows,cols=linear_sum_assignment(cost)
            for i,j in zip(rows,cols):
                if cost[i,j]>1.5:continue
                alternatives=np.r_[np.delete(cost[i,:],j),np.delete(cost[:,j],i)]
                if np.any(alternatives<=cost[i,j]+.25):ambiguous.add(j)
                matched[j]=ids[i]
        current={};records=[]
        for j,o in enumerate(observations):
            key=matched.get(j)
            old=self.tracks.get(key) if key is not None else None
            if key is None:key=self.next_id;self.next_id+=1
            history=old['history'] if old else deque(maxlen=60)
            error_history=old['errors'] if old else deque(maxlen=60)
            shape_changed=old is not None and np.max(abs(np.asarray(o['object']['size'])-old['size']))>max(.1,2*model.get('size_error_bound_m',.25))
            gap=old is not None and stamp-old['stamp']>.25
            reason='AMBIGUOUS_ASSOCIATION' if j in ambiguous else 'OCCLUSION_OR_SHAPE_CHANGE' if shape_changed else 'TRACK_GAP' if gap else ''
            if reason:history=deque(maxlen=60);error_history=deque(maxlen=60)
            history.append((stamp,*o['xy']))
            error_history.append(o['error'])
            fit=fit_velocity(history);velocity=fit.get('map_velocity_mps',[0.,0.])
            motion='UNKNOWN';upper=None;lower=None
            if fit.get('valid') and fit.get('span_s',0)>=1. and len(history)>=6 and not reason:
                values=np.asarray(history);times=values[:,0]-values[:,0].mean();denom=float(np.sum(times*times))
                noise=max(fit.get('residual_m',0),max((x or 0.) for x in error_history))
                statistical=3*noise/max(math.sqrt(denom),1e-9)
                bound=statistical+model.get('velocity_error_bound_mps',0.)
                upper=float(np.linalg.norm(velocity)+bound);lower=max(0.,float(np.linalg.norm(velocity)-bound))
                motion=('STATIC_VERIFIED' if o['error'] is not None else 'STATIC_CANDIDATE') if upper<=.05 else ('MOVING' if o['error'] is not None else 'MOVING_CANDIDATE') if lower>.05 else 'UNKNOWN'
                fit.update(speed_upper_mps=upper,speed_lower_mps=lower,velocity_uncertainty_mps=bound)
            relative=None;ego_velocity=None
            if old:
                dt=stamp-old['stamp']
                relative=((o['base']-old['base'])/dt).tolist()
                ego_velocity=((np.asarray(ego[:2])-old['ego'][:2])/dt).tolist()
            obj=o['object'];size_bound=model.get('size_error_bound_m');center_error=o['error']
            radius=obj['radius']+(size_bound or 0.)
            rec=dict(id=key,observed_map_xy_m=o['xy'].tolist(),observed_base_xy_m=o['base'].tolist(),
                range_m=o['distance'],surface_distance_lower_m=max(0.,o['distance']-radius-center_error) if center_error is not None else None,
                observed_size_m=obj['size'],size_is_observed_extent=True,size_error_bound_m=size_bound,
                radius_m=radius,uncertainty_m=center_error if center_error is not None else .6,
                measurement_uncertainty_valid=center_error is not None,relative_velocity_base_mps=relative,
                uncertainty_source='REFERENCE_BOUNDS' if center_error is not None else 'UNVERIFIED_FALLBACK_NOT_APPROVABLE',
                ego_velocity_map_mps=ego_velocity,map_velocity_mps=velocity,
                motion_candidate=fit,motion_classification=motion,association_reason=reason or 'UNIQUE_ASSOCIATION',
                ego_motion_compensation='PER_SCAN_MAP_POSE',age_s=0.,visible=True,pedestrian=False,
                measurement_valid=False,velocity_valid=False,simple_measurement_valid=False)
            records.append(rec);current[key]=dict(xy=o['xy'],base=o['base'],stamp=stamp,ego=np.asarray(ego),size=np.asarray(obj['size']),
                history=history,errors=error_history,velocity=velocity,record=rec)
        for key in ids:
            if key in current:continue
            old=self.tracks[key];rec=dict(old['record'],age_s=stamp-old['stamp'],visible=False,
                motion_classification='UNKNOWN',simple_measurement_valid=False,association_reason='NOT_OBSERVED_THIS_SCAN')
            records.append(rec);current[key]=old
        if len(records)>64:raise ValueError('OCCUPANCY_TRACK_BUDGET')
        self.tracks=current;self.last_stamp=stamp
        return records
