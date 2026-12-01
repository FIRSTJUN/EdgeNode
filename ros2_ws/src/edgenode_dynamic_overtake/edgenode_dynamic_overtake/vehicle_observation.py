"""D-only visible-face inference consistent with the actual sensor viewpoint.

Prediction may disambiguate occlusion, but cannot select the opposite visible
face of the same passenger rectangle. All original collision pieces survive.
"""
import numpy as np
import math
from dataclasses import dataclass
from .exact_native_projection import vehicle_observation as original_observation,nearest_native
from edgenode_dynamic_tracking.kinematics import Observation
from .fixed_sensor_calibration import sensor_profiles

_VIEW_OFFSETS=tuple(p['offset_x_m'] for p in sensor_profiles().values())
_PASSENGER_SUPPORT_TOLERANCE_M=.6

@dataclass(frozen=True)
class PartialVehicleObservation(Observation):
    point_axes: tuple = ()
    interval_axes: tuple = ()

def vehicle_observation(observation,ego,matcher,**kwargs):
    maximum_fitted_native_distance_m=kwargs.pop(
        'maximum_fitted_native_distance_m',2.2)
    if (isinstance(maximum_fitted_native_distance_m,bool) or
            not isinstance(maximum_fitted_native_distance_m,(int,float)) or
            not math.isfinite(maximum_fitted_native_distance_m) or
            not 1.0<=maximum_fitted_native_distance_m<=2.2):
        raise ValueError('fitted vehicle native distance must be in [1.0, 2.2] m')
    requested_length=float(kwargs.get('length_m',4.93))
    requested_width=float(kwargs.get('width_m',2.12))
    fitted,model=original_observation(observation,ego,matcher,**kwargs)
    if fitted is None:return fitted,model
    # The generic C observer can enlarge its model to any raw component span.
    # F's integrated tracker is explicitly a passenger-vehicle tracker.  A
    # source support that cannot fit the same unchanged +0.6 m body tolerance
    # already used by joint_surface_support must remain a raw/static collision
    # solid instead of becoming an indefinitely growing UNKNOWN vehicle.
    if (fitted.model_length_m>requested_length+
            _PASSENGER_SUPPORT_TOLERANCE_M or
            fitted.model_width_m>requested_width+
            _PASSENGER_SUPPORT_TOLERANCE_M):
        model.update(reason='D_RAW_SUPPORT_EXCEEDS_PASSENGER_BODY',
            fitted_length_m=float(fitted.model_length_m),
            fitted_width_m=float(fitted.model_width_m),
            maximum_length_m=requested_length+
                _PASSENGER_SUPPORT_TOLERANCE_M,
            maximum_width_m=requested_width+
                _PASSENGER_SUPPORT_TOLERANCE_M,
            passenger_support_tolerance_m=
                _PASSENGER_SUPPORT_TOLERANCE_M,
            raw_collision_solids_unchanged=True)
        return None,model
    native=nearest_native(matcher,observation.center_xy);yaw=math.radians(native[1]);forward=np.array((math.cos(yaw),math.sin(yaw)));left=np.array((-forward[1],forward[0]))
    vertices=np.asarray([p for piece in observation.footprints for p in piece]);eye=np.asarray(ego[:2]);center=np.asarray(fitted.center_xy).copy();constraints=[]
    # A merged patch may originate in either fixed LiDAR. A face point is
    # inferred only when BOTH physical origins support the same visible side.
    # The rear axle is not a LiDAR origin, especially when passing a car nose.
    if len(ego)>=3 and math.isfinite(ego[2]):
        direction=np.array((math.cos(ego[2]),math.sin(ego[2])))
        eyes=[eye+offset*direction for offset in _VIEW_OFFSETS]
    else:
        # Unknown heading cannot prove which face is visible.
        eyes=None
    points=[];intervals=[];prediction=None
    candidates=kwargs.get('predicted_centers',())
    if candidates:
        supported=[]
        for candidate in candidates:
            delta=vertices-np.asarray(candidate)
            if (np.max(np.abs(delta@forward))<=fitted.model_length_m/2+.3
                    and np.max(np.abs(delta@left))<=fitted.model_width_m/2+.3):
                supported.append(np.asarray(candidate))
        # A partial surface cannot choose between two supported prior cars.
        if len(supported)==1:prediction=supported[0]
    spans=[float(np.ptp(vertices@axis)) for axis in (forward,left)]
    for i,(name,axis,size) in enumerate([('longitudinal',forward,fitted.model_length_m),('lateral',left,fitted.model_width_m)]):
        values=vertices@axis;lo,hi=float(values.min()),float(values.max());span=hi-lo;view=float(eye@axis)
        views=[float(p@axis) for p in eyes] if eyes is not None else [-math.inf,math.inf]
        # A long side patch does not measure the car's front/rear face.
        # Only a thin patch normal to this axis supports a visible-face point.
        # Full transverse support also identifies an end-facing patch. A
        # 1.8m rear patch must not switch by half a car length just because
        # its longitudinal span becomes centimetres wider than its width.
        transverse_size=fitted.model_width_m if i==0 else fitted.model_length_m
        thin=span<=.5*size and (span<=spans[1-i] or spans[1-i]>=.8*transverse_size)
        if span>=.8*size:chosen=(lo+hi)/2;kind='FULL_SPAN_MIDPOINT';points.append(tuple(axis))
        elif thin and max(views)<lo-.25:chosen=lo+size/2;kind='LOW_VISIBLE_FACE';points.append(tuple(axis))
        elif thin and min(views)>hi+.25:chosen=hi-size/2;kind='HIGH_VISIBLE_FACE';points.append(tuple(axis))
        else:
            low,high=hi-size/2,lo+size/2
            chosen=(low+high)/2 if prediction is None else max(low,min(high,float(prediction@axis)))
            kind='VISIBLE_SUPPORT_INTERVAL';intervals.append((tuple(axis),low,high))
        center+=(chosen-float(center@axis))*axis;constraints.append(dict(axis=name,kind=kind,observed_bounds=[lo,hi],ego_projection=view,sensor_origin_projections=views if eyes is not None else None))
    corrected=PartialVehicleObservation(tuple(map(float,center)),fitted.footprints,fitted.surface_center_xy,fitted.model_length_m,fitted.model_width_m,tuple(points),tuple(intervals))
    fitted_native=nearest_native(matcher,corrected.center_xy)
    if (fitted_native is None or
            fitted_native[0]>maximum_fitted_native_distance_m):
        model.update(
            reason='D_INFERRED_VEHICLE_CENTER_HAS_NO_NATIVE_TRAFFIC_SUPPORT',
            fitted_center_xy=corrected.center_xy,
            maximum_fitted_native_distance_m=
                maximum_fitted_native_distance_m,
            fitted_native_distance_m=(None if fitted_native is None else
                float(fitted_native[0])),
            raw_collision_solids_unchanged=True)
        return None,model
    model.update(base_reason=model['reason'],reason='D_EGO_VIEW_CONSISTENT_PASSENGER_FACE_PRIOR',view_constraints=constraints,view_correction_m=float(np.linalg.norm(center-np.asarray(fitted.center_xy))),fitted_center_xy=corrected.center_xy,raw_collision_solids_unchanged=True,observed_position_axes=len(points),unobserved_position_intervals=len(intervals),native_heading_rad=yaw)
    return corrected,model
