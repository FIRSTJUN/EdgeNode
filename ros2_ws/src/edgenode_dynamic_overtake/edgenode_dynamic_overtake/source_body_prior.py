"""Fully observed SAME-source body priors, without filtered-centre lag.

Only original view fits already associated to this current moving track may
own ancillary pieces. Dimensions are unchanged, no expansion is permitted,
and the prior must contain all of the track's current raw support. This does
not modify the KF, predicted occupancy, raw collision solids or old memory.
"""
import math

from shapely.geometry import Polygon

from .traffic import rectangle


def observed_body_priors(value, track):
    source=value.get('source_stamp_ns')
    if (not value.get('ready') or type(source) is not int or
            value.get('observation_scene',{}).get('source_ns')!=source or
            track.get('observed_ns')!=source or track.get('state_source_ns')!=source or
            not track.get('usable') or track.get('missed') or
            track.get('motion')!='MOVING' or not track.get('road_motion_conditioned')):
        return []
    support=[Polygon(piece) for piece in track.get('source_footprints_raw',[])]
    if not support or any(not p.is_valid or p.is_empty for p in support):return []
    output=[]
    for model in value.get('observation_models',[]):
        if (model.get('reason')!='D_EGO_VIEW_CONSISTENT_PASSENGER_FACE_PRIOR' or
                model.get('raw_support_owner')!=track.get('id') or
                model.get('observed_position_axes')!=2 or
                model.get('unobserved_position_intervals')!=0 or
                model.get('stationary_hypothesis') or
                model.get('length_prior_m')!=track.get('vehicle_length_model_m') or
                model.get('width_prior_m')!=track.get('vehicle_width_model_m')):
            continue
        center=model.get('fitted_center_xy');yaw=model.get('native_heading_rad')
        length=model.get('length_prior_m');width=model.get('width_prior_m')
        if (center is None or len(center)!=2 or yaw is None or
                not all(math.isfinite(v) for v in (*center,yaw,length,width)) or
                min(length,width)<=0):continue
        body=Polygon(rectangle(center,yaw,length,width))
        if all(body.covers(part) for part in support):
            output.append((body,dict(basis='SAME_SOURCE_FULLY_OBSERVED_BODY_PRIOR_V1',
                source_ns=source,track_id=track['id'],center_xy=list(center),heading_rad=yaw,
                all_current_raw_support_contained=True,observed_position_axes=2,
                length_m=length,width_m=width,prior_expansion_m=0.)))
    return output
