"""Experimental D view: source-time tracks in reported Ego velocity units.

Original C/source fields are retained in the input. This is a derived view,
never a timestamp update. Forecasts preserve the original current/source-age
uncertainty and add measured conversion uncertainty. Acceleration margins keep
their configured values; no Gaussian clipping or obstacle removal is used.
"""
import math
import numpy as np
from .kinematic_time import (
    BASIS,INDEPENDENT_INCREMENTS,SHARED_ENDPOINTS,LEGACY_LONG_WINDOW,
    LONG_WINDOW,
    LOW_SPEED_CONTINUATION,LOW_SPEED_CONTINUATION_MAX_AGE_NS,
    LOW_SPEED_CONTINUATION_MAX_SPEED_MPS,LONG_PRECISION_MIN_NS,
    LONG_PRECISION_MAX_NS,ORIGINAL_LONG_FORECAST_MIN_NS,
    ORIGINAL_LONG_FORECAST_MAX_NS,SHORT_FORECAST_MIN_NS,
    SHORT_FORECAST_MAX_NS)
from .ellipse_envelope import contain_shifted
from .motion_time_confidence import BASIS as MOTION_CONFIDENCE_BASIS


def reported_time_view(value):
    evidence=value.get('kinematic_time')
    if (not value.get('ready') or not isinstance(evidence,dict) or
            evidence.get('basis')!=BASIS or
            evidence.get('last_source_ns')!=value.get('source_stamp_ns')):
        return None
    rate=evidence.get('rate');std=evidence.get('rate_std')
    if (not isinstance(rate,(float,int))or not isinstance(std,(float,int))or
            not math.isfinite(rate)or not math.isfinite(std)or
            not .2<=rate<=2. or not 0.<=std<=.15):
        return None
    model=evidence.get('uncertainty_model',INDEPENDENT_INCREMENTS)
    if model not in (INDEPENDENT_INCREMENTS,SHARED_ENDPOINTS,
                     LEGACY_LONG_WINDOW,LONG_WINDOW):return None
    continuation=evidence.get('low_speed_continuation')
    anchor=None
    if continuation is not None:
        anchor=evidence.get('continuation_anchor_evidence')
        if (model!=LONG_WINDOW or not isinstance(continuation,dict) or
                continuation.get('basis')!=LOW_SPEED_CONTINUATION or
                not isinstance(anchor,dict) or
                anchor.get('low_speed_continuation') is not None or
                'recovery_validation_sources' in evidence or
                continuation.get('current_source_ns')!=value.get('source_stamp_ns') or
                type(continuation.get('anchor_source_ns'))is not int or
                continuation['anchor_source_ns']>=value['source_stamp_ns'] or
                type(continuation.get('age_s'))not in (int,float) or
                not math.isfinite(continuation['age_s']) or
                not 0.<continuation['age_s']<=LOW_SPEED_CONTINUATION_MAX_AGE_NS/1e9 or
                continuation.get('maximum_age_s')!=LOW_SPEED_CONTINUATION_MAX_AGE_NS/1e9 or
                type(continuation.get('reported_speed_mps'))not in (int,float) or
                not math.isfinite(continuation['reported_speed_mps']) or
                not 0.<=continuation['reported_speed_mps']<=LOW_SPEED_CONTINUATION_MAX_SPEED_MPS or
                continuation.get('maximum_reported_speed_mps')!=LOW_SPEED_CONTINUATION_MAX_SPEED_MPS or
                evidence.get('reported_ego_speed_mps_at_source')!=continuation['reported_speed_mps'] or
                evidence.get('rate')!=anchor.get('rate') or
                evidence.get('rate_std')!=.15 or
                continuation.get('native_measurement_reused') is not False or
                continuation.get('rate_carried_without_reestimation') is not True or
                continuation.get('present_rate_std_raised_to_original_limit') is not True or
                continuation.get('original_source_timestamps_unchanged') is not True):return None
        bracket=continuation.get('current_source_bracket_ns')
        if (not isinstance(bracket,(list,tuple)) or len(bracket)!=2 or
                any(type(source)is not int for source in bracket) or
                not bracket[0]<=value['source_stamp_ns']<=bracket[1]):return None
        anchor_value=dict(ready=True,
            source_stamp_ns=continuation['anchor_source_ns'],
            kinematic_time=anchor,tracks=[])
        if reported_time_view(anchor_value) is None:return None
        for name in ('future_rate_std','legacy_increment_scatter_std',
                     'phase_time_bound_s','observed_rate_change_per_source_s'):
            current=evidence.get(name);original=anchor.get(name)
            if (type(current)not in (int,float) or type(original)not in (int,float)
                    or not math.isfinite(current) or current<original):return None
    future_std=std;extra={}
    if model in (SHARED_ENDPOINTS,LEGACY_LONG_WINDOW,LONG_WINDOW):
        keys=('future_rate_std','legacy_increment_scatter_std','phase_time_bound_s','observed_rate_change_per_source_s')
        if any(type(evidence.get(k))not in (int,float)or not math.isfinite(evidence[k])or evidence[k]<0 for k in keys):return None
        future_std=evidence['future_rate_std']
        if future_std<max(std,evidence['legacy_increment_scatter_std']):return None
        extra={k:evidence[k]for k in keys}
        extra['uncertainty_model']=model
    forecast_floors=[]
    if model in (LEGACY_LONG_WINDOW,LONG_WINDOW):
        short=evidence.get('short_window_forecast_floor')
        original_long=(evidence.get('original_long_window_forecast_floor')
                       if model==LONG_WINDOW else None)
        forecast_floors=([original_long] if model==LONG_WINDOW else [])+[short]
        for floor in forecast_floors:
            if (not isinstance(floor,dict)or floor.get('basis')!=BASIS or
                    floor.get('uncertainty_model')!=SHARED_ENDPOINTS or
                    any(type(floor.get(k))not in(int,float)or
                        not math.isfinite(floor[k])or floor[k]<0
                        for k in ('rate','rate_std','future_rate_std',
                                  'legacy_increment_scatter_std',
                                  'phase_time_bound_s',
                                  'observed_rate_change_per_source_s'))or
                    not .2<=floor['rate']<=2. or
                    floor['future_rate_std']<max(
                        floor['rate_std'],floor['legacy_increment_scatter_std'])or
                    future_std<floor['future_rate_std']*
                        (rate/floor['rate'])**2):return None
        if continuation is None:
            primary_min=(LONG_PRECISION_MIN_NS if model==LONG_WINDOW
                         else ORIGINAL_LONG_FORECAST_MIN_NS)
            primary_max=(LONG_PRECISION_MAX_NS if model==LONG_WINDOW
                         else ORIGINAL_LONG_FORECAST_MAX_NS)
            if (type(evidence.get('first_source_ns'))is not int or
                    not primary_min<=value['source_stamp_ns']-
                        evidence['first_source_ns']<=primary_max or
                    (model==LONG_WINDOW and (
                        original_long.get('last_source_ns')!=
                            value.get('source_stamp_ns')or
                        type(original_long.get('first_source_ns'))is not int or
                        not ORIGINAL_LONG_FORECAST_MIN_NS<=
                            value['source_stamp_ns']-
                            original_long['first_source_ns']<=
                            ORIGINAL_LONG_FORECAST_MAX_NS))or
                    short.get('last_source_ns')!=value.get('source_stamp_ns')or
                    type(short.get('first_source_ns'))is not int or
                    not SHORT_FORECAST_MIN_NS<=
                        value['source_stamp_ns']-short['first_source_ns']<=
                        SHORT_FORECAST_MAX_NS):return None
        elif (model!=LONG_WINDOW or
              original_long!=anchor.get('original_long_window_forecast_floor')or
              short!=anchor.get('short_window_forecast_floor')):
            return None
        if original_long is not None:
            extra['original_long_window_forecast_floor']=dict(original_long)
        extra['short_window_forecast_floor']=dict(short)
    if continuation is not None:
        extra['low_speed_continuation']=dict(continuation)
    tracks=[]
    for raw in value.get('tracks',[]):
        velocity=np.asarray(raw['velocity_xy_mps'],dtype=float)
        covariance=np.asarray(raw['covariance'],dtype=float)
        if (velocity.shape!=(2,)or covariance.shape!=(4,4)or
                not np.isfinite(velocity).all()or not np.isfinite(covariance).all()):
            return None
        transform=np.diag([1.,1.,1./rate,1./rate])
        converted=transform@covariance@transform.T
        sensitivity=np.array([0.,0.,-velocity[0]/rate**2,-velocity[1]/rate**2])
        converted+=future_std**2*np.outer(sensitivity,sensitivity)
        for floor in forecast_floors:
            old_rate=floor['rate'];old_transform=np.diag([1.,1.,1./old_rate,1./old_rate])
            old_sensitivity=np.r_[0.,0.,-velocity/old_rate**2]
            old_covariance=old_transform@covariance@old_transform.T
            old_covariance+=floor['future_rate_std']**2*np.outer(old_sensitivity,old_sensitivity)
            shift=np.r_[0.,0.,velocity/old_rate-velocity/rate]
            converted=contain_shifted(converted,old_covariance,shift)
        track=dict(raw,velocity_xy_mps=(velocity/rate).tolist(),covariance=converted.tolist(),
                   d_source_motion=dict(velocity_xy_mps=raw['velocity_xy_mps'],
                                        covariance=raw['covariance'],rate=rate,
                                        rate_std=std,basis=BASIS,**extra),
                   d_velocity_basis='EGO_REPORTED_SPEED_TIME_UNITS')
        sigma=raw.get('motion_sigma_mps')
        if (type(sigma) in (float,int) and math.isfinite(sigma) and
                sigma>=0.):
            track['motion_sigma_mps']=math.hypot(sigma/rate,float(np.linalg.norm(velocity))*future_std/rate**2)
            # Preserve the original source-clock identity uncertainty even
            # when the stricter physical-motion fit is temporarily absent.
            # This value is never the reported-time motion gate below; Phase
            # F may only use it to retain an already-proved, same-ID native-
            # lane longitudinal recovery token.  Lateral/ENTRY admission
            # continues to use the converted uncertainty and all live gates.
            track['d_source_motion']['motion_sigma_source_mps']=sigma
        confidence=raw.get('reported_motion_confidence')
        if confidence is not None:
            numbers=('motion_sigma_mps','position_sigma_mps','clock_time_error_speed_bound_mps','position_measurement_variance','kinematic_span_s','source_span_s','position_regression_denominator_s2')
            if (not isinstance(confidence,dict)or confidence.get('basis')!=MOTION_CONFIDENCE_BASIS or
                    confidence.get('last_source_ns')!=value.get('source_stamp_ns')or
                    raw.get('observed_ns')!=value.get('source_stamp_ns')or raw.get('missed')is not False or
                    any(type(confidence.get(k))not in (float,int)or not math.isfinite(confidence[k])or confidence[k]<0 for k in numbers)or
                    type(confidence.get('sources'))is not int or confidence['sources']<5 or
                    confidence['source_span_s']<.4 or confidence['kinematic_span_s']<=0 or
                    confidence['position_measurement_variance']<=0 or confidence['position_sigma_mps']<=0 or
                    confidence['position_regression_denominator_s2']<=0 or
                    confidence['position_sigma_mps']<math.sqrt(confidence['position_measurement_variance']/confidence['position_regression_denominator_s2'])or
                    confidence.get('original_measurement_floor_retained')is not True or confidence.get('source_clock_unchanged')is not True or confidence.get('actor_input_used')is not False or
                    abs(confidence['motion_sigma_mps']-confidence['position_sigma_mps']-confidence['clock_time_error_speed_bound_mps'])>1e-12):return None
            sources=confidence.get('original_sources')
            if (not isinstance(sources,list)or len(sources)!=confidence['sources']or
                    any(type(s)is not int or s<=0 for s in sources)or
                    any(b<=a for a,b in zip(sources,sources[1:]))or
                    sources[0]!=confidence.get('first_source_ns')or sources[-1]!=value['source_stamp_ns']):return None
            # Track.motion_sigma measures past displacement confidence, not
            # future KF velocity variance. Its own original observation times
            # must be converted together. Forecast covariance above/below is
            # unchanged and retains the independent-scatter/phase/drift floor.
            track['motion_sigma_mps']=confidence['motion_sigma_mps']
            track['d_motion_sigma_basis']=MOTION_CONFIDENCE_BASIS
        track['speed_mps']=float(np.linalg.norm(velocity)/rate)
        ego=value.get('ego_source_pose');ego_speed=evidence.get('reported_ego_speed_mps_at_source')
        if ego is not None and isinstance(ego_speed,(float,int))and math.isfinite(ego_speed):
            pose,_source_speed=ego
            forward=np.array((math.cos(pose[2]),math.sin(pose[2])))
            left=np.array((-forward[1],forward[0]));relative=velocity/rate-ego_speed*forward
            track.update(relative_velocity_xy_mps=relative.tolist(),
                         relative_forward_mps=float(relative@forward),
                         relative_left_mps=float(relative@left))
        tracks.append(track)
    return dict(value,tracks=tracks,d_motion_time_basis=BASIS,
                original_source_stamps_unchanged=True)


def projected_moments(track,seconds,source_age,acceleration_std,lateral_std):
    """Reported-time future, original source-time past; fully correlated Q.

    At seconds=0, mean/uncertainty exactly match the existing source-age
    projection. At rate=1,std=0 all times match the original model. Rate
    uncertainty inflates velocity and future displacement; the past motion
    v_source*source_age is independent of the unit conversion.
    """
    original=track['d_source_motion'];rate=original['rate'];std=original['rate_std']
    velocity=np.asarray(original['velocity_xy_mps']);t=seconds;age=source_age
    center=np.asarray(track['center_xy'])+velocity*(age+t/rate)
    H=np.array(((1.,0.,age+t/rate,0.),(0.,1.,0.,age+t/rate)))
    yaw=track['heading_rad'];forward=np.array((math.cos(yaw),math.sin(yaw)))
    left=np.array((-forward[1],forward[0]))
    lateral=lateral_std if track.get('road_motion_conditioned',False)else acceleration_std
    process=acceleration_std**2*np.outer(forward,forward)+lateral**2*np.outer(left,left)
    future_std=original.get('future_rate_std',std)
    lower_rate=max(.2,rate-2*future_std)
    coefficient=age**2/2+age*t/lower_rate+t**2/2
    covariance=H@np.asarray(original['covariance'])@H.T+coefficient**2*process
    clock_coefficient=future_std*t/rate**2
    if t>0 and original.get('uncertainty_model') in (
            SHARED_ENDPOINTS,LEGACY_LONG_WINDOW,LONG_WINDOW):
        # Phase and observed drift are correlated clock errors. Add their
        # magnitudes before squaring, rather than assuming independence.
        clock_coefficient+=(2*original['phase_time_bound_s']+
                            .5*original['observed_rate_change_per_source_s']*(t/lower_rate)**2)/rate
    covariance+=clock_coefficient**2*np.outer(velocity,velocity)
    # Retain at least the old POSITION uncertainty in every direction. The
    # original covariance remains in source units in the raw snapshot; this
    # geometric floor prevents time conversion from narrowing its old ellipse.
    elapsed=age+t
    legacy_H=np.array(((1.,0.,elapsed,0.),(0.,1.,0.,elapsed)))
    legacy=legacy_H@np.asarray(original['covariance'])@legacy_H.T+(elapsed**2/2)**2*process
    deficit=float(np.linalg.eigvalsh(legacy-covariance).max())
    if deficit>0:covariance+=np.eye(2)*deficit
    if original.get('uncertainty_model') in (LEGACY_LONG_WINDOW,LONG_WINDOW):
        names=(('original_long_window_forecast_floor',
                'short_window_forecast_floor')
               if original.get('uncertainty_model')==LONG_WINDOW
               else ('short_window_forecast_floor',))
        for name in names:
            floor=original[name]
            old_original=dict(original,**floor)
            old_original.pop('original_long_window_forecast_floor',None)
            old_original.pop('short_window_forecast_floor',None)
            old_center,old_covariance=projected_moments(
                dict(track,d_source_motion=old_original),seconds,source_age,
                acceleration_std,lateral_std)
            covariance=contain_shifted(
                covariance,old_covariance,old_center-center)
    return center,covariance
