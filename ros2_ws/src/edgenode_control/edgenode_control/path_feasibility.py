"""Configured-model feasibility and bounded steering preview; no ROS writes."""
import json,math


def finite(v):
    try:return isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v)
    except OverflowError:return False


def evidence(profile, key):
    try:
        raw=json.loads(profile['steering_geometry_json'])
        if raw['schema']!=1:return None
        d=raw[key];spacing={'fine':1.,'spatial':3.,'road':5.}[key]
        samples=d['samples']
        if (d['spacing_m']!=spacing or not finite(d['start_m']) or not finite(d['end_m'])
                or not 0<=d['start_m']<d['end_m'] or not 1<=len(samples)<=512):return None
        previous=None
        for a,k in samples:
            if not finite(a) or not finite(k) or not d['start_m']<=a<=d['end_m']:return None
            if previous is not None and abs(a-previous-spacing)>1e-5:return None
            previous=a
        if abs(samples[0][0]-d['start_m'])>spacing or abs(samples[-1][0]-d['end_m'])>1e-5:return None
        return d
    except (KeyError,ValueError,TypeError,OverflowError):return None


def near_curvature(profile, guard_m, advance_m=0.):
    d=evidence(profile,'road');arc=profile.get('progress_arc_m')
    if d is None or not all(finite(v) and v>=0 for v in (arc,guard_m,advance_m)):return None
    # Include 5m sample support at the forward edge. Unknown end = baseline.
    start=arc;end=arc+advance_m+guard_m+5.
    if start<d['start_m'] or end>d['end_m']:return None
    kk=[abs(k) for a,k in d['samples'] if start-5.<=a<=end]
    return max(kk) if kk else None


def assess(profile, speed_kmh, wheelbase_m, max_wheel_angle_rad, max_normalized,
           *, now_ns, receive_ns, frame):
    unknown=dict(status='UNKNOWN',reason='GEOMETRY_OR_MODEL_UNAVAILABLE')
    if (not isinstance(profile,dict) or profile.get('status')!='VALID' or profile.get('frame_id')!=frame
            or not frame or not all(finite(v) for v in (speed_kmh,wheelbase_m,max_wheel_angle_rad,max_normalized,now_ns,receive_ns))
            or not 0<=speed_kmh<=200 or wheelbase_m<=0 or not 0<max_wheel_angle_rad<math.pi/2
            or not 0<max_normalized<=1):return unknown
    stamp=profile.get('stamp_ns')
    if not finite(stamp) or not 0<=(now_ns-stamp)/1e9<.6 or not 0<=(now_ns-receive_ns)/1e9<.6:return unknown
    d=evidence(profile,'fine');arc=profile.get('progress_arc_m')
    if d is None or not finite(arc) or arc<d['start_m']:return unknown
    v=speed_kmh/3.6
    horizon=max(5.,v+v*v/(2*1.5)+5.)
    limit=math.tan(max_normalized*max_wheel_angle_rad)/wheelbase_m
    advance=v*(now_ns-stamp)/1e9
    peaks=[(a,k) for a,k in d['samples'] if arc<=a<=arc+advance+horizon and abs(k)>limit]
    # Require two adjacent 1m samples with the same turn sign. A single
    # digitization spike is reported by raw curvature but cannot trip this guard.
    pairs=[(a,k) for (a,k),(b,l) in zip(peaks,peaks[1:]) if b-a<=1.00001 and k*l>0]
    if pairs:
        a,k=pairs[0]
        return dict(status='INFEASIBLE',reason='CONFIGURED_STEERING_CURVATURE_LIMIT',
                    distance_m=max(0.,a-arc),arc_m=a,curvature=abs(k),limit=limit,horizon_m=horizon)
    if arc+advance+horizon>d['end_m']:return unknown
    return dict(status='FEASIBLE',reason='NO_SUSTAINED_LIMIT_WITHIN_STOP_PREVIEW',limit=limit,horizon_m=horizon)
