"""Optional bounded earlier stop target. Missing camera evidence never cancels MGeo."""
from dataclasses import dataclass
import json
import math


def number(x):
    try:return isinstance(x,(int,float)) and not isinstance(x,bool) and math.isfinite(x)
    except OverflowError:return False


@dataclass
class CrosswalkCorrectionConfig:
    enabled: bool = False
    activation_distance_m: float = 40.
    consistency_tolerance_m: float = 2.
    min_score: float = .80
    max_age_sec: float = .5


class CrosswalkStopCorrection:
    def __init__(self):
        self.config=CrosswalkCorrectionConfig();self.payload=None;self.received=None
        self.raw_detected=None;self.raw_distance=None

    def observe(self,raw,now):
        try:self.payload=json.loads(raw) if isinstance(raw,str) else raw
        except (ValueError,TypeError):self.payload=None
        self.received=now

    def observe_detected(self,value,now):self.raw_detected=(bool(value),now)
    def observe_distance(self,value,now):self.raw_distance=(float(value) if number(value) else None,now)

    def diagnostics(self,now):
        p=self.payload if isinstance(self.payload,dict) else {}
        stamp=p.get('source_stamp_ns');timeout=self.config.max_age_sec
        fresh=(number(timeout) and timeout>0 and isinstance(stamp,int) and not isinstance(stamp,bool)
            and stamp>0 and self.received is not None and 0<=now-stamp<=timeout*1e9 and 0<=now-self.received<=timeout*1e9)
        distance=p.get('distance_m')
        return dict(mgeo_stopline_distance=None,mgeo_stop_distance=None,
            crosswalk_detected=fresh and p.get('detected') is True,
            crosswalk_stable=fresh and p.get('stable') is True,
            crosswalk_distance=distance if fresh and number(distance) and distance>0 else None,
            crosswalk_score=p.get('score') if number(p.get('score')) else None,
            crosswalk_source_stamp_ns=stamp if isinstance(stamp,int) else None,
            crosswalk_distance_method=p.get('distance_method'),crosswalk_fresh=fresh,
            stop_distance_source='MGEO_FALLBACK',final_stop_distance=None,
            crosswalk_correction_reason='NO_ACTIVE_RED_STOPLINE')

    def apply(self,*,now,state,red_confirmed,reference_distance,front_offset,buffer):
        d=self.diagnostics(now);base=reference_distance-front_offset-buffer
        d.update(mgeo_stopline_distance=reference_distance,mgeo_stop_distance=base,final_stop_distance=base)
        def fallback(reason):return dict(d,crosswalk_correction_reason=reason)
        c=self.config;p=self.payload if isinstance(self.payload,dict) else {}
        if c.enabled is not True:return fallback('CROSSWALK_DISABLED')
        if state!='RED' or not red_confirmed:return fallback('NOT_CONFIRMED_RED')
        if not number(c.activation_distance_m) or c.activation_distance_m<=0 or not number(c.consistency_tolerance_m) or c.consistency_tolerance_m<0 or not number(c.min_score) or not 0<c.min_score<=1:return fallback('INVALID_CROSSWALK_CONFIG')
        if reference_distance>c.activation_distance_m:return fallback('OUTSIDE_CROSSWALK_ACTIVATION')
        if not d['crosswalk_fresh']:return fallback('CROSSWALK_MISSING_OR_STALE')
        if not d['crosswalk_detected']:return fallback('CROSSWALK_NOT_DETECTED')
        if not d['crosswalk_stable']:return fallback('CROSSWALK_NOT_STABLE')
        if p.get('schema')!=1 or p.get('source_topic')!='/camera/image/compressed' or p.get('frame_id')!='Camera-1' or p.get('image_size')!=[640,480]:return fallback('CROSSWALK_CAMERA_BINDING_MISMATCH')
        if d['crosswalk_score'] is None or d['crosswalk_score']<c.min_score:return fallback('CROSSWALK_SCORE_TOO_LOW')
        camera=d['crosswalk_distance']
        if camera is None:return fallback('CROSSWALK_DISTANCE_INVALID')
        if abs(camera-reference_distance)>c.consistency_tolerance_m:return fallback('CAMERA_MGEO_DISTANCE_MISMATCH')
        target=max(0.,camera-front_offset-buffer)
        if target>=base:return fallback('CAMERA_TARGET_NOT_EARLIER')
        return dict(d,stop_distance_source='CROSSWALK_CORRECTED',final_stop_distance=min(base,target),
            crosswalk_correction_reason='CONSISTENT_EARLIER_CAMERA_TARGET')
