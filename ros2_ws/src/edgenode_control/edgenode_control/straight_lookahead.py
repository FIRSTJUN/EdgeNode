"""Conservative, straight-only arc preview extension; never filters steering."""
import math
from edgenode_control.path_feasibility import near_curvature


def finite(value):
    try:
        return isinstance(value,(int,float)) and not isinstance(value,bool) and math.isfinite(value)
    except OverflowError:
        return False


class StraightLookahead:
    """Unknown geometry falls back to baseline, corners release immediately.

    Only entry is smoothed. No straight-mode state is carried into a curve or
    safety stop. Distances metres, speed km/h, curvature 1/m, timestamps ROS ns.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.since=None
        self.previous_ns=None
        self.distance=None
        self.mode='BASELINE'
        self.reason='RESET'
        self.curvature_source='RAW_1M'

    def update(self, base, speed_kmh, profile, receive_ns, now_ns, frame,
               path_error_m, heading_error_deg, *, enabled=False,
               minimum_m=3.5, maximum_m=10., preview_sec=.8,
               curvature_limit=.002, entry_sec=1., growth_mps=1., absolute_max_m=10., use_spatial_curvature=False, use_near_curvature=False):
        evaluated_source="NEAR_5M" if use_near_curvature is True else "SPATIAL_3M" if use_spatial_curvature is True else "RAW_1M"
        def fallback(reason):
            self.reset()
            self.curvature_source=evaluated_source
            self.reason=reason
            return base
        values=(base,speed_kmh,now_ns,path_error_m,heading_error_deg,minimum_m,
                maximum_m,preview_sec,curvature_limit,entry_sec,growth_mps,absolute_max_m)
        if enabled is not True:
            return fallback('DISABLED_OR_ZERO_TARGET')
        if (not all(finite(v) for v in values) or base<=0 or speed_kmh<0
                or not 0<minimum_m<=maximum_m
                or min(preview_sec,curvature_limit,entry_sec,growth_mps,absolute_max_m)<=0):
            return fallback('INVALID_INPUT_OR_CONFIG')
        if not 0<=path_error_m<=.25 or not 0<=heading_error_deg<=3.:
            return fallback('POSE_ERROR_ABOVE_STRAIGHT_GATE')
        if not isinstance(profile,dict) or profile.get('status')!='VALID':
            return fallback('PROFILE_UNAVAILABLE_OR_INVALID')
        if profile.get('frame_id')!=frame or not frame:
            return fallback('PROFILE_FRAME_MISMATCH')
        source=profile.get('stamp_ns')
        required=('global_max_curvature','local_max_curvature','preview_distance_m','progress_arc_m')
        if (not finite(source) or not finite(receive_ns)
                or not 0 <= (now_ns-source)/1e9 < .6
                or not 0 <= (now_ns-receive_ns)/1e9 < .6):
            return fallback('PROFILE_STALE_OR_CLOCK_MISMATCH')
        if not all(finite(profile.get(k)) and profile[k]>=0 for k in required):
            return fallback('PROFILE_GEOMETRY_INVALID')
        candidate=max(base,min(maximum_m,absolute_max_m,max(minimum_m,speed_kmh/3.6*preview_sec)))
        # At 50 km/h require >=56.7 m verified straight support. The Planning
        # profile normally examines 100 m, releasing well before a sharp corner.
        guard=max(20.,speed_kmh/3.6*3.+candidate+5.)
        global_k,local_k,support=(profile['global_max_curvature'],profile['local_max_curvature'],profile['preview_distance_m'])
        if use_near_curvature is True:
            age=(now_ns-source)/1e9
            near=near_curvature(profile,guard,speed_kmh/3.6*age+.75*age*age)
            local=profile.get('steering_local_curvature_5m')
            if near is None or not finite(local) or local<0:
                return fallback('NEAR_CURVATURE_UNAVAILABLE')
            global_k,local_k,support=near,local,guard
            self.curvature_source='NEAR_5M'
        elif use_spatial_curvature is True:
            keys=('straight_global_curvature','straight_local_curvature','straight_support_m')
            if not all(finite(profile.get(k)) and profile[k]>=0 for k in keys):
                return fallback('SPATIAL_CURVATURE_UNAVAILABLE')
            if profile.get('straight_curvature_spacing_m')!=3.:
                return fallback('SPATIAL_CURVATURE_UNSUPPORTED')
            global_k,local_k,support=(profile[k] for k in keys)
            self.curvature_source='SPATIAL_3M'
        else:
            self.curvature_source='RAW_1M'
        if max(global_k,local_k)>=curvature_limit:
            return fallback('CURVATURE_ABOVE_STRAIGHT_GATE')
        if support<guard:
            return fallback('INSUFFICIENT_STRAIGHT_PREVIEW')
        if self.previous_ns is None or not 0 < now_ns-self.previous_ns < 600_000_000:
            self.since=now_ns
            self.distance=base
            dt=0.
        else:
            dt=(now_ns-self.previous_ns)/1e9
        self.previous_ns=now_ns
        if now_ns-self.since < entry_sec*1e9:
            self.mode='ARMING'
            self.reason='ENTRY_STABILITY_WAIT'
            self.distance=base
        else:
            self.distance=max(base,min(candidate,self.distance+growth_mps*dt))
            self.mode='STRAIGHT'
            self.reason='EXTENDED' if self.distance>base+1e-9 else 'ALREADY_AT_BASELINE_CAP'
        return self.distance
