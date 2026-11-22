"""Additional speed reduction from measured tracking risk; never grants motion."""
import math


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def tracking_errors(points, pose, nearest_segment):
    """Use Pure Pursuit's chosen segment; never choose a different path target."""
    try:
        a, b = points[nearest_segment:nearest_segment+2]
        x, y, yaw = pose
        dx, dy = b[0]-a[0], b[1]-a[1]
        length = math.hypot(dx, dy)
        if length <= 1e-9 or not all(finite(v) for v in (x,y,yaw,dx,dy)):
            return None
        cte = (dx*(y-a[1])-dy*(x-a[0]))/length
        heading = yaw-math.atan2(dy,dx)
        heading = math.atan2(math.sin(heading),math.cos(heading))
        return dict(cte_m=cte, heading_error_deg=math.degrees(heading))
    except (ValueError,TypeError,IndexError):
        return None


class TrackingSpeedGuard:
    def __init__(self, cte_soft_m=.3, cte_stop_m=1.5, cte_release_m=.2,
                 heading_soft_deg=8., heading_stop_deg=35., heading_release_deg=5.,
                 saturation_on_ratio=1.0, saturation_off_ratio=.85, saturation_factor=.8,
                 confirm_sec=.25, release_sec=.75, recovery_accel_mps2=.8, timeout_sec=.6):
        self.config = dict(cte_soft_m=cte_soft_m, cte_stop_m=cte_stop_m, cte_release_m=cte_release_m,
            heading_soft_deg=heading_soft_deg, heading_stop_deg=heading_stop_deg,
            heading_release_deg=heading_release_deg, saturation_on_ratio=saturation_on_ratio,
            saturation_off_ratio=saturation_off_ratio, saturation_factor=saturation_factor,
            confirm_sec=confirm_sec, release_sec=release_sec,
            recovery_accel_mps2=recovery_accel_mps2, timeout_sec=timeout_sec)
        self.reset()

    def reset(self):
        self.active = False
        self.risk_since = None
        self.clear_since = None
        self.last_time = None
        self.last_target = None
        self.factor = 1.
        self.recovering = False

    def valid(self):
        c = self.config
        return (all(finite(v) for v in c.values())
            and 0 <= c['cte_release_m'] < c['cte_soft_m'] < c['cte_stop_m']
            and 0 <= c['heading_release_deg'] < c['heading_soft_deg'] < c['heading_stop_deg'] <= 180
            and 0 < c['saturation_off_ratio'] < c['saturation_on_ratio'] <= 1.
            and 0 < c['saturation_factor'] < 1.
            and min(c['confirm_sec'],c['release_sec']) >= 0
            and min(c['recovery_accel_mps2'],c['timeout_sec']) > 0)

    def limit(self, target_kmh, cte_m, heading_error_deg, steering_utilization, now_s):
        result = dict(requested_speed_kmh=target_kmh, target_speed_kmh=0., factor=0.,
            cte_m=cte_m, heading_error_deg=heading_error_deg,
            steering_utilization=steering_utilization, active=False, reason='TRACKING_INPUT_INVALID')
        if (not self.valid() or not all(finite(v) for v in
                (target_kmh,cte_m,heading_error_deg,steering_utilization,now_s))
                or min(target_kmh,steering_utilization) < 0):
            self.reset()
            return result
        c = self.config
        if self.last_time is not None and not 0 <= now_s-self.last_time <= c['timeout_sec']+1e-6:
            self.reset()
            self.last_time, self.last_target = now_s, 0.
            self.recovering = True
            return dict(result,reason='TRACKING_TIME_DISCONTINUITY')
        dt = 0. if self.last_time is None else now_s-self.last_time
        self.last_time = now_s
        if target_kmh <= .05:
            # No risk state or recovery ramp can turn an upstream stop into GO.
            self.reset()
            return dict(result, target_speed_kmh=target_kmh, reason='UPSTREAM_STOP')
        cte, heading = abs(cte_m), abs(heading_error_deg)
        critical = cte >= c['cte_stop_m'] or heading >= c['heading_stop_deg']
        risk = cte > c['cte_soft_m'] or heading > c['heading_soft_deg'] or steering_utilization >= c['saturation_on_ratio']
        clear = (cte <= c['cte_release_m'] and heading <= c['heading_release_deg']
                 and steering_utilization <= c['saturation_off_ratio'])
        reason = 'TRACKING_NOMINAL'
        if critical:
            self.active, self.factor, self.recovering = True, 0., True
            self.clear_since = None
            reason = 'TRACKING_CRITICAL_STOP'
        elif risk:
            self.clear_since = None
            if self.risk_since is None:
                self.risk_since = now_s
            if self.active or now_s-self.risk_since >= c['confirm_sec']:
                self.active = True
                cte_factor = min(1.,max(0.,(c['cte_stop_m']-cte)/(c['cte_stop_m']-c['cte_soft_m'])))
                heading_factor = min(1.,max(0.,(c['heading_stop_deg']-heading)/(c['heading_stop_deg']-c['heading_soft_deg'])))
                sat_factor = (c['saturation_factor']/max(1.,steering_utilization/c['saturation_on_ratio'])
                              if steering_utilization >= c['saturation_on_ratio'] else 1.)
                self.factor = min(cte_factor,heading_factor,sat_factor)
                self.recovering = True
                reason = 'TRACKING_RISK_LIMIT'
            else:
                reason = 'TRACKING_RISK_CONFIRMING'
        elif self.active:
            self.risk_since = None
            if clear:
                if self.clear_since is None:
                    self.clear_since = now_s
                if now_s-self.clear_since >= c['release_sec']:
                    self.active, self.factor = False, 1.
                    reason = 'TRACKING_RECOVERY'
                else:
                    reason = 'TRACKING_CLEAR_CONFIRMING'
            else:
                self.clear_since = None
                reason = 'TRACKING_HYSTERESIS_HOLD'
        else:
            self.risk_since = None
            self.factor = 1.
        allowed = min(target_kmh,target_kmh*self.factor)
        if self.recovering and self.last_target is not None and allowed > self.last_target:
            allowed = min(allowed,self.last_target+c['recovery_accel_mps2']*dt*3.6)
            if allowed >= target_kmh-1e-9 and not self.active:
                self.recovering = False
        if self.recovering and not self.active and allowed < target_kmh-1e-9:
            reason = 'TRACKING_RECOVERY_RAMP'
        self.last_target = allowed
        return dict(result,target_speed_kmh=allowed, factor=self.factor,
                    active=self.active, recovering=self.recovering,reason=reason)
