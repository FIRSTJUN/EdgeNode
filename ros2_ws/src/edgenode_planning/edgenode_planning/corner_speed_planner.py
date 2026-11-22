"""Path-based lateral-acceleration limits and longitudinal braking envelope.

No ROS or vehicle commands. The legacy speed classifier remains available for
mode diagnostics; continuous physical limits replace its discrete speed values.
"""
import math
import json
from edgenode_planning.steering_geometry import preview as steering_preview, sample as sample_geometry
from bisect import bisect_right


def finite(value):
    try:
        return not isinstance(value, bool) and math.isfinite(value)
    except (TypeError, OverflowError):
        return False


class CornerSpeedPlanner:
    def __init__(self, lateral_accel=1.5, decel=1.5, preview=100.0,
                 response_time=1.0, buffer=5.0, spacing=1.0):
        self.lateral_accel, self.decel, self.preview = lateral_accel, decel, preview
        self.response_time, self.buffer, self.spacing = response_time, buffer, spacing

    def profile(self, points, start_arc, cap_kmh):
        values = (self.lateral_accel, self.decel, self.preview, self.response_time,
                  self.buffer, self.spacing, start_arc, cap_kmh)
        if (not all(finite(v) for v in values)
                or min(self.lateral_accel, self.decel, self.preview, self.spacing) <= 0
                or min(start_arc, cap_kmh, self.response_time, self.buffer) < 0
                or not isinstance(points, (list, tuple)) or len(points) < 2):
            return None
        clean, arcs = [], []
        for point in points:
            if (not isinstance(point, (list, tuple)) or len(point) != 3
                    or not all(finite(v) for v in point)):
                return None
            xy = tuple(float(v) for v in point[:2])
            if clean and xy == clean[-1]:
                continue
            arc = arcs[-1]+math.dist(clean[-1], xy) if clean else 0.0
            if not finite(arc): return None
            clean.append(xy); arcs.append(arc)
        if len(clean) < 2 or start_arc >= arcs[-1]: return None
        cap = cap_kmh/3.6
        # Preview covers even a full stop from the configured ceiling, including
        # response delay, braking buffer and curvature sample support.
        reaction = cap*self.response_time+self.buffer+2*self.spacing
        horizon = max(self.preview, cap*cap/(2*self.decel)+reaction)
        if not finite(horizon): return None
        end = min(arcs[-1], start_arc+horizon)
        # Include samples behind the start to estimate curvature at the vehicle.
        first = max(0.0, (math.floor(start_arc/self.spacing)-1)*self.spacing)
        count = math.floor((end-first)/self.spacing)+1
        if count > 10000: return None  # invalid extreme configuration, fail closed
        # Anchor to the route, not the moving vehicle: otherwise sample-phase
        # changes can produce artificial curvature and target-speed jumps.
        sample_arcs = [first+i*self.spacing for i in range(count)]
        if len(sample_arcs) < 3 and end > sample_arcs[-1]:
            sample_arcs.append(end)
        samples = []
        for arc in sample_arcs:
            i = min(len(clean)-2, max(0, bisect_right(arcs, arc)-1))
            t = (arc-arcs[i])/(arcs[i+1]-arcs[i])
            samples.append(tuple(a+t*(b-a) for a,b in zip(clean[i], clean[i+1])))
        if len(samples) < 3: return None
        envelope = cap
        max_kappa, limiting_distance, limiting_curve_speed = 0.0, 0.0, cap
        for i in range(1, len(samples)-1):
            a,b,c = samples[i-1:i+2]
            ab, bc, ac = math.dist(a,b), math.dist(b,c), math.dist(a,c)
            if min(ab,bc,ac) <= 1e-9:
                # A return to the same point is a reversal, not a straight road.
                if min(ab,bc) > 1e-9: return None
                continue
            cross = (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
            kappa = abs(2*cross/(ab*bc*ac))
            if not finite(kappa): return None
            # Collinear reversals have zero cross product but cannot be driven.
            if (b[0]-a[0])*(c[0]-b[0])+(b[1]-a[1])*(c[1]-b[1]) <= 0 and kappa < 1e-9:
                return None
            max_kappa = max(max_kappa, kappa)
            curve = min(cap, math.sqrt(self.lateral_accel/kappa)) if kappa > 1e-9 else cap
            distance = max(0.0, sample_arcs[i]-start_arc)
            # Account conservatively for response and curvature measurement span.
            braking_distance = max(0.0, distance-reaction)
            allowed = math.sqrt(curve*curve+2*self.decel*braking_distance)
            if allowed < envelope:
                envelope, limiting_distance, limiting_curve_speed = allowed, distance, curve
        return dict(target_speed_kmh=envelope*3.6, max_curvature=max_kappa,
                    limiting_distance_m=limiting_distance,
                    corner_speed_kmh=limiting_curve_speed*3.6,
                    preview_distance_m=end-start_arc)

    def plan(self, global_points, progress_arc, local_points, cap_kmh):
        global_result = self.profile(global_points, progress_arc, cap_kmh)
        local_result = self.profile(local_points, 0.0, cap_kmh)
        if global_result is None or local_result is None: return None
        result = dict(global_result)
        geometry=steering_preview(global_points,progress_arc,self.preview)
        local_road=sample_geometry(local_points,0.,self.preview,5.)
        result["steering_local_curvature_5m"]=max((abs(k) for a,k in local_road["samples"]),default=None) if local_road else None
        result["steering_geometry_json"]=json.dumps(geometry,allow_nan=False) if geometry else None
        # Actual published local geometry may differ slightly through resampling;
        # neither representation may authorize a speed above the other's envelope.
        result['target_speed_kmh'] = min(global_result['target_speed_kmh'],
                                         local_result['target_speed_kmh'])
        result['local_max_curvature'] = local_result['max_curvature']
        # Separate geometry proof for straight steering eligibility only. The
        # raw 1m braking envelope above remains authoritative and unchanged.
        classifier=CornerSpeedPlanner(self.lateral_accel,self.decel,self.preview,
                                      self.response_time,self.buffer,spacing=3.)
        straight_global=classifier.profile(global_points,progress_arc,cap_kmh)
        straight_local=classifier.profile(local_points,0.,cap_kmh)
        result.update(straight_global_curvature=straight_global['max_curvature'] if straight_global else None,
                      straight_local_curvature=straight_local['max_curvature'] if straight_local else None,
                      straight_support_m=max(0.,straight_global['preview_distance_m']-6.) if straight_global else None,
                      straight_curvature_spacing_m=3.)

        winner = local_result if local_result['target_speed_kmh'] < global_result['target_speed_kmh'] else global_result
        result.update(limiting_source=('cap' if result['target_speed_kmh'] >= cap_kmh-1e-9
                                       else 'local' if winner is local_result else 'global'),
                      limiting_path_distance_m=winner['limiting_distance_m'],
                      limiting_corner_speed_kmh=winner['corner_speed_kmh'],
                      global_target_speed_kmh=global_result['target_speed_kmh'],
                      local_target_speed_kmh=local_result['target_speed_kmh'],
                      global_max_curvature=global_result['max_curvature'])
        return result


class SpeedSlewLimiter:
    def __init__(self, acceleration=.8, deceleration=1.5):
        self.acceleration, self.deceleration = acceleration, deceleration
        self.reset()

    def reset(self):
        self.speed = 0.0
        self.time = None
        self.safety_override = False

    def limit(self, desired_kmh, now_ns):
        if (not all(finite(v) for v in (desired_kmh, now_ns, self.acceleration, self.deceleration))
                or desired_kmh < 0 or min(self.acceleration, self.deceleration) <= 0):
            self.reset()
            return 0.0
        if self.time is None or now_ns <= self.time or now_ns-self.time > 600_000_000:
            self.speed, self.time = 0.0, now_ns
            self.safety_override = False
            return 0.0
        dt = (now_ns-self.time)/1e9
        desired = desired_kmh/3.6
        ramp = min(self.speed+self.acceleration*dt,
                   max(desired, self.speed-self.deceleration*dt))
        # Abrupt route/cap changes and safety gates outrank comfortable deceleration.
        # Never smooth a speed above the geometry's hard braking envelope.
        self.safety_override = ramp > desired+1e-9
        self.speed, self.time = min(ramp, desired), now_ns
        return self.speed*3.6
