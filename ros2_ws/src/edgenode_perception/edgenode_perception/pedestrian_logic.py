"""Experimental offline geometry. SI units, map frame; no actuator interface."""
from dataclasses import dataclass
import math
import numpy as np


@dataclass
class Track:
    id: int
    x: float
    y: float
    radius: float
    seen: float
    vx: float = 0.
    vy: float = 0.
    pedestrian: bool = False
    uncertainty: float = .6
    hits: int = 1


def clusters(points, *, ground_z=-1.3, epsilon=.6, minimum=4, max_range=45., self_bounds=(-2.8,2.8,-1.3,1.3), max_z=3., audit=None, occupied_voxels=None, component_points=None):
    """Voxel connected components after configured flat-ground/self-box removal.

    Input MUST already be in base_link. Flat ground is a provisional model only.
    Bound input work; report overflow at the adapter rather than truncate silently.
    """
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    if len(p) > 120000:
        raise ValueError('POINT_BUDGET_EXCEEDED')
    p = p[np.isfinite(p).all(axis=1)]
    xmin,xmax,ymin,ymax=self_bounds
    p = p[(p[:, 2] > ground_z) & (p[:, 2] < max_z) &
          (np.linalg.norm(p[:, :2], axis=1) < max_range) &
          ~((p[:,0]>xmin)&(p[:,0]<xmax)&(p[:,1]>ymin)&(p[:,1]<ymax))]
    if audit is not None:
        audit["cluster_input_points"] = len(p)
        audit["component_support"] = []
    cells = {}
    for point in p:
        key = tuple(np.floor(point / epsilon).astype(int))
        cells.setdefault(key, []).append(point)
    if occupied_voxels is not None:
        occupied_voxels.extend(cells)
    result = []
    while cells:
        key, values = cells.popitem()
        pending = [key]
        while pending:
            a, b, c = pending.pop()
            for i in range(a-1, a+2):
                for j in range(b-1, b+2):
                    for k in range(c-1, c+2):
                        more = cells.pop((i, j, k), None)
                        if more is not None:
                            values.extend(more)
                            pending.append((i, j, k))
        if audit is not None:
            audit["component_support"].append(len(values))
        if len(values) >= minimum:
            q = np.asarray(values)
            if component_points is not None:
                component_points.append(q)
            center = (q.min(axis=0) + q.max(axis=0)) / 2
            size = np.ptp(q, axis=0)
            result.append(dict(center=center.tolist(), size=size.tolist(),
                               radius=max(.35, float(np.linalg.norm(size[:2])/2))))
    return result


class Tracker:
    def __init__(self):
        self.tracks = []
        self.next_id = 1
        self.last_stamp = None

    def update(self, detections, stamp):
        if not math.isfinite(stamp) or (self.last_stamp is not None and stamp <= self.last_stamp):
            raise ValueError('NON_MONOTONIC_STAMP')
        self.last_stamp = stamp
        unmatched = {t.id: t for t in self.tracks if stamp-t.seen < 2.}
        updated = []
        for x, y, radius, pedestrian in detections:
            choices = [t for t in unmatched.values()
                       if math.hypot(x-t.x-t.vx*(stamp-t.seen), y-t.y-t.vy*(stamp-t.seen)) < 1.5]
            if choices:
                t = min(choices, key=lambda t: math.hypot(x-t.x, y-t.y))
                unmatched.pop(t.id)
                dt = stamp-t.seen
                vx, vy = (x-t.x)/dt, (y-t.y)/dt
                # Implausible associations remain uncertain obstacles.
                plausible = math.hypot(vx, vy) <= 5.
                updated.append(Track(t.id, x, y, radius, stamp,
                                     vx if plausible else 0., vy if plausible else 0.,
                                     pedestrian and plausible, .35 if plausible and t.hits >= 2 else 1., t.hits+1))
            else:
                updated.append(Track(self.next_id, x, y, radius, stamp,
                                     pedestrian=pedestrian))
                self.next_id += 1
        self.tracks = updated + list(unmatched.values())
        return self.tracks


def projection(point, path):
    best = (math.inf, 0.)
    arc = 0.
    for a, b in zip(path, path[1:]):
        dx, dy = b[0]-a[0], b[1]-a[1]
        length = math.hypot(dx, dy)
        if length < 1e-6:
            continue
        u = max(0., min(1., ((point[0]-a[0])*dx+(point[1]-a[1])*dy)/length**2))
        distance = math.hypot(point[0]-a[0]-u*dx, point[1]-a[1]-u*dy)
        if distance < best[0]:
            best = distance, arc+u*length
        arc += length
    return best


class SafetyGate:
    """Shadow cap only. Clear dwell requires fresh data and no retained hazard."""
    def __init__(self):
        self.hold = True
        self.clear_since = None

    def evaluate(self, tracks, path, ego, speed, planning_speed, now, *, fresh,
                 braking_decel=None, latency=.5, width=1.9, margin=.8):
        valid = (len(path) >= 2 and all(math.isfinite(v) for p in path for v in p)
                 and all(math.isfinite(v) for v in (*ego, speed, planning_speed, now))
                 and speed >= 0 and planning_speed >= 0)
        hazards = []
        ego_arc = projection(ego, path)[1] if valid else 0.
        for t in tracks if valid else []:
            # Enlarge reachability for direction changes and unobserved frames.
            age = max(0., now-t.seen)
            for step in range(31):
                dt = step*.2
                lateral, arc = projection((t.x+t.vx*(age+dt), t.y+t.vy*(age+dt)), path)
                gap = arc-ego_arc-2.8-t.radius-margin
                envelope = width/2+t.radius+margin+t.uncertainty+age*2.+dt*.25
                if lateral <= envelope and gap >= -2.8-t.radius-margin:
                    arrival = max(0., gap)/max(speed, .1)
                    # Static hazards anywhere in stopping preview; moving crossings
                    # use overlapping arrival windows, with conservative uncertainty.
                    stop_preview = speed*latency + speed**2/(2*(braking_decel or 1.)) + 5.
                    if (step == 0 and gap <= stop_preview) or abs(arrival-dt) <= 1.5:
                        hazards.append(dict(id=t.id, distance_m=max(0., gap), ttc_s=dt if step else arrival))
                        break
        verified = braking_decel is not None and math.isfinite(braking_decel) and braking_decel > 0
        reason = 'CLEAR'
        cap = planning_speed
        if not fresh or not valid or not verified:
            reason = 'STALE_OR_INVALID_INPUT' if not fresh or not valid else 'BRAKING_UNVERIFIED'
            cap = 0.
        elif hazards:
            reason = 'COLLISION_RISK'
            gap = min(h['distance_m'] for h in hazards)
            a = braking_decel
            cap = min(cap, max(0., -a*latency+math.sqrt((a*latency)**2+2*a*gap)))
            if min(h['ttc_s'] for h in hazards) < 2. or gap < 3.:
                cap = 0.
        if cap == 0.:
            self.hold = True
            self.clear_since = None
        elif hazards:
            self.clear_since = None
        elif self.hold:
            if self.clear_since is None:
                self.clear_since = now
            if now-self.clear_since >= 2.:
                self.hold = False
        if self.hold:
            cap = 0.
        stopping = None if not verified else speed*latency+speed**2/(2*braking_decel)
        return dict(risk=bool(hazards), hazards=hazards, speed_cap_mps=cap,
                    combined_target_kmh=3.6*min(planning_speed, cap), stop_hold=self.hold,
                    vehicle_stopped=speed < .1, reason=reason, stopping_distance_m=stopping,
                    can_stop=None if not hazards or stopping is None else stopping <= min(h['distance_m'] for h in hazards))


def avoidance_candidate(path, obstacles, *, offset, corridor_check=None,
                        wheelbase=2.84, wheel_angle=.610865, steering_limit=.7):
    """Offline C2 offset bump; corridor checker must cover swept footprint/lanes.

    No candidate is supplied to Control. No moving/uncertain object bypass.
    """
    if corridor_check is None:
        return None, 'DRIVABLE_CORRIDOR_UNVERIFIED'
    if any(t.hits < 3 or t.uncertainty > .5 or math.hypot(t.vx, t.vy) > .15 for t in obstacles):
        return None, 'MOVING_OR_UNCERTAIN_OBJECT'
    if len(path) < 5:
        return None, 'PATH_TOO_SHORT'
    p = np.asarray(path, dtype=float)
    if not np.isfinite(p).all() or not math.isfinite(offset) or abs(offset) > 2.:
        return None, 'INVALID_GEOMETRY'
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    if arc[-1] < 5 or np.any(np.diff(arc) < .01):
        return None, 'INVALID_GEOMETRY'
    # 64 u^3 (1-u)^3 has zero first and second derivative at endpoints.
    u = arc/arc[-1]
    d = offset*64*u**3*(1-u)**3
    tangent = np.gradient(p, arc, axis=0)
    normal = np.c_[-tangent[:, 1], tangent[:, 0]]
    normal /= np.linalg.norm(normal, axis=1)[:, None]
    q = p+normal*d[:, None]
    first = np.gradient(q, arc, axis=0)
    second = np.gradient(first, arc, axis=0)
    curvature = abs(first[:, 0]*second[:, 1]-first[:, 1]*second[:, 0])/np.linalg.norm(first, axis=1)**3
    if np.max(curvature) > math.tan(steering_limit*wheel_angle)/wheelbase:
        return None, 'STEERING_LIMIT'
    # Corridor callback is evidence supplied by caller, never inferred from path.
    if not corridor_check(q.tolist(), 2.8, 1.3):
        return None, 'INSUFFICIENT_SPACE'
    for t in obstacles:
        if projection((t.x, t.y), q)[0] < t.radius+1.3+.8:
            return None, 'COLLISION'
    return q.tolist(), 'OFFLINE_CANDIDATE_ONLY'
