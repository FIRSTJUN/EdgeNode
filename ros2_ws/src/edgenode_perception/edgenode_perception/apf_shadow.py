"""Bounded Frenet APF search. All selections are unapproved shadow geometry."""
import math
import numpy as np
from .pedestrian_logic import projection

HALF_LENGTH_M = 2.9
HALF_WIDTH_M = 1.4
REPULSION_REACH_M = 5.
REPULSION_GAIN = 50.
DISTANCE_FLOOR_M = .15

LIMIT = math.tan(.7*.610865)/2.84


def reference(path):
    p = np.asarray(path, dtype=float)
    if len(p) < 5 or len(p) > 2000 or p.shape[1:] != (2,) or not np.isfinite(p).all():
        raise ValueError('INVALID_REFERENCE_PATH')
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    if np.any(np.diff(arc) <= .01) or not 5 <= arc[-1] <= 200:
        raise ValueError('REFERENCE_LENGTH_OR_SPACING')
    s = np.linspace(0., arc[-1], math.ceil(arc[-1]/.1)+1)
    q = np.c_[np.interp(s, arc, p[:, 0]), np.interp(s, arc, p[:, 1])]
    tangent = np.gradient(q, s, axis=0)
    lengths = np.linalg.norm(tangent, axis=1)
    if np.any(lengths < .5):
        raise ValueError('REFERENCE_REVERSAL')
    normal = np.c_[-tangent[:,1], tangent[:,0]]/lengths[:,None]
    return q, s, normal


def objects(tracks):
    if len(tracks) > 64:
        raise ValueError('OBSTACLE_BUDGET_EXCEEDED')
    result=[]
    for t in tracks:
        xy=np.asarray(t['observed_map_xy_m'],dtype=float)
        u=t['uncertainty_m']
        radius=t.get('radius_m', .35)
        if xy.shape!=(2,) or not np.isfinite(xy).all() or not all(
                isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v) and v>=0 for v in (u,radius)):
            raise ValueError('INVALID_OBSTACLE_GEOMETRY')
        result.append((xy,max(.35,radius)+u+.8))
    return result


def motion(t):
    if t.get('measurement_valid') is False:
        return 'UNKNOWN'
    stated=t.get('pedestrian_risk',{}).get('motion','UNKNOWN')
    # A candidate-motion label never overrides the authoritative UNKNOWN risk.
    if stated in ('STATIONARY','MOVING'):
        return stated
    fusion=t.get('fusion') or {}
    fit=fusion.get('velocity_filter') or {}
    velocity=t.get('map_velocity_mps',[])
    if (t.get('measurement_valid') is True and fusion.get('association') is not None
            and fit.get('valid') is True and len(velocity)==2
            and all(isinstance(v,(int,float)) and math.isfinite(v) for v in velocity)):
        return 'STATIONARY_CANDIDATE' if math.hypot(*velocity)<.15 else 'MOVING'
    return 'UNKNOWN'


def footprint_clearances(q, obs):
    """Per-sample conservative rectangle/circle clearance; shared with audit."""
    q=np.asarray(q,dtype=float)
    tangent=np.gradient(q,axis=0)
    tangent/=np.maximum(np.linalg.norm(tangent,axis=1)[:,None],1e-9)
    normal=np.c_[-tangent[:,1],tangent[:,0]]
    clearance=np.full(len(q),math.inf)
    for xy,radius in obs:
        delta=xy-q
        dx=np.maximum(abs(np.sum(delta*tangent,axis=1))-HALF_LENGTH_M,0.)
        dy=np.maximum(abs(np.sum(delta*normal,axis=1))-HALF_WIDTH_M,0.)
        clearance=np.minimum(clearance,np.hypot(dx,dy)-radius)
    return clearance


def footprint_clearance(q, obs):
    clearance=float(np.min(footprint_clearances(q,obs)))
    return None if math.isinf(clearance) else clearance


def inside_polygon(points, polygon):
    """Sampled polygon check; not a certified swept-volume proof."""
    p=np.asarray(polygon,dtype=float)
    if p.ndim!=2 or p.shape[1]!=2 or len(p)<3 or not np.isfinite(p).all():
        raise ValueError('INVALID_ROAD_POLYGON')
    inside=np.zeros(len(points),dtype=bool)
    x,y=points[:,0],points[:,1]
    for a,b in zip(p,np.roll(p,-1,axis=0)):
        if abs(b[1]-a[1])>1e-12:
            inside ^= ((a[1]>y)!=(b[1]>y)) & (x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0])
    return bool(inside.all())


def road_contains(q, polygon):
    tangent=np.gradient(q,axis=0)
    tangent/=np.maximum(np.linalg.norm(tangent,axis=1)[:,None],1e-9)
    normal=np.c_[-tangent[:,1],tangent[:,0]]
    # Sample the full footprint interior, not just the centerline/corners.
    return all(inside_polygon(q+tangent*x+normal*y,polygon)
               for x in np.linspace(-2.9,2.9,13) for y in np.linspace(-1.4,1.4,7))


def repulsive_field(points, obs, padding_m=0.):
    """Exact negative gradient of the existing clipped repulsive potential.

    Returns per-point energy and Fx,Fy in map axes (potential units, not N).
    The original floor makes energy flat inside R+0.15m: force there is zero,
    including at coincidence. Diagnostics must report that degeneracy explicitly.
    """
    p=np.asarray(points,dtype=float)
    if p.ndim!=2 or p.shape[1]!=2 or not np.isfinite(p).all():raise ValueError('INVALID_FIELD_POINTS')
    if not math.isfinite(padding_m) or padding_m<0:raise ValueError('INVALID_FIELD_PADDING')
    energy=np.zeros(len(p));force=np.zeros_like(p)
    for xy,radius in obs:
        delta=p-xy;raw=np.linalg.norm(delta,axis=1)
        effective=radius+padding_m
        d=np.maximum(raw-effective,DISTANCE_FLOOR_M)
        z=np.maximum(1/d-1/REPULSION_REACH_M,0.)
        energy+=.5*REPULSION_GAIN*z*z
        active=(raw-effective>DISTANCE_FLOOR_M)&(d<REPULSION_REACH_M)
        force+=np.where(active[:,None],(REPULSION_GAIN*z/d**2/np.maximum(raw,.001))[:,None]*delta,0.)
    return energy,force


def _generate(path, tracks, previous_side=None, road_polygon=None, ego=None, *,
              amplitude_limit_m=2.,support_half_length_m=15.,potential_padding_m=0.,seeds=(.7,1.7),
              _reference_fn=reference,_field_fn=repulsive_field):
    q,s,normal=_reference_fn(path)
    obs=objects(tracks)
    ego_arc=projection(ego,path)[1] if ego is not None else 0.
    blockers=[]
    for t,(xy,radius) in zip(tracks,obs):
        distance,arc=projection(xy,path)
        relevant=arc>=ego_arc-2.8 and distance<=1.3+radius
        v=t.get('map_velocity_mps',[0.,0.])
        # Reachability preview prevents passing a moving actor approaching path.
        if len(v)==2 and all(isinstance(a,(int,float)) and math.isfinite(a) for a in v):
            for dt in np.linspace(0,6,13):
                d,a=projection(xy+np.asarray(v)*dt,path)
                relevant |= a>=ego_arc-2.8 and d<=1.3+radius
        if relevant:
            blockers.append((t,arc))
    base=dict(candidates={},selected_points=[],selected_side=None,approved=False,
              source='APF_SHADOW_ONLY',return_status='NOT_EXECUTED',blocker_ids=[t.get('id') for t,a in blockers])
    if not blockers:
        return dict(base,selected_points=q.tolist(),selection_status='REFERENCE_ONLY_SHADOW',
                    return_status='REFERENCE_GEOMETRY_ONLY',reason='NO_OBSERVED_BLOCKER_NOT_CLEARANCE_PROOF')
    if any(motion(t) not in ('STATIONARY','STATIONARY_CANDIDATE') for t,a in blockers):
        return dict(base,selection_status='STOP_HOLD',reason='MOVING_OR_UNCERTAIN_BLOCKER')
    # C2 compact bumps centered on each obstruction; zero endpoint derivatives.
    basis=np.zeros(len(s))
    for t,center in blockers:
        left=max(0.,center-support_half_length_m)
        right=min(s[-1],center+support_half_length_m)
        if center-left<3 or right-center<3:
            return dict(base,selection_status='STOP_HOLD',reason='INSUFFICIENT_APPROACH_OR_RETURN')
        # Piecewise smoothstep rises/falls with zero first/second derivatives.
        u=np.clip((s-left)/(center-left),0.,1.)
        v=np.clip((right-s)/(right-center),0.,1.)
        smooth=lambda z: z**3*(10-15*z+6*z*z)
        basis=np.maximum(basis,smooth(u)*smooth(v))
    # Maximum of multiple bumps can introduce a seam: continuity evaluation
    # below rejects excessive curvature/curvature jumps rather than hiding it.
    def potential(a):
        points=q+normal*(basis*a)[:,None]
        value=.12*a*a
        gradient=.24*a
        # One shared field implementation serves both the optimizer and diagnostics.
        for obstacle in obs:
            energy,force=_field_fn(points,[obstacle],potential_padding_m)
            value+=float(np.mean(energy))
            gradient-=float(np.mean(np.sum(force*normal,axis=1)*basis))
        return value,float(np.clip(gradient,-10.,10.))
    for side,sign in [('left',1),('right',-1)]:
        alternatives=[]
        for seed in seeds:
            a=sign*seed
            converged=False
            for iteration in range(60):
                cost,g=potential(a)
                new=float(sign*np.clip(sign*(a-.15*g),.25,amplitude_limit_m))
                step=1.
                while potential(new)[0]>cost+1e-10 and step>1/128:
                    step*=.5
                    new=float(sign*np.clip(sign*(a-.15*g*step),.25,amplitude_limit_m))
                if abs(new-a)<1e-4:
                    converged=True
                    break
                a=new
            points=q+normal*(basis*a)[:,None]
            first=np.gradient(points,s,axis=0);second=np.gradient(first,s,axis=0)
            speed=np.linalg.norm(first,axis=1)
            curvature=(first[:,0]*second[:,1]-first[:,1]*second[:,0])/np.maximum(speed,1e-6)**3
            k=float(np.max(abs(curvature)))
            jump=float(np.max(abs(np.diff(curvature))))
            clearance=footprint_clearance(points,obs)
            failures=[]
            if not converged:failures.append('APF_ITERATION_LIMIT')
            if np.any(np.sum(first*np.gradient(q,s,axis=0),axis=1)<=0):failures.append('NO_FORWARD_PROGRESS')
            if k>LIMIT:failures.append('STEERING_LIMIT')
            if jump>.04:failures.append('CURVATURE_DISCONTINUITY')
            if clearance is not None and clearance<=0:failures.append('KNOWN_OBSTACLE_COLLISION')
            if road_polygon is not None and not road_contains(points,road_polygon):failures.append('ROAD_BOUNDARY')
            score=potential(a)[0]+2*k
            alternatives.append(dict(points=points.tolist(),amplitude_m=a,score=score,
                                     max_curvature_1pm=k,curvature_jump_1pm=jump,
                                     known_obstacle_clearance_m=clearance,iterations=iteration+1,
                                     geometry_feasible=not failures,approved=False,
                                     rejection_reasons=failures+['ROAD_AND_PERCEPTION_UNVERIFIED']))
        viable=[c for c in alternatives if c['geometry_feasible']]
        base['candidates'][side]=min(viable or alternatives,key=lambda c:c['score'])
    feasible=[(side,c) for side,c in base['candidates'].items() if c['geometry_feasible']]
    if not feasible:
        return dict(base,selection_status='STOP_HOLD',reason='NO_GEOMETRICALLY_FEASIBLE_APF_CANDIDATE')
    side,c=min(feasible,key=lambda item:item[1]['score'])
    previous=base['candidates'].get(previous_side)
    if previous and previous['geometry_feasible'] and previous['score']<=c['score']*1.15+.02:
        side,c=previous_side,previous
    return dict(base,selected_points=c['points'],selected_side=side,
                selection_status='UNVERIFIED_SHADOW_SELECTION',reason='NOT_AUTHORIZED_FOR_CONTROL')


def generate(path, tracks, previous_side=None, road_polygon=None, ego=None):
    """Compatibility entry: original search budget and unchanged safety checks."""
    return _generate(path,tracks,previous_side,road_polygon,ego)


def generate_diagnostic(path,tracks,previous_side=None,ego=None):
    """Isolated search experiment; never used by the maneuver/operating callers.

    Increase the candidate search envelope, not any safety acceptance threshold.
    Penalize lateral footprint clearance in the objective. Keep the same full
    rectangle collision/curvature tests and leave every output unapproved.
    """
    result=_generate(path,tracks,previous_side,ego=ego,amplitude_limit_m=4.,
        support_half_length_m=20.,potential_padding_m=HALF_WIDTH_M,seeds=(.7,1.7,2.9,3.7))
    result.update(mode='SHADOW_ONLY',actuation_enabled=False,approved=False,
        diagnostic_only=True,search_parameters=dict(amplitude_limit_m=4.,support_half_length_m=20.,
            potential_padding_m=HALF_WIDTH_M,seeds=[.7,1.7,2.9,3.7]),road_approval='UNKNOWN')
    return result
