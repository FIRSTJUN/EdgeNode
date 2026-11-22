"""One bounded APF candidate-generation stage; no post-STOP search or ROS I/O."""
import math
import numpy as np
from scipy.interpolate import BSpline
from scipy.optimize import minimize
from . import apf_shadow as apf
from .apf_path_diagnostics import ContinuousReference,curvature,stable_repulsive_field

MAX_CONTROL_M=4.
MAX_ITERATIONS=60
SEEDS=(2.8,4.)


def circle_curvature(points):
    a=points[1:-1]-points[:-2];b=points[2:]-points[1:-1];c=points[2:]-points[:-2]
    return 2*(a[:,0]*b[:,1]-a[:,1]*b[:,0])/np.maximum(np.linalg.norm(a,axis=1)*np.linalg.norm(b,axis=1)*np.linalg.norm(c,axis=1),1e-12)


def _basis(stations,length):
    # Triple-zero endpoint controls give zero lateral value/slope/curvature.
    knots=np.r_[np.zeros(6),np.linspace(0,length,8)[1:-1],np.full(6,length)]
    return np.column_stack([BSpline(knots,np.eye(12)[i],5)(stations) for i in range(3,9)])


def generate_bounded(path,tracks,ego,reference=None):
    """APF + peak-curvature objective; all safety tests are applied afterward.

    The epigraph curvature variable is an optimization objective, never an
    acceptance limit. Converged optimizer output above apf.LIMIT is REJECTED.
    Each side gets exactly two initial seeds and at most 60 iterations per seed.
    """
    curve=reference or ContinuousReference(path);q,s,normal=curve.sample();obs=apf.objects(tracks)
    base=dict(mode='SHADOW_ONLY',actuation_enabled=False,approved=False,input_status='UNKNOWN',road_approval='UNKNOWN',
        candidates={},selected_side=None,selected_points=[],selection_status='STOP_HOLD',search_calls=0,
        parameters=dict(control_bound_m=MAX_CONTROL_M,seeds=list(SEEDS),max_iterations=MAX_ITERATIONS,
                        curvature_acceptance_1pm=apf.LIMIT,legacy_jump_limit_1pm=.04),original_path_modified=False)
    if not tracks:return dict(base,selection_status='REFERENCE_ONLY_SHADOW',reason='NO_OBSERVED_BLOCKER_NOT_FREE_SPACE_PROOF')
    if any(apf.motion(t) not in ('STATIONARY','STATIONARY_CANDIDATE') for t in tracks):return dict(base,reason='MOVING_OR_UNCERTAIN_BLOCKER')
    pose=np.asarray(ego,float)
    if pose.shape!=(3,) or not np.isfinite(pose).all():raise ValueError('INVALID_EGO')
    initial=np.array([pose[:2],pose[:2]+.001*np.array([math.cos(pose[2]),math.sin(pose[2])])])
    if apf.footprint_clearances(initial,obs)[0]<=0:return dict(base,reason='INITIAL_FOOTPRINT_COLLISION')
    B=_basis(s,curve.length);dense_q,dense_s,dense_n=curve.sample(.05);dense_B=_basis(dense_s,curve.length)
    for side,sign in [('left',1),('right',-1)]:
        attempts=[]
        for seed in SEEDS:
            cache={}
            def calculate(x):
                if 'x' in cache and np.array_equal(cache['x'],x):return cache['value']
                controls=x[:-1];d=sign*(B@controls);points=q+normal*d[:,None]
                energy,force=stable_repulsive_field(points,obs,apf.HALF_WIDTH_M)
                cost=.12*float(np.mean(controls*controls))+float(np.mean(energy))+1000*x[-1]
                gradient=np.r_[.24*controls/len(controls)-np.mean((np.sum(force*normal,axis=1)*sign)[:,None]*B,axis=0),1000.]
                k=curvature(points,s);clear=apf.footprint_clearances(points,obs)
                value=(cost,gradient,k,clear,points);cache.update(x=x.copy(),value=value);return value
            def objective(x):v=calculate(x);return v[0],v[1]
            def constraints(x):
                _,_,k,clear,_=calculate(x)
                return np.r_[clear-.001,x[-1]-k,x[-1]+k,.04-np.diff(k),.04+np.diff(k)]
            optimized=minimize(objective,np.r_[np.full(6,seed),1.],jac=True,method='SLSQP',bounds=[(0,MAX_CONTROL_M)]*6+[(0,10.)],constraints=[dict(type='ineq',fun=constraints)],options=dict(maxiter=MAX_ITERATIONS,ftol=1e-7))
            base['search_calls']+=1
            cost,_,k,clear,points=calculate(optimized.x)
            dense=dense_q+dense_n*(sign*(dense_B@optimized.x[:-1]))[:,None]
            dk=curvature(dense,dense_s);dc=apf.footprint_clearances(dense,obs)
            maximum=max(float(np.max(abs(k))),float(np.max(abs(dk))),float(np.max(abs(circle_curvature(points)))),float(np.max(abs(circle_curvature(dense)))))
            minimum=min(float(np.min(clear)),float(np.min(dc)))
            jump=float(np.max(abs(np.diff(k))))
            reasons=[]
            if not optimized.success:reasons.append('OPTIMIZER_NOT_CONVERGED')
            if minimum<=0:reasons.append('KNOWN_OBSTACLE_COLLISION')
            if np.linalg.norm(points[0]-pose[:2])>.35:reasons.append('PATH_START_NOT_AT_EGO')
            if maximum>apf.LIMIT:reasons.append('STEERING_LIMIT')
            if jump>.04:reasons.append('CURVATURE_DISCONTINUITY')
            if np.max(abs(np.diff(dk)/np.diff(dense_s)))>.4:reasons.append('DENSE_CURVATURE_RATE_LIMIT')
            forward=np.sum(np.gradient(points,s,axis=0)*curve.evaluate(s,1),axis=1)
            if np.any(forward<=0):reasons.append('NO_FORWARD_PROGRESS')
            if np.linalg.norm(points[0]-path[0])>1e-7 or np.linalg.norm(points[-1]-path[-1])>1e-7:reasons.append('REFERENCE_ENDPOINT_MISMATCH')
            attempts.append(dict(points=points.tolist(),controls_m=(sign*optimized.x[:-1]).tolist(),seed_m=seed,
                optimizer_converged=bool(optimized.success),optimizer_iterations=int(optimized.nit),optimizer_message=str(optimized.message),
                objective=float(cost),maximum_curvature_1pm=maximum,legacy_curvature_1pm=float(np.max(abs(k))),
                minimum_clearance_m=minimum,maximum_steering_rad=float(math.atan(2.84*maximum)),curvature_jump_1pm=jump,geometry_feasible=not reasons,rejection_reasons=reasons,
                approved=False,actuation_enabled=False,returned_to_reference=bool(np.linalg.norm(points[-1]-path[-1])<1e-7)))
        # Choose a representative without hiding a collision under a low cost.
        feasible=[c for c in attempts if c['geometry_feasible']]
        collision_free=[c for c in attempts if c['minimum_clearance_m']>0]
        chosen=min(feasible or collision_free or attempts,key=lambda c:(c['maximum_curvature_1pm'],c['objective']))
        base['candidates'][side]=dict(chosen,attempts=attempts)
    feasible=[(side,c) for side,c in base['candidates'].items() if c['geometry_feasible']]
    if feasible:
        side,c=min(feasible,key=lambda item:item[1]['objective']);base.update(selected_side=side,selected_points=c['points'],selection_status='UNVERIFIED_SHADOW_SELECTION',reason='GEOMETRY_ONLY_NOT_ROAD_APPROVAL')
    else:base['reason']='NO_CANDIDATE_MEETS_UNCHANGED_LIMITS'
    return base
