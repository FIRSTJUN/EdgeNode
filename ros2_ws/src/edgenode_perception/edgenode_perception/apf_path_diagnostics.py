"""Continuous-reference APF diagnostics. No operating-node or controller imports."""
import math
import numpy as np
from scipy.interpolate import splprep,splev
from . import apf_shadow as apf
from .pedestrian_logic import projection


def curvature(points,parameter):
    p=np.asarray(points,float);first=np.gradient(p,parameter,axis=0);second=np.gradient(first,parameter,axis=0)
    return (first[:,0]*second[:,1]-first[:,1]*second[:,0])/np.maximum(np.linalg.norm(first,axis=1),1e-9)**3


def stable_repulsive_field(points,obs,padding_m=0.):
    """C1 linear continuation below epsilon: finite force never fades near contact.

    At exact center the radial direction is undefined. Return a zero numerical
    subgradient there; field_probe exposes invalid direction and requires STOP.
    Every generated path still faces unchanged rectangle/collision checks.
    """
    p=np.asarray(points,float)
    if p.ndim!=2 or p.shape[1]!=2 or not np.isfinite(p).all() or not math.isfinite(padding_m) or padding_m<0:raise ValueError('INVALID_FIELD_INPUT')
    energy=np.zeros(len(p));force=np.zeros_like(p);epsilon=apf.DISTANCE_FLOOR_M;reach=apf.REPULSION_REACH_M;gain=apf.REPULSION_GAIN
    z0=1/epsilon-1/reach;u0=.5*gain*z0*z0;cap=gain*z0/epsilon**2
    for xy,radius in obs:
        delta=p-xy;raw=np.linalg.norm(delta,axis=1);rho=raw-radius-padding_m
        d=np.maximum(rho,epsilon);z=np.maximum(1/d-1/reach,0.)
        energy+=np.where(rho<epsilon,u0+cap*(epsilon-rho),.5*gain*z*z)
        magnitude=np.where(rho<epsilon,cap,gain*z/d**2)
        direction=delta/np.maximum(raw[:,None],1e-9)
        force+=magnitude[:,None]*direction
    return energy,force


def field_probe(distance,radius=1.25):
    if not math.isfinite(distance) or distance<0:raise ValueError('INVALID_DISTANCE')
    energy,force=stable_repulsive_field(np.array([[distance,0.]]),[(np.zeros(2),radius)])
    valid=distance>1e-9
    return dict(distance_m=distance,energy=float(energy[0]),force_magnitude=float(np.linalg.norm(force[0])) if valid else None,
        force_vector=force[0].tolist() if valid else None,direction_valid=valid,
        required_action='STOP' if distance<=radius+apf.HALF_LENGTH_M else 'DIAGNOSTIC_ONLY',
        reason='COINCIDENT_CENTER_DIRECTION_UNDEFINED' if not valid else 'CONTACT_FORCE_CAPPED' if distance-radius<apf.DISTANCE_FLOOR_M else 'REGULAR_FIELD')


from edgenode_planning.continuous_reference import ContinuousReference


def quintic_return_minimum(amplitude,limit=apf.LIMIT):
    """Numerical minimum in the straight quintic family, NOT all-path optimum."""
    if amplitude<0 or not math.isfinite(amplitude) or not math.isfinite(limit) or limit<=0:raise ValueError('INVALID_RETURN_BOUND')
    if amplitude==0:return 0.
    u=np.linspace(0,1,4001);d1=30*u*u*(1-u)**2;d2=60*u*(1-u)*(1-2*u)
    def peak(length):return float(np.max(abs(amplitude*d2/length**2)/(1+(amplitude*d1/length)**2)**1.5))
    lo,hi=.1,100.
    for _ in range(60):
        mid=(lo+hi)/2
        if peak(mid)>limit:lo=mid
        else:hi=mid
    return hi


def observed_extension(path,extended,evidence):
    """Only explicit recorded-prefix extension; never extrapolate a tangent."""
    p=np.asarray(path,float);q=np.asarray(extended,float)
    apf.reference(p)
    if not isinstance(evidence,dict):raise ValueError('EXTENSION_EVIDENCE_MISSING')
    if evidence.get('source') not in ('RECORDED_REFERENCE','SYNTHETIC_REFERENCE') or not evidence.get('artifact') or evidence.get('frame_id')!='map' or evidence.get('same_route_version') is not True:
        raise ValueError('EXTENSION_EVIDENCE_MISSING')
    apf.reference(q)
    if len(q)<len(p) or not np.array_equal(q[:len(p)],p):raise ValueError('EXTENSION_PREFIX_MISMATCH')
    return q.copy()


def generate_continuous(path,tracks,ego=None,stable=True,reference=None):
    curve=reference or ContinuousReference(path)
    position=np.asarray(ego if ego is not None else curve.original[0],float)
    if position.shape not in ((2,),(3,)) or not np.isfinite(position).all():raise ValueError('INVALID_EGO')
    if len(position)==3:heading=position[2]
    else:
        tangent=curve.evaluate(np.array([projection(position,curve.original)[1]]),1)[0]
        heading=math.atan2(tangent[1],tangent[0])
    initial=np.array([position[:2],position[:2]+.001*np.array([math.cos(heading),math.sin(heading)])])
    obstacles=apf.objects(tracks);clearance=apf.footprint_clearances(initial,obstacles)[0] if obstacles else None
    if clearance is not None and clearance<=0:
        return dict(mode='SHADOW_ONLY',actuation_enabled=False,approved=False,input_status='UNKNOWN',road_approval='UNKNOWN',candidates={},selected_side=None,selected_points=[],selection_status='STOP_HOLD',reason='INITIAL_FOOTPRINT_COLLISION',initial_pose_clearance_m=float(clearance),continuous_reference=True,stable_field=stable,max_reference_deviation_m=curve.max_deviation_m)
    field=stable_repulsive_field if stable else apf.repulsive_field
    result=apf._generate(path,tracks,ego=position[:2],amplitude_limit_m=4.,support_half_length_m=20.,potential_padding_m=apf.HALF_WIDTH_M,seeds=(.7,1.7,2.9,3.7),_reference_fn=lambda _:curve.sample(),_field_fn=field)
    # Check every returned trajectory, including the reference-only branch.
    # The legacy relevance band uses 1.3m while its checker uses a 1.4m half
    # width; smoothing must not slip a grazing obstacle through that gap.
    returned=result.get('selected_points',[])
    if returned:
        returned=np.asarray(returned);_,parameter,_=curve.sample()
        clear=apf.footprint_clearance(returned,obstacles)
        k=curvature(returned,parameter)
        if (clear is not None and clear<=0) or max(abs(k))>apf.LIMIT or max(abs(np.diff(k)))>.04:
            result.update(selected_side=None,selected_points=[],selection_status='STOP_HOLD',reason='RETURNED_PATH_FAILED_UNCHANGED_SAFETY_CHECKS')
    result.update(mode='SHADOW_ONLY',actuation_enabled=False,approved=False,input_status='UNKNOWN',road_approval='UNKNOWN',continuous_reference=True,stable_field=stable,max_reference_deviation_m=curve.max_deviation_m,initial_pose_clearance_m=None if clearance is None else float(clearance))
    return result


def generate_with_observed_extension(original,tracks,ego,extended,evidence):
    """Retain original input; continuation is geometry only, never free space."""
    try:path=observed_extension(original,extended,evidence)
    except (ValueError,TypeError,KeyError) as exc:
        return dict(mode='SHADOW_ONLY',actuation_enabled=False,approved=False,input_status='UNKNOWN',road_approval='UNKNOWN',candidates={},selected_side=None,selected_points=[],selection_status='STOP_HOLD',reason='UNOBSERVED_EXTENSION_FORBIDDEN: '+str(exc),extension_applied=False)
    result=generate_continuous(path,tracks,ego)
    result.update(extension_applied=len(path)>len(original),extension_source=evidence['source'],return_target='OBSERVED_ROUTE_CONTINUATION',original_endpoint_m=np.asarray(original[-1]).tolist(),reference_endpoint_m=path[-1].tolist(),provenance=evidence['source'])
    return result
