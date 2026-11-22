import copy
import math
import numpy as np
import pytest
from edgenode_perception.apf_curvature_trajectory import generate_curvature_constrained,trajectory
from edgenode_perception.apf_path_diagnostics import ContinuousReference
from edgenode_perception import apf_shadow as apf


def actor(x=30.,y=0.):return dict(id=1,observed_map_xy_m=[x,y],radius_m=.35,uncertainty_m=.1,map_velocity_mps=[0.,0.],measurement_valid=True,pedestrian_risk=dict(motion='STATIONARY'))
def path(length=60):return [[float(x),0.] for x in range(length+1)]


def test_long_straight_geometry_and_safety_flags():
    p=path();saved=copy.deepcopy(p);r=generate_curvature_constrained(p,[actor()],[0.,0.,0.])
    assert p==saved and r['selected_side']
    assert set(r['candidates'])=={'left','right'}
    for c in r['candidates'].values():
        assert c['geometry_feasible'] and c['maximum_curvature_1pm']<=apf.LIMIT
        assert c['minimum_clearance_m']>0 and c['returned_to_reference']
    assert r['policy_action']=='STOP' and not r['approved'] and not r['actuation_enabled']


def test_short_path_no_extension_or_unsafe_output():
    r=generate_curvature_constrained(path(20),[actor(13.4)],[0.,0.,0.])
    assert not r['selected_points']
    assert all(not c['geometry_feasible'] and 'INSUFFICIENT_OBSERVED_TRANSITION_DISTANCE' in c['rejection_reasons'] for c in r['candidates'].values())
    assert all(not c['points'] for c in r['candidates'].values())


def test_c2_joins_and_analytic_curvature():
    curve=ContinuousReference(path());eps=1e-5
    for join in [12.,48.]:
        s=np.array([join-eps,join,join+eps]);p,k,v,d=trajectory(curve,s,3.2,12.,48.,12.)
        assert abs(k[0]-k[-1])<1e-5
        assert np.linalg.norm(v[0]-v[-1])<1e-5
    s=np.linspace(0,60,6001);p,k,v,d=trajectory(curve,s,3.2,12.,48.,12.)
    numeric=np.gradient(np.unwrap(np.arctan2(v[:,1],v[:,0])),s,edge_order=2)/np.linalg.norm(v,axis=1)
    # At C2 joins a centered finite difference crosses a third-derivative jump.
    interior=(abs(s-12)>.02)&(abs(s-48)>.02)
    assert np.max(abs(k[interior]-numeric[interior]))<1e-5


def test_curve_and_uncertain_and_contact():
    x=np.linspace(0,60,121);p=np.c_[x,3*(1-np.cos(x/60))].tolist()
    r=generate_curvature_constrained(p,[actor(30.,.37)],[0.,0.,0.])
    assert r['selected_side']
    assert all(c['maximum_curvature_1pm']<=apf.LIMIT for c in r['candidates'].values() if c['geometry_feasible'])
    assert generate_curvature_constrained(path(),[actor(1.)],[0.,0.,0.])['reason']=='INITIAL_FOOTPRINT_COLLISION'
    t=actor();t['measurement_valid']=False
    assert generate_curvature_constrained(path(),[t],[0.,0.,0.])['reason']=='MOVING_OR_UNCERTAIN_BLOCKER'


def test_pose_discontinuity_rejected():
    r=generate_curvature_constrained(path(),[actor()],[0.,.6,.2])
    assert not r['selected_points']
    assert all('PATH_START_NOT_AT_EGO' in c['rejection_reasons'] and 'PATH_START_HEADING_MISMATCH' in c['rejection_reasons'] for c in r['candidates'].values())


def test_obstacle_on_left_rejects_left_without_weakening_vehicle_width():
    r=generate_curvature_constrained(path(),[actor(),actor(30.,3.4)],[0.,0.,0.])
    assert r['selected_side']=='right'
    assert not r['candidates']['left']['geometry_feasible']
    assert 'KNOWN_OBSTACLE_COLLISION' in r['candidates']['left']['rejection_reasons']
    assert r['candidates']['right']['minimum_clearance_m']>0


def test_missing_or_invalid_input_stops():
    r=generate_curvature_constrained([],[],None)
    assert r['policy_action']=='STOP' and not r['selected_points']
    assert r['reason'].startswith('INVALID_OR_INSUFFICIENT_INPUT')
