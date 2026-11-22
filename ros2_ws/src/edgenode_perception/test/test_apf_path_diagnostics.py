"""Diagnostic-only curve/force/extension tests; no operating policy changes."""
import copy
import numpy as np
import pytest
from edgenode_perception import apf_shadow as apf
from edgenode_perception.apf_path_diagnostics import ContinuousReference,curvature,stable_repulsive_field,field_probe,quintic_return_minimum,observed_extension,generate_continuous,generate_with_observed_extension


def path(length=60):return [[float(x),0.] for x in range(length+1)]
def actor(x=30,y=0):return dict(id=1,observed_map_xy_m=[x,y],radius_m=.35,uncertainty_m=.1,map_velocity_mps=[0.,0.],measurement_valid=True,pedestrian_risk=dict(motion='STATIONARY'))


def test_continuous_reference_preserves_source_endpoints_and_never_extrapolates():
    p=path(20);p.insert(5,[4.015,.002]);saved=copy.deepcopy(p);c=ContinuousReference(p)
    assert p==saved and c.max_deviation_m<=.03
    assert c.evaluate(np.array([0,c.length]))==pytest.approx(np.asarray([p[0],p[-1]]),abs=1e-10)
    with pytest.raises(ValueError):c.evaluate(np.array([c.length+.001]))
    with pytest.raises(ValueError):c.sample(0.)


def test_noise_spike_does_not_become_claimed_road_curvature():
    p=path(20);p.insert(5,[4.015,.002]);c=ContinuousReference(p);q,s,_=apf.reference(p)
    assert np.max(abs(c.analytic_curvature(s)))<np.max(abs(curvature(q,s)))
    assert c.max_deviation_m<=.03


def test_analytic_curvature_on_known_circle():
    s=np.linspace(0,60,121);r=150.;p=np.c_[r*np.sin(s/r),r*(1-np.cos(s/r))]
    c=ContinuousReference(p);t=np.linspace(5,c.length-5,101)
    assert np.max(abs(c.analytic_curvature(t)-1/r))<.0003


@pytest.mark.parametrize('distance',[.1,1.,1.25,1.4,1.41,2.,3.,5.])
def test_stable_force_is_negative_energy_gradient_near_and_far(distance):
    eps=1e-6;p=np.array([[distance,0.]])
    energy,force=stable_repulsive_field(p,[(np.zeros(2),1.25)])
    a=stable_repulsive_field(p+np.array([[eps,0]]),[(np.zeros(2),1.25)])[0][0]
    b=stable_repulsive_field(p-np.array([[eps,0]]),[(np.zeros(2),1.25)])[0][0]
    assert force[0,0]==pytest.approx(-(a-b)/(2*eps),rel=2e-5,abs=1e-6)
    assert force[0,0]>0 and np.isfinite(energy).all()


def test_closer_never_reduces_force_need_and_coincidence_is_stop():
    rows=[field_probe(d) for d in [6.,5.,3.,2.,1.5,1.41,1.4,1.3,1.,.1,.001]]
    assert all(b['force_magnitude']>=a['force_magnitude']-1e-6 for a,b in zip(rows,rows[1:]))
    assert all(b['energy']>=a['energy'] for a,b in zip(rows,rows[1:]))
    point=field_probe(0.)
    assert point['force_vector'] is None and not point['direction_valid'] and point['required_action']=='STOP'
    assert point['energy']>rows[-1]['energy']


def test_outside_floor_matches_original_field():
    points=np.array([[1.5,0],[2.,1.],[4.,2.],[10.,0.]])
    a=stable_repulsive_field(points,[(np.zeros(2),1.25)]);b=apf.repulsive_field(points,[(np.zeros(2),1.25)])
    assert a[0]==pytest.approx(b[0]) and a[1]==pytest.approx(b[1])


def test_same_collision_curvature_criteria_and_smooth_return():
    r=generate_continuous(path(),[actor()],[0.,0.,0.])
    assert r['selected_side'] and not r['approved'] and not r['actuation_enabled']
    for c in r['candidates'].values():
        assert c['known_obstacle_clearance_m']>0 and c['max_curvature_1pm']<=apf.LIMIT and c['curvature_jump_1pm']<=.04
        assert np.asarray(c['points'])[-1]==pytest.approx(path()[-1])


def test_impossible_initial_pose_always_stops():
    for distance in [0.,1.,4.]:
        r=generate_continuous(path(),[actor(distance)],[0.,0.,0.])
        assert r['selection_status']=='STOP_HOLD' and not r['selected_points']
        assert r['reason']=='INITIAL_FOOTPRINT_COLLISION'


def test_return_family_minimum_increases_with_offset():
    lengths=[quintic_return_minimum(x) for x in [1.,2.,3.,4.]]
    assert all(b>a for a,b in zip(lengths,lengths[1:]))
    assert quintic_return_minimum(3.)>6.58 and quintic_return_minimum(0.)==0.


def test_extension_needs_recorded_prefix_and_does_not_imply_free_space():
    p=path(20);extended=path(60);saved=copy.deepcopy(p)
    bad=generate_with_observed_extension(p,[actor(13.4)],[0.,0.,0.],extended,{})
    assert bad['selection_status']=='STOP_HOLD' and not bad['extension_applied']
    evidence=dict(source='SYNTHETIC_REFERENCE',artifact='SYNTHETIC_EXPLICIT_REFERENCE',frame_id='map',same_route_version=True)
    merged=observed_extension(p,extended,evidence);assert len(merged)==61 and p==saved
    r=generate_with_observed_extension(p,[actor(13.4)],[0.,0.,0.],extended,evidence)
    assert r['selected_side'] and r['extension_applied'] and r['road_approval']=='UNKNOWN'
    assert r['return_target']=='OBSERVED_ROUTE_CONTINUATION' and not r['approved']
    with pytest.raises(ValueError):observed_extension(p,[[0.,1.]]+extended[1:],evidence)


def test_reference_only_branch_still_checks_full_vehicle_width():
    r=generate_continuous(path(),[actor(30,2.6)],[0.,0.,0.])
    assert r['selection_status']=='STOP_HOLD' and not r['selected_points']
    assert r['reason']=='RETURNED_PATH_FAILED_UNCHANGED_SAFETY_CHECKS'
