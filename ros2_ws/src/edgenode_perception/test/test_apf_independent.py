"""APF diagnostics only; no lane/road approval or actuator path."""
import copy
import json
import numpy as np
import pytest
from edgenode_perception import apf_shadow as apf
from edgenode_perception.apf_diagnostics import evaluate,field_sample


def actor(x=30.,y=0.):return dict(id=1,observed_map_xy_m=[x,y],radius_m=.35,uncertainty_m=.1,map_velocity_mps=[0.,0.],measurement_valid=True,pedestrian_risk=dict(motion='STATIONARY'))
def line():return [[float(x),0.] for x in range(61)]


@pytest.mark.parametrize('point',[[0.,0.],[.2,.3],[-1.,1.]])
def test_force_is_negative_gradient_of_existing_clipped_potential(point):
    obs=apf.objects([actor(3.,1.5)]);p=np.asarray(point);_,force=apf.repulsive_field(p[None],obs);eps=1e-5
    for axis in range(2):
        delta=np.zeros(2);delta[axis]=eps
        a=apf.repulsive_field((p+delta)[None],obs)[0][0];b=apf.repulsive_field((p-delta)[None],obs)[0][0]
        assert force[0,axis]==pytest.approx(-(a-b)/(2*eps),rel=1e-5,abs=1e-7)
    assert force[0]@(p-np.array([3.,1.5]))>0


def test_mirror_direction_no_obstacle_and_finite_support():
    left=field_sample([0,0],[actor(3,1.5)]);right=field_sample([0,0],[actor(3,-1.5)])
    assert left['Fy']<0<right['Fy'] and left['Fx']==pytest.approx(right['Fx'])
    assert left['magnitude']==pytest.approx(right['magnitude'])
    assert field_sample([0,0],[])['magnitude']==0
    assert field_sample([0,0],[actor(6.25)])['magnitude']==0
    assert field_sample([0,0],[actor(6.)])['magnitude']>0
    front=field_sample([0,0],[actor(3)])
    assert front['Fx']<0 and front['Fy']==0 and front['lateral_direction']=='AMBIGUOUS'


def test_distance_sweep_decreases_only_outside_floor_plateau():
    values=[field_sample([0,0],[actor(d)])['magnitude'] for d in [1.5,2.,3.,4.,5.,6.]]
    assert all(a>b for a,b in zip(values,values[1:]))
    close=field_sample([0,0],[actor(1)])
    assert close['field_status']=='FLOOR_PLATEAU_OR_OVERLAP' and close['magnitude']==0
    assert field_sample([0,0],[actor(0)])['magnitude']==0


def test_expanded_search_passes_same_footprint_checks_and_returns_without_mutation():
    path=line();saved=copy.deepcopy(path);r=evaluate(path,[actor()],provenance='SYNTHETIC')
    assert path==saved and r['input_status']=='SYNTHETIC'
    b=r['profiles']['baseline'];assert not b['selected_side']
    assert all(c['known_obstacle_clearance_m']<=0 for c in b['candidates'].values())
    x=r['profiles']['footprint_search'];assert x['selected_side']
    for c in x['candidates'].values():
        a=c['audit'];assert c['geometry_feasible'] and a['clearance_min_m']>0
        assert a['maximum_curvature_1pm']<=apf.LIMIT and a['curvature_jump_1pm']<=.04
        assert a['returned_to_reference'] and a['end_position_error_m']==0 and not a['return_collision']
    assert not x['approved'] and not x['actuation_enabled'] and x['road_approval']=='UNKNOWN'
    json.dumps(r,allow_nan=False)


def test_close_and_short_return_are_rejected_not_forced():
    for t in [actor(1),actor(59)]:
        r=evaluate(line(),[t],provenance='SYNTHETIC')
        assert all(not p['selected_side'] and p['reason']=='INSUFFICIENT_APPROACH_OR_RETURN' for p in r['profiles'].values())


def test_front_symmetric_jitter_retains_direction():
    previous={};sides=[]
    for y in [0.,.001,-.001,.005,-.005,0.]:
        r=evaluate(line(),[actor(30,y)],provenance='SYNTHETIC',previous=previous)
        previous={key:v['selected_side'] for key,v in r['profiles'].items()};sides.append(previous['footprint_search'])
    assert len(set(sides))==1 and sides[0] in ['left','right']


def test_observations_remain_unknown_and_no_obstacle_is_not_free_space_approval():
    r=evaluate(line(),[],provenance='RECORDED_REAL_KCITY')
    assert r['input_status']=='UNKNOWN' and not r['approved'] and not r['actuation_enabled']
    assert r['profiles']['baseline']['selection_status']=='REFERENCE_ONLY_SHADOW'


def test_per_sample_clearance_equals_original_minimum():
    q=np.asarray(line());obs=apf.objects([actor()]);values=apf.footprint_clearances(q,obs)
    assert np.min(values)==apf.footprint_clearance(q,obs)
    assert np.isfinite(values).all()


@pytest.mark.parametrize('bad',[float('nan'),float('inf'),-1.])
def test_invalid_field_padding_fails(bad):
    with pytest.raises(ValueError):apf.repulsive_field(np.array([[0.,0.]]),[],bad)
