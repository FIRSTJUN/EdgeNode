"""Bounded APF candidate generation, unchanged final acceptance thresholds."""
import copy
import numpy as np
import pytest
from edgenode_perception.apf_bounded_search import generate_bounded,MAX_ITERATIONS
from edgenode_perception import apf_shadow as apf


def actor(x=30.,y=0.):return dict(id=1,observed_map_xy_m=[x,y],radius_m=.35,uncertainty_m=.1,map_velocity_mps=[0.,0.],measurement_valid=True,pedestrian_risk=dict(motion='STATIONARY'))
def path(length=60):return [[float(x),0.] for x in range(length+1)]


def test_generated_synthetic_candidate_passes_original_limits_without_mutation():
    p=path();saved=copy.deepcopy(p);r=generate_bounded(p,[actor()],[0.,0.,0.])
    assert p==saved and r['search_calls']==4
    assert r['selected_side'],r
    selected=r['candidates'][r['selected_side']]
    assert selected['minimum_clearance_m']>0 and selected['maximum_curvature_1pm']<=apf.LIMIT
    assert selected['curvature_jump_1pm']<=.04 and selected['returned_to_reference']
    assert np.asarray(selected['points'])[0]==pytest.approx(p[0])
    assert all(c['optimizer_iterations']<=MAX_ITERATIONS for a in r['candidates'].values() for c in a['attempts'])
    assert not r['approved'] and not r['actuation_enabled'] and r['road_approval']=='UNKNOWN'


def test_short_record_shape_stays_stop_if_curvature_does_not_fit():
    r=generate_bounded(path(20),[actor(13.4)],[0.,0.,0.])
    assert not r['selected_side'] and r['selection_status']=='STOP_HOLD'
    assert all(not c['geometry_feasible'] for c in r['candidates'].values())
    assert any('STEERING_LIMIT' in c['rejection_reasons'] for c in r['candidates'].values())


def test_near_or_uncertain_obstacle_does_not_start_search():
    r=generate_bounded(path(),[actor(1.)],[0.,0.,0.]);assert r['search_calls']==0 and r['selection_status']=='STOP_HOLD'
    t=actor();t['measurement_valid']=False
    r=generate_bounded(path(),[t],[0.,0.,0.]);assert r['search_calls']==0 and r['reason']=='MOVING_OR_UNCERTAIN_BLOCKER'


def test_candidate_cannot_jump_from_actual_vehicle_pose_to_reference():
    r=generate_bounded(path(),[actor()],[0.,.5,0.])
    assert not r['selected_side']
    assert all('PATH_START_NOT_AT_EGO' in c['rejection_reasons'] for c in r['candidates'].values())
