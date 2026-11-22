"""Synthetic APF geometry, never calibration/road/actuation approval."""
import math
import pytest
from edgenode_perception.apf_shadow import generate, LIMIT
from edgenode_perception.morai_trial import TrialPolicy


def path(): return [(float(x),0.) for x in range(41)]
def actor(x=20.,y=.9,motion='STATIONARY',id=1):
    return dict(id=id,observed_map_xy_m=[x,y],uncertainty_m=.1,map_velocity_mps=[0.,0.],
                pedestrian_risk=dict(motion=motion,path_conflict=True))


def test_repulsion_selects_opposite_side_automatically():
    r=generate(path(),[actor()])
    assert r['selected_side']=='right'
    assert r['selection_status']=='UNVERIFIED_SHADOW_SELECTION' and not r['approved']
    c=r['candidates']['right']
    assert c['geometry_feasible'] and c['known_obstacle_clearance_m']>0
    assert c['max_curvature_1pm']<=LIMIT


def test_mirror_obstacle_mirrors_automatic_selection():
    assert generate(path(),[actor(y=-.9)])['selected_side']=='left'


def test_center_blocked_narrow_space_returns_stop():
    r=generate(path(),[actor(y=0.)])
    assert not r['selected_points'] and r['selection_status']=='STOP_HOLD'
    assert all('KNOWN_OBSTACLE_COLLISION' in c['rejection_reasons'] for c in r['candidates'].values())


def test_reference_attraction_and_smooth_return():
    r=generate(path(),[actor()])
    q=r['selected_points']
    assert q[0]==[0.,0.] and q[-1]==[40.,0.]
    assert abs(q[1][1])<.001 and abs(q[-2][1])<.001
    assert all(b[0]>a[0] for a,b in zip(q,q[1:]))
    assert max(abs(y) for x,y in q)<=2.


@pytest.mark.parametrize('state',['MOVING','UNKNOWN'])
def test_moving_or_uncertain_aborts_candidate(state):
    r=generate(path(),[actor(motion=state)])
    assert r['reason']=='MOVING_OR_UNCERTAIN_BLOCKER' and not r['selected_points']


def test_motion_start_aborts_previous_selection():
    p=TrialPolicy()
    d=dict(tracks=[actor()])
    first=p.evaluate(d,path(),(0.,0.),1.,True)
    assert first['selected_side']=='right'
    d['tracks'][0]['pedestrian_risk']['motion']='MOVING'
    r=p.evaluate(d,path(),(0.,0.),2.,True)
    assert not r['selected_points'] and r['state']=='STOP_HOLD' and r['target_speed_kmh']==0


def test_disappearance_only_restores_reference_geometry_not_driving():
    p=TrialPolicy()
    p.evaluate(dict(tracks=[actor()]),path(),(0.,0.),1.,True)
    r=p.evaluate(dict(tracks=[]),path(),(0.,0.),2.,True)
    assert r['return_status']=='REFERENCE_GEOMETRY_ONLY'
    assert r['selected_points'][-1]==[40.,0.]
    assert r['target_speed_kmh']==0 and r['state']=='STOP_HOLD'
    r=p.evaluate({},path(),(0.,0.),3.,False)
    assert not r['selected_points']


def test_other_obstacle_blocks_preferred_side():
    r=generate(path(),[actor(),actor(y=-2.,id=2)])
    assert not r['selected_points']


def test_road_polygon_rejects_footprint_outside():
    road=[[-5.,-1.5],[45.,-1.5],[45.,1.5],[-5.,1.5]]
    r=generate(path(),[actor()],road_polygon=road)
    assert not r['selected_points']
    assert 'ROAD_BOUNDARY' in r['candidates']['right']['rejection_reasons']


def test_roadside_pedestrian_does_not_trigger_detour():
    r=generate(path(),[actor(y=10.)])
    assert r['selection_status']=='REFERENCE_ONLY_SHADOW' and not r['candidates']


def test_approaching_moving_pedestrian_stops_before_entering_path():
    t=actor(y=5.,motion='MOVING');t['map_velocity_mps']=[0.,-1.]
    assert generate(path(),[t])['reason']=='MOVING_OR_UNCERTAIN_BLOCKER'


def test_short_return_is_rejected():
    r=generate(path(),[actor(x=39.)])
    assert r['reason']=='INSUFFICIENT_APPROACH_OR_RETURN'


def test_small_jitter_keeps_selected_side():
    a=generate(path(),[actor()])
    b=generate(path(),[actor(y=.91)],previous_side=a['selected_side'])
    assert a['selected_side']==b['selected_side']


@pytest.mark.parametrize('bad',[math.nan,math.inf,-1.])
def test_invalid_uncertainty_rejected(bad):
    t=actor();t['uncertainty_m']=bad
    with pytest.raises(ValueError):generate(path(),[t])


def test_unverified_risk_never_enables_control_with_selected_candidate():
    r=TrialPolicy().evaluate(dict(tracks=[actor()]),path(),(0.,0.),1.,True)
    assert r['selected_points'] and not r['actuation_enabled']
    assert r['target_speed_kmh']==0 and not r['avoidance_available']
    assert 'TTC_OR_RISK_UNKNOWN' in r['rejection_reasons']


def test_candidate_motion_is_not_confirmed_pedestrian_or_valid_risk():
    t=actor(motion='UNKNOWN')
    t.update(measurement_valid=True,map_velocity_mps=[.02,0.],fusion=dict(
        association=dict(cluster_index=0),velocity_filter=dict(valid=True)))
    r=TrialPolicy().evaluate(dict(tracks=[t]),path(),(0.,0.),1.,True)
    assert r['selected_side']=='right'
    assert not r['actuation_enabled'] and 'TTC_OR_RISK_UNKNOWN' in r['rejection_reasons']
    assert t['pedestrian_risk']['motion']=='UNKNOWN'


def test_stale_stationary_actor_is_uncertain():
    t=actor();t['measurement_valid']=False
    assert generate(path(),[t])['reason']=='MOVING_OR_UNCERTAIN_BLOCKER'
