import math
import pytest
from shapely.geometry import LineString,Polygon
from edgenode_planning.normal_occlusion import (occlusion_limit,
    phase_a_normal_occlusion_state,PHASE_A_NORMAL_VISIBILITY_AUTHORITY)
from edgenode_planning.vehicle_geometry import morai_sonata_collision_envelope


def box(x,y,r=.25):
    return [(x-r,y-r),(x,y-r),(x+r,y-r),(x+r,y),(x+r,y+r),(x,y+r),(x-r,y+r),(x-r,y)]


def limit(reference,objects,age=.1):
    return occlusion_limit(reference,objects,(0.,0.,0.),morai_sonata_collision_envelope(),
        deceleration_mps2=4.,source_age_s=age,sensor_forward_m=1.19)


def test_roadside_objects_with_clear_straight_rays_do_not_reduce_cruise():
    result=limit([(float(x),0.,0.) for x in range(81)],[box(30.,10.)])
    assert not result['limited'] and result['speed_cap_kmh'] is None


def test_a_known_inner_curve_occluder_limits_speed_without_occupying_the_reference():
    reference=[(30*math.sin(a/100),30*(1-math.cos(a/100)),0.) for a in range(151)]
    obstacle=box(26.5*math.sin(.7),30-26.5*math.cos(.7))
    assert LineString(reference).distance(Polygon(obstacle))>3.
    result=limit(reference,[obstacle])
    assert result['limited'] and 0<result['speed_cap_kmh']<60.
    v=result['speed_cap_kmh']/3.6
    assert v*result['response_time_s']+v*v/8.==pytest.approx(result['available_stopping_m'])
    assert limit(reference,[obstacle],age=.6)['speed_cap_kmh']<result['speed_cap_kmh']


def test_finite_goal_endpoint_is_not_treated_as_an_occluder_or_extended():
    reference=[(0.,0.,0.),(.3,0.,0.)]
    assert limit(reference,[box(20.,2.)])['speed_cap_kmh'] is None
    assert reference[-1]==(.3,0.,0.)


def test_invalid_age_is_rejected_instead_of_relabelled_fresh():
    with pytest.raises(ValueError):limit([(0.,0.,0.),(80.,0.,0.)],[],age=-1.)


def test_explicit_phase_a_visibility_authority_reuses_the_stricter_result():
    result=dict(state='NORMAL',
        phase_a_normal_visibility_authority=PHASE_A_NORMAL_VISIBILITY_AUTHORITY,
        phase_a_normal_safety=dict(visibility_speed_cap_kmh=31.5,
            path_conflict_speed_cap_kmh=42.,visible_distance_m=18.,
            first_conflict_distance_m=30.,speed_cap_kmh=31.5))
    state=phase_a_normal_occlusion_state(result)
    assert state['speed_cap_kmh']==31.5
    assert state['reason']=='PHASE_A_NORMAL_SAFETY_LIMIT'
    assert state['path_conflict_speed_cap_kmh']==42.


def test_phase_a_visibility_diagnostic_does_not_regain_speed_authority():
    result=dict(state='NORMAL',
        phase_a_normal_visibility_authority=PHASE_A_NORMAL_VISIBILITY_AUTHORITY,
        phase_a_normal_safety=dict(visibility_speed_cap_kmh=11.649,
            path_conflict_speed_cap_kmh=None,visible_distance_m=10.,
            first_conflict_distance_m=None,speed_cap_kmh=None))
    state=phase_a_normal_occlusion_state(result)
    assert not state['limited']
    assert state['speed_cap_kmh'] is None
    assert state['visibility_speed_cap_kmh']==11.649
    assert state['reason']=='PHASE_A_VISIBILITY_DIAGNOSTIC'


@pytest.mark.parametrize('authority',[None,'UNKNOWN_MODEL'])
def test_missing_or_different_phase_a_authority_keeps_the_legacy_fallback(authority):
    result=dict(state='NORMAL',phase_a_normal_safety={})
    if authority is not None:
        result['phase_a_normal_visibility_authority']=authority
    assert phase_a_normal_occlusion_state(result) is None


def test_malformed_authoritative_phase_a_visibility_evidence_is_rejected():
    result=dict(state='NORMAL',
        phase_a_normal_visibility_authority=PHASE_A_NORMAL_VISIBILITY_AUTHORITY,
        phase_a_normal_safety=dict(visibility_speed_cap_kmh=float('nan')))
    with pytest.raises(ValueError):phase_a_normal_occlusion_state(result)


@pytest.mark.parametrize('radius',[20.,30.,60.])
def test_native_ray_checks_preserve_the_full_body_visibility_bound(radius):
    reference=[(radius*math.sin(a/100),radius*(1-math.cos(a/100)),0.) for a in range(151)]
    objects=[box((radius-3.5)*math.sin(a),radius-(radius-3.5)*math.cos(a)) for a in (.3,.6,.9)]
    kwargs=dict(deceleration_mps2=4.,source_age_s=.2,sensor_forward_m=1.19,tracking_margin_m=.4)
    old=occlusion_limit(reference,objects,(0.,0.,0.),morai_sonata_collision_envelope(),**kwargs)
    native=occlusion_limit(reference,objects,(0.,0.,0.),morai_sonata_collision_envelope(),native_geometry=True,**kwargs)
    assert native['limited']==old['limited']
    assert native['speed_cap_kmh']==pytest.approx(old['speed_cap_kmh'])
    assert native['visible_distance_m']==old['visible_distance_m']
