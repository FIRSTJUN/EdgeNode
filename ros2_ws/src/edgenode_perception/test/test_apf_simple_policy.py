"""SYNTHETIC geometry only. These qualifications are never loaded by ROS."""
import copy
import math
import numpy as np
from edgenode_perception.apf_simple_policy import SimpleManeuverPolicy
from edgenode_perception.apf_simple_evidence import load_simple_evidence
from edgenode_perception.lane_occupancy import simple_observed_cells


def evidence():
    return dict(sha256='SYNTHETIC',valid_until_s=10000,decel_mps2=2.,latency_s=.3,
        uncertainty_growth_mps=.00001,velocity_error_bound_mps=.00001)


def scene(now=100,blocked=False):
    tracks=[dict(id=1,observed_map_xy_m=[30.,0.],radius_m=.35,uncertainty_m=.1,
        map_velocity_mps=[0.,0.],age_s=0.,motion_candidate=dict(valid=True),simple_measurement_valid=True,motion_classification='STATIC_VERIFIED')] if blocked else []
    return dict(now=now,speed_mps=0.,preview_speed_kmh=2.,ego=[0.,0.,0.],
        local_path=[[float(x),0.] for x in range(21)],global_path=[[float(x),0.] for x in range(161)],
        stamps={k:now for k in ('odom','local_path','global_path','occupancy')},
        receive_fresh={k:True for k in ('odom','local_path','global_path','occupancy')},
        occupancy=dict(frame_id='map',tf_status='EXACT_STAMP',simple_qualification_sha256='SYNTHETIC',
            simple_verified=True,ego_map=[0.,0.,0.],observed_cell_size_m=.5,
            simple_observed_cells_base=[[x,y] for x in range(-25,350) for y in range(-30,31)],
            simple_prediction_horizon_s=1000.,tracks=tracks))


def test_no_camera_lane_or_permission_required_for_clear_path():
    p=SimpleManeuverPolicy(evidence());f=scene();r=p.evaluate(f)
    assert r['state']=='NORMAL' and r['selected_points']==f['local_path']


def test_avoid_and_return_to_immutable_original_route():
    p=SimpleManeuverPolicy(evidence());f=scene(blocked=True);saved=copy.deepcopy(f['global_path'])
    assert p.evaluate(f)['state']=='AVOIDANCE_CHECK'
    r=p.evaluate(scene(100.1,True));assert r['state']=='LANE_CHANGE_OUT',r['rejection_reasons']
    assert {x['side'] for x in r['candidates'].values() if 'side' in x}=={'left','right'}
    plan=p.plan;states=[]
    for now,station in [(101,5),(102,20),(103,42),(104,49.8)]:
        q=np.asarray(plan['points']);s=np.linspace(0,plan['reference']['requested_length_m'],len(q));i=int(np.argmin(abs(s-station)));v=q[min(i+1,len(q)-1)]-q[max(0,i-1)]
        f=scene(now,True);f['ego']=[*q[i],math.atan2(v[1],v[0])]
        f['local_path']=[[float(x),0.] for x in np.linspace(q[i,0],q[i,0]+20,41)]
        r=p.evaluate(f);states.append(r['state']);assert r['state']!='STOP',r['rejection_reasons']
    assert states==['LANE_CHANGE_OUT','ADJACENT_LANE_FOLLOW','LANE_RETURN','NORMAL']
    assert p.origin['local_path']==saved[:21] and f['global_path']==saved


def test_unknown_coverage_moving_stale_or_missing_qualification_latches_stop():
    for kind in ('coverage','moving','stale','qualification'):
        p=SimpleManeuverPolicy(evidence());f=scene(blocked=True)
        if kind=='coverage':f['occupancy']['simple_verified']=False
        if kind=='moving':f['occupancy']['tracks'][0]['map_velocity_mps']=[1.,0.]
        if kind=='stale':f['stamps']['occupancy']=99
        if kind=='qualification':f['occupancy']['simple_qualification_sha256']='other'
        assert p.evaluate(f)['state']=='STOP'
        assert p.evaluate(scene(101))['state']=='STOP'


def test_unobserved_swept_body_blocks_even_with_empty_tracks():
    p=SimpleManeuverPolicy(evidence());f=scene();f['occupancy']['simple_observed_cells_base']=[]
    r=p.evaluate(f);assert r['state']=='STOP' and 'SIMPLE_FULL_FOOTPRINT_UNOBSERVED' in r['rejection_reasons']


def test_occlusion_model_does_not_fill_gaps_or_shadows():
    points=np.array([[x,y,-.3] for x in np.arange(1,15,.1) for y in np.arange(-1,1,.1)])
    cells=simple_observed_cells(points,[dict(center=[5.,0.,0.],radius=1.)])
    assert cells and all(x<7 for x,y in cells)
    assert load_simple_evidence('')[1]==['SIMPLE_EVIDENCE_MISSING']


def test_missing_evidence_is_not_reported_as_moving_or_hash_mismatch():
    p=SimpleManeuverPolicy({},['SIMPLE_EVIDENCE_MISSING']);f=scene(blocked=True)
    f['occupancy']['tracks'][0].update(simple_measurement_valid=False,motion_classification='STATIC_CANDIDATE')
    errors=p.gates(f)
    assert 'SIMPLE_EVIDENCE_MISSING' in errors and 'SIMPLE_TRACK_UNVERIFIED' in errors
    assert 'SIMPLE_NONSTATIC_OBSTACLE' not in errors
    assert 'SIMPLE_OCCUPANCY_QUALIFICATION_MISMATCH' not in errors
    assert 'SIMPLE_QUALIFICATION_EXPIRED_OR_MISSING' not in errors


def test_self_body_exemption_does_not_mark_safety_margin_as_observed():
    p=SimpleManeuverPolicy(evidence());p.evidence['actual_vehicle']=dict(front_extent_m=2.3,rear_extent_m=2.6,left_extent_m=.95,right_extent_m=.95)
    f=scene();f['occupancy']['simple_observed_cells_base'].remove([4,0])
    assert not p.covered(f['local_path'],f)
    f['occupancy']['simple_observed_cells_base'].append([4,0]);f['occupancy']['simple_observed_cells_base'].remove([0,0])
    assert p.covered(f['local_path'],f)
