import json,math
import pytest
from edgenode_control.path_feasibility import assess,near_curvature,evidence


def profile(curve_arc=40.,k=.24):
    def grid(step):
        return dict(spacing_m=step,start_m=0.,end_m=float(int(99/step)*step),samples=[[float(a),k if curve_arc<=a<=curve_arc+5 else 0.] for a in range(int(step),100,int(step))])
    return dict(status='VALID',frame_id='map',stamp_ns=1_000_000_000,progress_arc_m=0.,
                steering_geometry_json=json.dumps(dict(schema=1,fine=grid(1),spatial=grid(3),road=grid(5))))


def check(p,**kw):
    args=dict(now_ns=1_000_000_000,receive_ns=1_000_000_000,frame='map')
    args.update(kw)
    return assess(p,10.,2.84,.610865,.7,**args)


def test_impossible_corner_is_identified_before_arrival_not_by_current_pose_error():
    p=profile(8.)
    result=check(p)
    assert result['status']=='INFEASIBLE'
    assert result['distance_m']==8.
    assert result['limit']==pytest.approx(.1604669)
    assert check(profile(40.))['status']=='FEASIBLE'


@pytest.mark.parametrize('k',[-.24,.24])
def test_both_turn_signs_are_guarded(k):
    assert check(profile(8.,k))['status']=='INFEASIBLE'


def test_isolated_digitization_spike_does_not_trip_sustained_curvature_guard():
    p=profile(8.);raw=json.loads(p['steering_geometry_json'])
    raw['fine']['samples']=[[a,.3 if a==8 else 0.] for a,k in raw['fine']['samples']]
    p['steering_geometry_json']=json.dumps(raw)
    assert check(p)['status']=='FEASIBLE'


@pytest.mark.parametrize('change',[dict(frame_id='odom'),dict(stamp_ns=0),dict(steering_geometry_json='null'),dict(steering_geometry_json='[]')])
def test_missing_stale_or_mismatched_evidence_is_unknown(change):
    p=profile();p.update(change)
    assert check(p)['status']=='UNKNOWN'


def test_invalid_model_and_missing_sample_cannot_claim_feasibility():
    p=profile()
    assert assess(p,10.,0.,.610865,.7,now_ns=1e9,receive_ns=1e9,frame='map')['status']=='UNKNOWN'
    raw=json.loads(p['steering_geometry_json']);del raw['spatial']['samples'][2]
    p['steering_geometry_json']=json.dumps(raw)
    assert evidence(p,'spatial') is None


def test_near_window_excludes_distant_corner_but_releases_before_it():
    p=profile(40.)
    assert near_curvature(p,20.)==0.
    p['progress_arc_m']=20.
    assert near_curvature(p,20.)==.24
    p['progress_arc_m']=85.
    assert near_curvature(p,20.) is None


def test_extreme_numeric_evidence_fails_closed():
    p=profile();p['stamp_ns']=10**1000
    assert check(p)['status']=='UNKNOWN'


def test_near_proof_requires_complete_forward_support_and_local_curvature():
    p=profile(80.)
    p['progress_arc_m']=80.
    assert near_curvature(p,20.) is None
