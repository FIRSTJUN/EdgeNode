import copy,math
from edgenode_planning.steering_geometry import preview,sample
from edgenode_planning.corner_speed_planner import CornerSpeedPlanner


def test_preview_preserves_geometry_and_measures_continuous_bend():
    p=[[4*math.sin(i*.05),4*(1-math.cos(i*.05)),0.] for i in range(81)]
    before=copy.deepcopy(p);r=preview(p,2.)
    assert p==before
    assert max(abs(k) for a,k in r['fine']['samples'])>.24
    assert r['spatial']['spacing_m']==3.


def test_new_evidence_cannot_change_braking_envelope():
    p=[[float(i),0.,0.] for i in range(201)]
    planner=CornerSpeedPlanner();r=planner.plan(p,2.,p[:21],50.)
    assert r['target_speed_kmh']==50.
    assert r['steering_geometry_json'] is not None


def test_unknown_short_reversing_or_invalid_geometry_never_proves_straight():
    assert preview([[0.,0.,0.],[1.,0.,0.]],0.) is None
    assert sample([[0.,0.,0.],[1.,0.,0.]],0.,100.,0.) is None
    assert sample([[0.,0.,0.],[math.nan,1.,0.]],0.,100.,1.) is None
