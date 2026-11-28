"""Phase E native-lane headroom keeps completed B/D defaults unchanged."""
import math
from types import SimpleNamespace

from edgenode_planning.lattice_path import LatticeCandidate
from edgenode_static20_experiment.static20_planner import Static20Planner


def candidate(rejection=''):
    path=((0.,0.,0.),(10.,0.,0.))
    return LatticeCandidate('left',path,10.,math.nan,math.nan,10.,1.,{},
        rejection,entry_path=path,obstacle_clearance_m=0.)


def planner(reserve,clearance):
    owner=Static20Planner.__new__(Static20Planner)
    owner.native_lane_clearance_headroom_m=reserve
    owner.config=SimpleNamespace(obstacle_margin_m=.25)
    owner._entry_context={}
    owner._hazard_clearance=lambda path:clearance
    return owner


def test_zero_reserve_preserves_candidate_identity_without_extra_work():
    original=candidate();owner=planner(0.,.1)
    assert owner._native_candidates_with_headroom([original]) is not None
    assert owner._native_candidates_with_headroom([original])[0] is original
    assert owner._entry_context=={}


def test_bus_headroom_rejects_borderline_native_candidate_for_existing_fallback():
    owner=planner(.2,.397)
    result=owner._native_candidates_with_headroom([candidate()])
    assert result[0].rejection=='NATIVE_CLEARANCE_HEADROOM_UNPROVEN'
    assert result[0].obstacle_clearance_m==.397
    assert owner._entry_context['native_clearance_headroom']['required_m']==.45


def test_native_candidate_with_full_headroom_remains_admissible():
    owner=planner(.2,.451)
    result=owner._native_candidates_with_headroom([candidate()])
    assert result[0].rejection=='' and result[0].obstacle_clearance_m==.451


def test_existing_rejection_is_not_reclassified_or_measured():
    owner=planner(.2,.1);result=owner._native_candidates_with_headroom(
        [candidate('CURVATURE')])
    assert result[0].rejection=='CURVATURE'
    assert owner._entry_context['native_clearance_headroom']['candidates']==[]
