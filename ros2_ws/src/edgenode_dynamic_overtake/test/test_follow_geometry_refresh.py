"""유예된 안전 추종은 최신 준비 경로만 유지하며 주행 허가를 만들지 않는다."""
from concurrent.futures import Future
from types import SimpleNamespace
import pytest
from edgenode_dynamic_overtake.planner import DynamicPlanner


def prepared_planner(**changes):
    proposal=dict(accepted_geometry=True,dynamic=dict(approach_end_s=11.),
                  pair=SimpleNamespace(original_index=SimpleNamespace(project=lambda xy:xy[0])),
                  generation=3,tracker_session='s',lead_id=1)
    proposal.update(changes)
    pending=Future();pending.set_result(proposal)
    planner=DynamicPlanner.__new__(DynamicPlanner)
    planner.refresh_prepared_geometry_during_follow=True
    planner.lateral_admission_allowed=False;planner._proposal_future=pending
    planner._proposal_generation=3;planner.dynamic=None;planner.state='NORMAL';planner.dynamic_debug={}
    planner._refresh_normal_bank=lambda kwargs:None
    planner._admit_proposal=lambda *args:pytest.fail('유예 추종에서 실제 진입 허가 금지')
    calls=[];planner._prepare_proposal_if_idle=lambda *args:calls.append(planner._proposal_future)
    return planner,pending,calls


def attempt(planner,station=5.,value=None,lead=None):
    return planner._try_entry(None,[],(station,0.,0.),lead or dict(track=dict(id=1)),
                              value or dict(tracker_session_id='s'),{})


def test_follow_replaces_consumed_geometry_before_optional_admission_is_available():
    planner,pending,calls=prepared_planner()
    assert not attempt(planner,9.)
    assert calls==[None] and planner._proposal_future is None
    assert planner.dynamic is None and planner.state=='NORMAL'
    assert planner.dynamic_debug['follow_geometry_grants_no_permission']


@pytest.mark.parametrize('changes',[
    dict(accepted_geometry=False),dict(dynamic=None),dict(pair=None),
    dict(generation=2),dict(tracker_session='old'),dict(lead_id=9)])
def test_follow_replaces_invalid_or_foreign_preparation_without_admitting(changes):
    planner,pending,calls=prepared_planner(**changes)
    assert not attempt(planner)
    assert calls==[None] and planner.dynamic is None and planner.state=='NORMAL'


@pytest.mark.parametrize('station',[5.,8.5])
def test_follow_keeps_valid_geometry_at_original_two_point_five_metre_threshold(station):
    planner,pending,calls=prepared_planner()
    assert not attempt(planner,station)
    assert calls==[pending] and planner._proposal_future is pending
    assert planner.dynamic is None and planner.state=='NORMAL'


def test_follow_does_not_cancel_a_running_geometry_worker():
    planner,pending,calls=prepared_planner();running=Future();running.set_running_or_notify_cancel()
    planner._proposal_future=running
    assert not attempt(planner,50.)
    assert calls==[running] and not running.cancelled()
    assert planner.dynamic is None


def test_unselected_option_preserves_original_follow_path():
    planner,pending,calls=prepared_planner();planner.refresh_prepared_geometry_during_follow=False
    assert not attempt(planner,9.)
    assert calls==[pending] and planner._proposal_future is pending
    assert 'follow_geometry_grants_no_permission' not in planner.dynamic_debug
