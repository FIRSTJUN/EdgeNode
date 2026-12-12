from types import SimpleNamespace
import pytest
from edgenode_dynamic_overtake.planner import DynamicPlanner
from edgenode_dynamic_overtake.deadline import PlanningTransactionDeferred


def test_optional_budget_cancels_without_motion_permission_or_clock_renewal(monkeypatch):
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.time.time_ns',lambda:10_000_000_000)
    planner=DynamicPlanner.__new__(DynamicPlanner);planner.selected=object();planner.pair=object()
    value=dict(source_stamp_ns=9_600_000_000)
    with pytest.raises(PlanningTransactionDeferred):planner._optional_source_budget(value,.12)
    assert planner.selected is None and planner.pair is None and value['source_stamp_ns']==9_600_000_000
    planner._optional_source_budget(dict(source_stamp_ns=9_800_000_000),.12)


def test_timed_traffic_rejection_cannot_trigger_second_follow_after_source_budget_is_spent(monkeypatch):
    monkeypatch.setattr('edgenode_dynamic_overtake.planner.time.time_ns',lambda:10_000_000_000)
    planner=DynamicPlanner.__new__(DynamicPlanner);planner.lateral_admission_allowed=True;planner.state='NORMAL';planner.dynamic_debug={};planner._proposal_map_context='map';planner._refresh_normal_bank=lambda kwargs:None
    planner._proposal_future=SimpleNamespace(done=lambda:True,result=lambda:dict(checks=[]))
    def reject(*args):planner.dynamic_debug['proposal_rejected']='D_PREDICTED_TRAFFIC_CONFLICT';return False
    planner._admit_proposal=reject
    planner._proposal_executor=SimpleNamespace(submit=lambda *args:pytest.fail('must yield to original fresh source'))
    with pytest.raises(PlanningTransactionDeferred):planner._try_entry(None,None,None,None,dict(source_stamp_ns=9_450_000_000),{})
