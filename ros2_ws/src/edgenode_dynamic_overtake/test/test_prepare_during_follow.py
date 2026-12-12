from types import SimpleNamespace
from edgenode_dynamic_overtake.planner import DynamicPlanner
from edgenode_dynamic_overtake.deadline import validation_phase


def test_follow_can_prepare_process_local_geometry_without_ever_admitting_it():
    planner=DynamicPlanner.__new__(DynamicPlanner);planner.lateral_admission_allowed=False
    planner.dynamic=None;planner.state='NORMAL';planner.dynamic_debug={};calls=[]
    planner._refresh_normal_bank=lambda kwargs:calls.append('map')
    planner._prepare_proposal_if_idle=lambda *args:calls.append('prepare only')
    planner._admit_proposal=lambda *args:(_ for _ in ()).throw(AssertionError('Admission forbidden'))
    assert not planner._try_entry('native',[],'pose','lead',dict(source_stamp_ns=1_000_000_000),{})
    assert calls==['map','prepare only'] and planner.dynamic is None and planner.state=='NORMAL'


def test_preparation_only_keeps_lead_processing_but_never_admits():
    planner=DynamicPlanner.__new__(DynamicPlanner)
    planner.lateral_admission_allowed=True;planner.preparation_only=True
    planner.refresh_prepared_geometry_during_follow=False
    planner.dynamic=None;planner.state='NORMAL';planner.dynamic_debug={};calls=[]
    planner._refresh_normal_bank=lambda kwargs:calls.append('map')
    planner._prepare_proposal_if_idle=lambda *args:calls.append('prepare only')
    planner._admit_proposal=lambda *args:(_ for _ in ()).throw(
        AssertionError('Admission forbidden'))
    assert not planner._try_entry(
        'native',[],'pose','lead',dict(source_stamp_ns=1_000_000_000),{})
    assert calls==['map','prepare only']
    assert planner.dynamic is None and planner.state=='NORMAL'
    assert planner.dynamic_debug['preparation_grants_no_lateral_permission']


def test_ready_geometry_has_a_separate_measured_admission_budget_and_no_motion_permission():
    planner=SimpleNamespace(dynamic=None,_proposal_future=None)
    assert validation_phase(planner)=='normal'
    planner._proposal_future=SimpleNamespace(done=lambda:False)
    assert validation_phase(planner)=='normal'
    planner._proposal_future=SimpleNamespace(done=lambda:True)
    assert validation_phase(planner)=='admission' and planner.dynamic is None
    planner.dynamic={}
    assert validation_phase(planner)=='active'


def test_cancelled_geometry_is_rechecked_with_new_original_input_not_granted_cached_permission():
    import pytest
    from edgenode_dynamic_overtake.deadline import PlanningTransactionDeferred
    planner=DynamicPlanner.__new__(DynamicPlanner);planner.lateral_admission_allowed=True
    planner.dynamic=None;planner.state='NORMAL';planner.dynamic_debug={};planner._proposal_map_context='map'
    proposal=dict(checks=[]);pending=SimpleNamespace(done=lambda:True,result=lambda:proposal)
    planner._proposal_future=pending;planner._refresh_normal_bank=lambda kwargs:None;calls=[]
    def admit(proposal,reference,groups,pose,lead,value,kwargs):
        calls.append(value['source_stamp_ns'])
        if len(calls)==1:raise PlanningTransactionDeferred('Original input budget spent')
        return True
    planner._admit_proposal=admit
    with pytest.raises(PlanningTransactionDeferred):planner._try_entry(None,None,None,None,dict(source_stamp_ns=1_000_000_000),{})
    assert planner._proposal_future is pending and planner.dynamic is None
    assert planner._try_entry(None,None,None,None,dict(source_stamp_ns=1_100_000_000),{})
    assert calls==[1_000_000_000,1_100_000_000]


def test_real_worker_or_admission_fault_is_not_cached_as_a_deferral():
    import pytest
    planner=DynamicPlanner.__new__(DynamicPlanner);planner.lateral_admission_allowed=True
    planner.dynamic=None;planner.state='NORMAL';planner.dynamic_debug={};planner._proposal_map_context='map'
    planner._proposal_future=SimpleNamespace(done=lambda:True,result=lambda:dict(checks=[]));planner._refresh_normal_bank=lambda kwargs:None
    def fault(*args):raise ValueError('Original safety fault')
    planner._admit_proposal=fault
    with pytest.raises(ValueError,match='Original safety fault'):planner._try_entry(None,None,None,None,{},{} )
    assert planner._proposal_future is None
