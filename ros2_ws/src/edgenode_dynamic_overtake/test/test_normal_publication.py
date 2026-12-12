"""All normal gates finish before the original path and positive speed leave."""
from types import SimpleNamespace
import pytest
from edgenode_dynamic_overtake.queued_source import NormalOutputs
from edgenode_dynamic_overtake.deadline import PlanningTransactionDeferred


def outputs():
    events=[]
    owner=SimpleNamespace(_d_normal_transaction=True,_d_transaction_path_published=False,
                          sensor_reason=lambda now:'',get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=10_000_000_000)))
    result=NormalOutputs(SimpleNamespace(publish=lambda value:events.append(('path',value))),
                         SimpleNamespace(publish=lambda value:events.append(('speed',value))),owner)
    owner.stop_for_sensor=lambda reason:(result.path.publish(SimpleNamespace(poses=[])),result.speed.publish(SimpleNamespace(data=0.)))
    return result,owner,events


def test_normal_path_waits_for_final_gate_and_keeps_header_and_geometry():
    result,owner,events=outputs();path=SimpleNamespace(poses=[object()],header=object());speed=SimpleNamespace(data=20.)
    result.path.publish(path)
    assert events==[] and not owner._d_transaction_path_published
    result.speed.publish(speed)
    assert events==[('path',path),('speed',speed)] and owner._d_transaction_path_published


def test_expired_normal_cancel_publishes_neither_pending_path_nor_positive_speed():
    result,owner,events=outputs();path=SimpleNamespace(poses=[object()]);result.path.publish(path)
    def cancel(now):raise PlanningTransactionDeferred('new original available; discard old validation')
    owner.sensor_reason=cancel
    with pytest.raises(PlanningTransactionDeferred):result.speed.publish(SimpleNamespace(data=20.))
    result.discard()
    assert events==[] and result.pending is None


def test_real_source_failure_discards_path_and_immediately_emits_original_stop():
    result,owner,events=outputs();result.path.publish(SimpleNamespace(poses=[object()]))
    owner.sensor_reason=lambda now:'SENSOR_SOURCE_STALE'
    result.speed.publish(SimpleNamespace(data=20.))
    assert [kind for kind,_ in events]==['path','speed']
    assert events[0][1].poses==[] and events[1][1].data==0.
    assert result.pending is None


def test_stop_path_bypasses_staging_and_cannot_leak_an_earlier_pending_path():
    result,owner,events=outputs();result.path.publish(SimpleNamespace(poses=[object()]));stop=SimpleNamespace(poses=[])
    result.path.publish(stop);result.speed.publish(SimpleNamespace(data=0.))
    assert events[0]==('path',stop) and len(events)==2 and result.pending is None


def test_disabled_ready_preserves_display_path_and_sends_zero_first():
    result,owner,events=outputs();path=SimpleNamespace(poses=[object()]);zero=SimpleNamespace(data=0.)
    result.path.publish(path);result.speed.publish(zero)
    assert events==[('speed',zero),('path',path)]


def test_active_maneuver_publication_keeps_original_direct_order():
    result,owner,events=outputs();owner._d_normal_transaction=False
    path=SimpleNamespace(poses=[object()]);speed=SimpleNamespace(data=20.)
    result.path.publish(path);result.speed.publish(speed)
    assert events==[('path',path),('speed',speed)] and result.pending is None


def test_owner_cancel_discards_pending_path_then_admits_real_message_before_original_guards(monkeypatch):
    from edgenode_dynamic_overtake.node import DynamicPlanningNode
    from edgenode_dynamic_overtake.deadline import ValidationBudget
    from edgenode_planning.planning_node import PlanningNode
    result,owner,events=outputs();message=object()
    owner.avoidance_planner=SimpleNamespace(state='NORMAL',dynamic=None,lateral_admission_allowed=True)
    owner.traffic=dict(tracks=[],source_stamp_ns=9_390_000_000)
    owner._d_plan_costs=dict(normal=ValidationBudget(.27,.25))
    owner._d_deadline_deferrals=0;owner._d_deadline_state={};owner._route_result=dict(link_ids=['native'])
    # This fixture isolates the post-admission cancellation owner. Source
    # budget admission itself is covered by test_source_retry.
    owner.get_parameter=lambda name:SimpleNamespace(value=False)
    owner._d_normal_outputs=result;owner._d_pending_original=None;owner.drain_d_inputs=lambda:None
    owner.refresh_distance=lambda started,links:events.append(('distance',links))
    owner.publish_avoidance=lambda value:pytest.fail('no stop was returned; no publication allowed')
    def receive(value):
        assert result.pending is None and value is message
        owner.traffic['source_stamp_ns']=9_520_000_000;events.append(('fresh',value))
    owner.sensor_frame_callback=receive
    monkeypatch.setattr(PlanningNode,'drain_atomic_sensor',lambda self:None)
    monkeypatch.setattr(PlanningNode,'drain_atomic_vehicle_state',lambda self:None)
    monkeypatch.setattr(PlanningNode,'refresh_sensor',lambda self,now:events.append(('sensor',self.traffic['source_stamp_ns'])))
    def cancelled(self):
        result.path.publish(SimpleNamespace(poses=[object()]))
        owner._d_pending_original=message
        raise PlanningTransactionDeferred('D_EXPIRED_NORMAL_CANCEL_FOR_QUEUED_ORIGINAL')
    monkeypatch.setattr(PlanningNode,'plan',cancelled)
    DynamicPlanningNode.plan_with_deadline(owner)
    assert events==[('fresh',message),('sensor',9_520_000_000),('distance',['native'])]
    assert result.pending is None and owner._d_pending_original is None
