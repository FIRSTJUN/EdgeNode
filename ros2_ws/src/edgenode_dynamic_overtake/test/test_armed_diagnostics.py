"""Optional D visualization must never precede armed control renewal."""
from types import SimpleNamespace

from builtin_interfaces.msg import Time

from edgenode_dynamic_overtake.node import DynamicPlanningNode
from edgenode_planning.planning_node import PlanningNode


def owner(enable_drive):
    return SimpleNamespace(
        get_parameter=lambda name: SimpleNamespace(value=enable_drive)
    )


def test_completed_a_b_c_default_keeps_lane_candidate_visualization():
    assert PlanningNode.lane_candidate_visualization_allowed(object()) is True


def test_d_disarmed_preflight_keeps_lane_candidate_visualization():
    assert DynamicPlanningNode.lane_candidate_visualization_allowed(owner(False)) is True


def test_d_armed_control_suppresses_only_optional_lane_candidate_view():
    assert DynamicPlanningNode.lane_candidate_visualization_allowed(owner(True)) is False


def test_publish_avoidance_uses_bounded_diagnostics_while_armed(monkeypatch):
    import edgenode_planning.planning_node as module

    published=[];view_calls=[];marker_calls=[]
    class Publisher:
        def __init__(self,name):self.name=name
        def publish(self,message):published.append(self.name)

    monkeypatch.setattr(module,'candidate_markers',
        lambda result,stamp,ids:(marker_calls.append(result) or
            (SimpleNamespace(markers=[]),ids)))
    clock=SimpleNamespace(now=lambda:SimpleNamespace(
        nanoseconds=10_000_000_000,to_msg=lambda:Time()))
    node=SimpleNamespace(
        get_clock=lambda:clock,get_logger=lambda:SimpleNamespace(info=lambda *a,**k:None),
        avoidance_state_pub=Publisher('state'),avoidance_stage_pub=Publisher('stage'),
        avoidance_control_state_pub=Publisher('control'),
        avoidance_debug_pub=Publisher('debug'),lane_candidates_pub=Publisher('lane'),
        candidate_pub=Publisher('markers'),latest_pose=(0.,0.,0.),
        _lane_candidates_next_publish=0.,_candidate_marker_ids=set(),
        _avoidance_path_publishers={name:Publisher(name) for name in (
            'original_lane_center','left_lane_center','right_lane_center',
            'avoidance_selected_path','avoidance_return_path')},
        avoidance_planner=SimpleNamespace(
            lane_candidates_view=lambda pose:view_calls.append(pose) or {'lanes':[]},
            config=SimpleNamespace(continuous_lane_follow=False)),
        lane_candidate_visualization_allowed=lambda:False)
    result=dict(state='AVOID_ENTRY',stage='AVOID_ENTRY',reason='',blocked=False,
        active=True,points=(),candidates=(),original_lane=(),left_lane=(),right_lane=(),
        return_path=())

    PlanningNode.publish_avoidance(node,result)

    assert view_calls==[] and marker_calls==[] and 'lane' not in published
    assert {'state','stage','control','debug','markers','avoidance_selected_path'}<=set(published)
