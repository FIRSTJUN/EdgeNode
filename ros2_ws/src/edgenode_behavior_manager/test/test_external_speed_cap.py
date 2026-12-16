import json
from types import SimpleNamespace

from edgenode_behavior_manager.node import BehaviorManagerNode
from edgenode_behavior_msgs.msg import BehaviorPlan
from edgenode_planning.speed_sign_limit import SpeedSignLimit


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def harness(gate=None, now_ns=1_000_000_000):
    return SimpleNamespace(
        speed_sign_limit=gate,
        plan_pub=Publisher(),
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=now_ns)))


def test_off_publishes_the_exact_original_plan_object():
    node = harness()
    plan = BehaviorPlan()
    plan.target_speed_kmh = 60.0
    BehaviorManagerNode._publish_plan(node, plan)
    assert node.plan_pub.messages == [plan]
    assert node.plan_pub.messages[0] is plan


def test_on_caps_selected_plan_without_mutating_module_candidate():
    now = 1_000_000_000
    gate = SpeedSignLimit('construction')
    assert gate.observe(json.dumps({
        'schema': 1, 'source': 'construction',
        'published_stamp_ns': now, 'active': True,
        'cap_kmh': 30.0, 'state': 'INSIDE', 'reason': 'TEST',
    }), now)
    node = harness(gate, now)
    plan = BehaviorPlan()
    plan.target_speed_kmh = 60.0
    plan.module_id = 'phase_b_static'
    BehaviorManagerNode._publish_plan(node, plan)
    assert plan.target_speed_kmh == 60.0
    assert node.plan_pub.messages[0].target_speed_kmh == 30.0
    assert node.plan_pub.messages[0].module_id == 'phase_b_static'


def test_on_preserves_lower_static_speed_and_stop():
    now = 1_000_000_000
    gate = SpeedSignLimit('construction')
    assert gate.observe(json.dumps({
        'schema': 1, 'source': 'construction',
        'published_stamp_ns': now, 'active': True,
        'cap_kmh': 30.0, 'state': 'INSIDE', 'reason': 'TEST',
    }), now)
    node = harness(gate, now)
    low = BehaviorPlan()
    low.target_speed_kmh = 20.0
    stop = BehaviorPlan()
    stop.target_speed_kmh = 0.0
    BehaviorManagerNode._publish_plan(node, low)
    BehaviorManagerNode._publish_plan(node, stop)
    assert [message.target_speed_kmh for message in node.plan_pub.messages] == [20.0, 0.0]
