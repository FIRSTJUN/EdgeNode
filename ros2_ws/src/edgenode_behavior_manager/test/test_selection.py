import math
from types import SimpleNamespace

from edgenode_behavior_manager.node import BehaviorManagerNode
from edgenode_behavior_manager.selection import (
    DYNAMIC, ExclusiveSelector, NORMAL, STATIC, StaticCandidate)
from edgenode_behavior_msgs.msg import BehaviorPlan
from geometry_msgs.msg import PoseStamped


def candidate(**overrides):
    values = dict(
        active=True,
        valid=True,
        path_point_count=20,
        target_speed_kmh=20.0,
        received_ns=1_000_000_000,
    )
    values.update(overrides)
    return StaticCandidate(**values)


def test_absent_or_inactive_static_module_cannot_take_control():
    selector = ExclusiveSelector(350_000_000)
    assert selector.poll(2_000_000_000) == NORMAL
    assert selector.accept_static(candidate(active=False)) == NORMAL


def test_invalid_candidate_cannot_take_control():
    selector = ExclusiveSelector(350_000_000)
    assert selector.accept_static(candidate(valid=False)) == NORMAL
    assert selector.accept_static(candidate(path_point_count=1)) == NORMAL
    assert selector.accept_static(candidate(target_speed_kmh=math.nan)) == NORMAL
    assert selector.accept_static(candidate(target_speed_kmh=0.0)) == NORMAL


def test_fresh_valid_candidate_is_exclusive_and_stale_never_returns_to_a():
    selector = ExclusiveSelector(350_000_000)
    assert selector.accept_static(candidate()) == STATIC
    assert selector.poll(1_349_999_999) == STATIC
    assert selector.poll(1_350_000_001) == STATIC
    assert selector.accept_static(candidate(valid=False)) == STATIC


def test_only_explicit_safe_handoff_returns_to_normal():
    selector = ExclusiveSelector(350_000_000)
    assert selector.accept_static(candidate()) == STATIC
    assert selector.accept_static(candidate(
        active=False, valid=True, path_point_count=0,
        target_speed_kmh=0.0, handoff_ready=True)) == NORMAL


def test_selector_never_changes_candidate_speed():
    plan = candidate(target_speed_kmh=17.25)
    selector = ExclusiveSelector(350_000_000)
    assert selector.accept_static(plan) == STATIC
    assert selector.static_candidate.target_speed_kmh == 17.25


def test_static_and_dynamic_modules_cannot_steal_each_others_episode():
    selector = ExclusiveSelector(350_000_000)
    assert selector.accept_dynamic(candidate()) == DYNAMIC
    assert selector.accept_static(candidate()) == DYNAMIC
    assert selector.accept_dynamic(candidate(
        active=False, valid=True, path_point_count=0,
        target_speed_kmh=0.0, handoff_ready=True)) == NORMAL
    assert selector.accept_static(candidate()) == STATIC
    assert selector.accept_dynamic(candidate()) == STATIC


def test_dynamic_zero_speed_can_be_forwarded_only_after_dynamic_selection():
    harness = SimpleNamespace(
        selector=ExclusiveSelector(350_000_000),
        plan_pub=_Publisher(),
        _normal=None,
        _normal_common_stop=False,
        _awaiting_normal_after_handoff=False,
        _now_ns=lambda: 1_000_000_000,
        _normal_usable=BehaviorManagerNode._normal_usable,
        _publish_selection=lambda reason: None,
    )
    moving = _behavior_plan(DYNAMIC, 20.0)
    stopped = _behavior_plan(DYNAMIC, 0.0)
    stopped.active = True
    BehaviorManagerNode._dynamic_plan(harness, moving)
    BehaviorManagerNode._dynamic_plan(harness, stopped)
    assert [message.target_speed_kmh for message in harness.plan_pub.messages] == [20.0, 0.0]


class _Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def _behavior_plan(module, speed, *, common_stop=False):
    message = BehaviorPlan()
    message.header.frame_id = 'map'
    message.module_id = module
    message.active = speed > 0.05
    message.valid = True
    message.common_stop = common_stop
    message.path.header.frame_id = 'map'
    if message.active:
        message.path.poses = [PoseStamped(), PoseStamped()]
    message.target_speed_kmh = speed
    return message


def test_a_common_stop_cannot_be_overwritten_by_positive_b_plan():
    harness = SimpleNamespace(
        selector=ExclusiveSelector(350_000_000),
        plan_pub=_Publisher(),
        _normal=None,
        _normal_common_stop=False,
        _awaiting_normal_after_handoff=False,
        _now_ns=lambda: 1_000_000_000,
        _normal_usable=BehaviorManagerNode._normal_usable,
        _publish_selection=lambda reason: None,
    )
    stop = _behavior_plan(NORMAL, 0.0, common_stop=True)
    static = _behavior_plan(STATIC, 20.0)
    clear = _behavior_plan(NORMAL, 30.0)

    BehaviorManagerNode._normal_plan(harness, stop)
    BehaviorManagerNode._static_plan(harness, static)
    assert harness.plan_pub.messages == [stop]

    BehaviorManagerNode._normal_plan(harness, clear)
    BehaviorManagerNode._static_plan(harness, static)
    assert harness.plan_pub.messages == [stop, static]
