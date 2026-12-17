import math
from types import SimpleNamespace

from edgenode_behavior_manager.node import BehaviorManagerNode
from edgenode_behavior_manager.selection import (
    DYNAMIC, DynamicCandidate, ExclusiveSelector, NORMAL, STATIC,
    StaticCandidate)
from edgenode_behavior_msgs.msg import BehaviorPlan
from geometry_msgs.msg import PoseStamped


def candidate(**overrides):
    values = dict(
        active=True,
        valid=True,
        path_point_count=20,
        target_speed_kmh=20.0,
        received_ns=1_000_000_000,
        motion_ready=True,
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


class _Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def _behavior_plan(module, speed, *, common_stop=False, control_state=''):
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
    message.control_state = control_state
    return message


def test_a_common_stop_cannot_be_overwritten_by_positive_b_plan():
    harness = SimpleNamespace(
        selector=ExclusiveSelector(350_000_000),
        plan_pub=_Publisher(),
        _normal=None,
        _normal_common_stop=False,
        _approach_override_active=False,
        _dynamic_approach_active=False,
        _awaiting_normal_after_handoff=False,
        _now_ns=lambda: 1_000_000_000,
        _normal_usable=BehaviorManagerNode._normal_usable,
        _publish_selection=lambda reason: None,
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)),
    )
    stop = _behavior_plan(NORMAL, 0.0, common_stop=True)
    static = _behavior_plan(STATIC, 20.0, control_state='STATIC_AVOIDANCE')
    clear = _behavior_plan(NORMAL, 30.0)

    BehaviorManagerNode._normal_plan(harness, stop)
    BehaviorManagerNode._static_plan(harness, static)
    assert harness.plan_pub.messages == [stop]

    BehaviorManagerNode._normal_plan(harness, clear)
    BehaviorManagerNode._static_plan(harness, static)
    assert harness.plan_pub.messages == [stop, static]


def test_pending_classification_keeps_a_selected_and_preserves_a_path_stop():
    harness = SimpleNamespace(
        selector=ExclusiveSelector(350_000_000),
        plan_pub=_Publisher(),
        _normal=None,
        _normal_common_stop=False,
        _approach_override_active=False,
        _dynamic_approach_active=False,
        _awaiting_normal_after_handoff=False,
        _now_ns=lambda: 1_000_000_000,
        _normal_usable=BehaviorManagerNode._normal_usable,
        _publish_selection=lambda reason: None,
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)),
    )
    approach = _behavior_plan(
        STATIC, 20.0, control_state='STATIC_CLASSIFICATION_APPROACH')
    refreshed_approach = _behavior_plan(
        STATIC, 20.0, control_state='STATIC_CLASSIFICATION_APPROACH')
    a_path_stop = _behavior_plan(NORMAL, 0.0)
    refreshed_a_path = _behavior_plan(NORMAL, 30.0)

    BehaviorManagerNode._static_plan(harness, approach)
    BehaviorManagerNode._normal_plan(harness, a_path_stop)
    BehaviorManagerNode._static_plan(harness, refreshed_approach)
    BehaviorManagerNode._normal_plan(harness, refreshed_a_path)
    BehaviorManagerNode._static_plan(harness, refreshed_approach)

    assert harness.selector.selected == NORMAL
    assert harness._approach_override_active
    assert harness.plan_pub.messages == [
        approach, a_path_stop, refreshed_approach]


def test_only_explicit_b_motion_state_can_take_control_from_a():
    selector = ExclusiveSelector(350_000_000)
    assert selector.accept_static(candidate(motion_ready=False)) == NORMAL
    assert selector.accept_static(candidate(motion_ready=True)) == STATIC


def test_static_takeover_clears_unknown_override_and_waits_for_fresh_normal():
    harness = SimpleNamespace(
        dynamic_overtaking_enabled=True,
        selector=ExclusiveSelector(350_000_000),
        plan_pub=_Publisher(), _normal=None, _normal_common_stop=False,
        _approach_override_active=False, _dynamic_approach_active=False,
        _awaiting_normal_after_handoff=False,
        _now_ns=lambda: 1_000_000_000,
        _normal_usable=BehaviorManagerNode._normal_usable,
        _publish_selection=lambda reason: None,
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)))
    unknown = _behavior_plan(DYNAMIC, 15.0, control_state='D_UNKNOWN_WAIT')
    BehaviorManagerNode._dynamic_plan(harness, unknown)
    assert harness._dynamic_approach_active
    static = _behavior_plan(STATIC, 20.0, control_state='STATIC_AVOIDANCE')
    BehaviorManagerNode._static_plan(harness, static)
    assert not harness._dynamic_approach_active
    release = _behavior_plan(STATIC, 0.0)
    release.handoff_ready = True
    BehaviorManagerNode._static_plan(harness, release)
    assert harness.plan_pub.messages[-1] is static
    fresh = _behavior_plan(NORMAL, 25.0)
    BehaviorManagerNode._normal_plan(harness, fresh)
    assert harness.plan_pub.messages[-1] is fresh


def dynamic_candidate(**overrides):
    values = dict(
        active=True, valid=True, path_point_count=20,
        target_speed_kmh=20.0, received_ns=1_000_000_000)
    values.update(overrides)
    return DynamicCandidate(**values)


def test_dynamic_owner_is_exclusive_and_only_explicit_handoff_returns_a():
    selector = ExclusiveSelector(350_000_000)
    assert selector.accept_dynamic(dynamic_candidate()) == DYNAMIC
    assert selector.accept_static(candidate()) == DYNAMIC
    assert selector.accept_dynamic(dynamic_candidate(
        active=False, path_point_count=0, target_speed_kmh=0.0,
        handoff_ready=True)) == NORMAL


def test_unknown_dynamic_plan_slows_without_taking_path_ownership():
    harness = SimpleNamespace(
        dynamic_overtaking_enabled=True,
        selector=ExclusiveSelector(350_000_000),
        plan_pub=_Publisher(),
        _normal=(_behavior_plan(NORMAL, 40.0), 1_000_000_000),
        _normal_common_stop=False,
        _approach_override_active=False,
        _dynamic_approach_active=False,
        _awaiting_normal_after_handoff=False,
        _now_ns=lambda: 1_000_000_000,
        _normal_usable=BehaviorManagerNode._normal_usable,
        _publish_selection=lambda reason: None,
        speed_sign_limit=None,
        school_zone_limit=None,
        pedestrian_speed_limit=None,
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)),
    )
    unknown = _behavior_plan(
        DYNAMIC, 15.0, control_state='D_UNKNOWN_WAIT')
    BehaviorManagerNode._dynamic_plan(harness, unknown)
    assert harness.selector.selected == NORMAL
    assert harness._dynamic_approach_active
    assert harness.plan_pub.messages == [unknown]

    moving = _behavior_plan(DYNAMIC, 30.0, control_state='D_FOLLOW')
    harness._approach_override_active = True
    BehaviorManagerNode._dynamic_plan(harness, moving)
    assert harness.selector.selected == NORMAL
    assert harness.plan_pub.messages[-1] is unknown
    entry = _behavior_plan(DYNAMIC, 30.0, control_state='D_ENTRY')
    BehaviorManagerNode._dynamic_plan(harness, entry)
    assert harness.selector.selected == NORMAL
    assert harness.plan_pub.messages[-1] is unknown
    stale = _behavior_plan(DYNAMIC, 0.0, control_state='D_SAFE_STOP')
    stale.active = True
    stale.path.poses = [PoseStamped(), PoseStamped()]
    BehaviorManagerNode._dynamic_plan(harness, stale)
    assert harness.selector.selected == NORMAL
    assert harness.plan_pub.messages[-1] is stale
    BehaviorManagerNode._dynamic_plan(harness, entry)
    assert harness.selector.selected == NORMAL
    assert harness.plan_pub.messages[-1] is stale
    harness._approach_override_active = False
    BehaviorManagerNode._dynamic_plan(harness, moving)
    assert harness.selector.selected == DYNAMIC
    assert harness.plan_pub.messages[-1] is moving

    BehaviorManagerNode._normal_plan(harness, _behavior_plan(NORMAL, 40.0))
    assert harness.plan_pub.messages[-1] is moving
    stop = _behavior_plan(NORMAL, 0.0, common_stop=True)
    BehaviorManagerNode._normal_plan(harness, stop)
    assert harness.plan_pub.messages[-1] is stop

    handoff = _behavior_plan(DYNAMIC, 0.0)
    handoff.active = False
    handoff.handoff_ready = True
    BehaviorManagerNode._dynamic_plan(harness, handoff)
    assert harness.selector.selected == NORMAL
    assert harness._awaiting_normal_after_handoff
