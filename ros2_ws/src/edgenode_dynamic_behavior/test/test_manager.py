from types import SimpleNamespace

from edgenode_behavior_msgs.msg import BehaviorPlan
from geometry_msgs.msg import PoseStamped

from edgenode_dynamic_behavior.manager import (
    ABCDBehaviorManager, DYNAMIC, STATIC)


class _Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def _motion_plan(module, reason):
    message = BehaviorPlan()
    message.header.frame_id = 'map'
    message.module_id = module
    message.active = True
    message.valid = True
    message.handoff_ready = False
    message.path.header.frame_id = 'map'
    message.path.poses = [PoseStamped(), PoseStamped()]
    message.target_speed_kmh = 20.0
    message.target_error = 0.0
    message.reason = reason
    return message


def _harness(*, static_admitted, selected=DYNAMIC):
    selections = []
    return SimpleNamespace(
        selected=selected,
        static_approach=False,
        static_motion_ready=False,
        normal_common_stop=False,
        awaiting_normal=False,
        plan_pub=_Publisher(),
        _motion_usable=ABCDBehaviorManager._motion_usable,
        _static_admitted=lambda: static_admitted,
        _publish_selection=selections.append,
        selections=selections,
    )


def test_validated_static_plan_preempts_dynamic_without_duplicate_admission():
    harness = _harness(static_admitted=False)
    static = _motion_plan(STATIC, 'STATIC_APPROACH')

    ABCDBehaviorManager._static(harness, static)

    assert harness.selected == STATIC
    assert harness.static_motion_ready
    assert harness.selections == ['STATIC_APPROACH']
    assert harness.plan_pub.messages == [static]


def test_normal_owner_waits_for_independent_static_admission():
    harness = _harness(static_admitted=False, selected='phase_a_normal')
    static = _motion_plan(STATIC, 'STATIC_APPROACH')

    ABCDBehaviorManager._static(harness, static)

    assert harness.selected == 'phase_a_normal'
    assert not harness.static_motion_ready
    assert harness.selections == []
    assert harness.plan_pub.messages == []


def test_admitted_static_plan_preempts_dynamic_safe_following():
    harness = _harness(static_admitted=True)
    static = _motion_plan(STATIC, 'STATIC_APPROACH')

    ABCDBehaviorManager._static(harness, static)

    assert harness.selected == STATIC
    assert harness.static_motion_ready
    assert not harness.awaiting_normal
    assert harness.selections == ['STATIC_APPROACH']
    assert harness.plan_pub.messages == [static]


def test_dynamic_plan_cannot_overwrite_static_plan_after_preemption():
    harness = _harness(static_admitted=True)
    static = _motion_plan(STATIC, 'STATIC_APPROACH')
    dynamic = _motion_plan(DYNAMIC, 'D_SAFE_FOLLOWING')

    ABCDBehaviorManager._static(harness, static)
    ABCDBehaviorManager._dynamic(harness, dynamic)

    assert harness.selected == STATIC
    assert harness.plan_pub.messages == [static]


def test_normal_common_stop_still_suppresses_positive_static_plan():
    harness = _harness(static_admitted=True)
    harness.normal_common_stop = True
    static = _motion_plan(STATIC, 'STATIC_APPROACH')

    ABCDBehaviorManager._static(harness, static)

    assert harness.selected == STATIC
    assert harness.plan_pub.messages == []
