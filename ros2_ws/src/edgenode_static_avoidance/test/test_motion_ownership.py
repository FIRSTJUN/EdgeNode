import json
from types import SimpleNamespace

from std_msgs.msg import String

from edgenode_static_avoidance.node import StaticAvoidanceNode


class _Index:
    def project(self, point):
        return 42.0


def _active():
    return SimpleNamespace(
        plan=object(),
        pair=SimpleNamespace(original_index=_Index()),
    )


def test_actual_motion_owner_uses_dedicated_selection_topic_payload():
    node = object.__new__(StaticAvoidanceNode)
    node._actual_selected_module = 'phase_a_normal'

    node._selection(String(data=json.dumps({
        'selected_module': 'phase_d_dynamic',
    })))

    assert node._actual_selected_module == 'phase_d_dynamic'


def test_invalid_motion_owner_payload_does_not_change_authority():
    node = object.__new__(StaticAvoidanceNode)
    node._actual_selected_module = 'phase_a_normal'

    node._selection(String(data='not-json'))
    node._selection(String(data=json.dumps({
        'selected_module': 'untrusted_module',
    })))

    assert node._actual_selected_module == 'phase_a_normal'


def test_unselected_diverged_candidate_reanchors_from_current_pose():
    node = object.__new__(StaticAvoidanceNode)
    node.active = _active()
    node._actual_selected_module = 'phase_d_dynamic'
    node._active_previous_pose = (0.0, 0.0, 0.0)
    node._path_pose_compatible = lambda plan, station, pose: False
    calls = []
    node._switch_to_validated_alternative = (
        lambda pose, obstacles, targets: calls.append(
            (pose, obstacles, targets)) or True)
    node.get_logger = lambda: SimpleNamespace(info=lambda message: None)

    handled = node._reanchor_unselected_active(
        (1.0, 2.0, 0.0), ('obstacle',), ('target',))

    assert handled
    assert calls == [((1.0, 2.0, 0.0), ('obstacle',), ('target',))]
    assert node.active is not None


def test_selected_static_candidate_is_not_reanchored_by_owner_gate():
    node = object.__new__(StaticAvoidanceNode)
    node.active = _active()
    node._actual_selected_module = 'phase_b_static'
    node._path_pose_compatible = lambda *args: False
    node._switch_to_validated_alternative = lambda *args: (_ for _ in ()).throw(
        AssertionError('selected B must retain its normal active-plan policy'))

    assert not node._reanchor_unselected_active(
        (1.0, 2.0, 0.0), (), ())


def test_failed_unselected_reanchor_releases_diverged_candidate():
    node = object.__new__(StaticAvoidanceNode)
    node.active = _active()
    node._actual_selected_module = 'phase_a_normal'
    node._active_previous_pose = (0.0, 0.0, 0.0)
    node._path_pose_compatible = lambda plan, station, pose: False
    node._switch_to_validated_alternative = lambda *args: False
    node.get_logger = lambda: SimpleNamespace(info=lambda message: None)
    reasons = []
    node._publish_inactive = reasons.append

    assert node._reanchor_unselected_active(
        (1.0, 2.0, 0.0), (), ())
    assert node.active is None
    assert node._active_previous_pose is None
    assert reasons == ['UNSELECTED_PATH_DIVERGED']
