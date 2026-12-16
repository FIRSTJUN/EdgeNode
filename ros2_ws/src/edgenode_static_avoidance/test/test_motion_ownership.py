import json
from types import SimpleNamespace

from builtin_interfaces.msg import Time
from edgenode_behavior_msgs.msg import BehaviorPlan
from geometry_msgs.msg import PoseStamped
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


def test_terminal_candidate_release_allows_same_static_track_to_retry():
    node = object.__new__(StaticAvoidanceNode)
    node._output_active = True
    node._approach_active = False
    node._candidate_attempt_identity = (
        'STATIC', (('tracker-session', 7),))
    node.generation = 3
    published = []
    node.publisher = SimpleNamespace(publish=published.append)
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=Time))
    node.get_logger = lambda: SimpleNamespace(warning=lambda message: None)

    node._publish_inactive('SELECTED_BODY_OR_BOUNDARY_RISK')

    assert len(published) == 1
    assert published[0].reason == 'SELECTED_BODY_OR_BOUNDARY_RISK'
    assert node._candidate_attempt_identity is None
    assert not node._output_active
    assert not node._approach_active


def test_approach_speed_cannot_rise_when_lattice_becomes_active():
    node = object.__new__(StaticAvoidanceNode)
    node.generation = 0
    node._output_active = False
    node._approach_active = False
    node._static_speed_ceiling_kmh = None
    node._control_horizon_m = 80.0
    node.publisher = SimpleNamespace(messages=[], publish=lambda message: node.publisher.messages.append(message))
    node.generator = SimpleNamespace(config=SimpleNamespace(avoidance_speed_kmh=20.0))
    source = BehaviorPlan()
    source.header.frame_id = 'map'
    source.path.header.frame_id = 'map'
    source.path.poses = [PoseStamped(), PoseStamped()]
    source.module_id = 'phase_a_normal'
    source.active = True
    source.valid = True
    source.target_speed_kmh = 60.0
    source.target_error = 0.0
    node._normal_behavior_plan = source
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: Time()))

    node._publish_approach()
    assert node.publisher.messages[-1].target_speed_kmh == 20.0

    plan = SimpleNamespace(
        stations_m=(0.0, 1.0),
        points=((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
        profile=SimpleNamespace(
            entry_start_m=10.0, entry_end_m=20.0,
            return_start_m=30.0, return_end_m=40.0))
    active = SimpleNamespace(plan=plan, generation=1)
    node._publish_active(active, 0.0, 45.0)

    assert node.publisher.messages[-1].target_speed_kmh == 20.0


def test_static_speed_ceiling_only_decreases_until_handoff():
    node = object.__new__(StaticAvoidanceNode)
    node._static_speed_ceiling_kmh = None

    assert node._held_static_speed(30.0) == 30.0
    assert node._held_static_speed(18.0) == 18.0
    assert node._held_static_speed(25.0) == 18.0
