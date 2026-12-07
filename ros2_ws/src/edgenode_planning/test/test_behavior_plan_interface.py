from edgenode_planning.planning_node import PlanningNode
from types import SimpleNamespace


def test_only_phase_a_path_failures_are_excluded_from_common_stop_authority():
    for reason in (
        'NORMAL_ROAD_CONTAINMENT_UNPROVEN',
        'PLANNING_NOT_READY',
        'WAIT_FRESH_VALIDATION',
    ):
        assert PlanningNode._behavior_path_specific_stop(reason)

    for reason in ('S4_SENSOR_STALE', 'DRIVE_DISABLED', 'GOAL_REACHED'):
        assert not PlanningNode._behavior_path_specific_stop(reason)


def test_external_atomic_owner_neutralizes_only_a_local_not_ready_state():
    normal = PlanningNode._planning_not_ready_result(
        SimpleNamespace(external_path_selected=False))
    external = PlanningNode._planning_not_ready_result(
        SimpleNamespace(external_path_selected=True))
    assert normal['blocked'] and normal['reason'] == 'PLANNING_NOT_READY'
    assert not external['blocked']
    assert external['state'] == 'NORMAL'
    assert external['reason'] == 'EXTERNAL_PATH_SELECTED'
