from edgenode_planning.planning_node import PlanningNode


def test_only_phase_a_path_failures_are_excluded_from_common_stop_authority():
    for reason in (
        'NORMAL_ROAD_CONTAINMENT_UNPROVEN',
        'PLANNING_NOT_READY',
        'WAIT_FRESH_VALIDATION',
    ):
        assert PlanningNode._behavior_path_specific_stop(reason)

    for reason in ('S4_SENSOR_STALE', 'DRIVE_DISABLED', 'GOAL_REACHED'):
        assert not PlanningNode._behavior_path_specific_stop(reason)
