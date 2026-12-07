import json
from types import SimpleNamespace

from std_msgs.msg import String

from edgenode_normal_experiment.normal_node import NormalPlanningNode


def test_a_marks_b_and_d_as_external_without_changing_a_algorithm():
    calls = []
    harness = SimpleNamespace(
        avoidance_planner=SimpleNamespace(
            set_external_path_selected=lambda value: calls.append(value)))
    for module in ('phase_b_static', 'phase_d_dynamic', 'phase_a_normal'):
        NormalPlanningNode._behavior_selection(
            harness, String(data=json.dumps({'selected_module': module})))
    assert calls == [True, True, False]
