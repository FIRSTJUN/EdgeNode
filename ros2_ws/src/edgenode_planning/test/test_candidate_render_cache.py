"""Large diagnostic geometry must not delay live safety callbacks on HOLD."""
import json
from unittest.mock import patch

from visualization_msgs.msg import Marker
from edgenode_planning.avoidance_visualization import candidate_markers
from test_static_obstacle_node import node
from test_static_obstacle_planner import setup, enter


def test_hold_text_updates_do_not_rebuild_or_republish_fixed_candidates(node):
    planner, point, obstacle = setup()
    result = enter(planner, point, obstacle)
    with patch('edgenode_planning.planning_node.time.monotonic', return_value=1.) as clock, \
            patch('edgenode_planning.planning_node.candidate_markers', wraps=candidate_markers) as render:
        node.publish_avoidance(result)
        assert render.call_count == 1
        bulk = node.candidate_pub.publish.call_args.args[0]
        assert any(m.points for m in bulk.markers)
        clock.return_value = 1.1
        hold = dict(result, state='SENSOR_HOLD', stage='AVOID_ENTRY',
                    reason='S4_SENSOR_SENSOR_INPUT_TIMEOUT', blocked=True, points=())
        node.publish_avoidance(hold)
        state = node.candidate_pub.publish.call_args.args[0]
        assert render.call_count == 1 and [m.id for m in state.markers] == [0]
        assert 'S4_SENSOR_SENSOR_INPUT_TIMEOUT' in state.markers[0].text
        clock.return_value = 1.6
        node.publish_avoidance(hold)
        assert render.call_count == 1
        assert any(m.points for m in node.candidate_pub.publish.call_args.args[0].markers)
        # New candidates are published immediately, including old-ID deletion.
        clock.return_value = 1.61
        node.publish_avoidance(dict(result, candidates=()))
        assert render.call_count == 2
        assert any(m.action == Marker.DELETE for m in node.candidate_pub.publish.call_args.args[0].markers)


def test_not_ready_debug_keeps_runtime_fingerprint(node):
    node.publish_avoidance(dict(state='BLOCKED',points=(),blocked=True,
        reason='PLANNING_NOT_READY',active=False))

    control=json.loads(node.avoidance_control_state_pub.publish.call_args.args[0].data)
    assert control==dict(selected_strategy=None,state='BLOCKED',blocked=True,
        phase_f_longitudinal_preparation=False,
        phase_f_preparation_target_kmh=None,time_reacquisition=False,
        kinematic_time_hold=False,committed_path_braking_hold=False)
    debug=json.loads(node.avoidance_debug_pub.publish.call_args.args[0].data)
    assert debug['implementation_sha256']==node.avoidance_planner._implementation_sha256


def test_armed_debug_keeps_dynamic_completion_counter(node):
    result=dict(state='NORMAL',stage='NORMAL',points=[(0.,0.,0.),
        (1.,0.,0.)],blocked=False,active=True,dynamic_completed=1)
    with patch.object(node,'lane_candidate_visualization_allowed',
            return_value=False):
        node.publish_avoidance(result)

    debug=json.loads(node.avoidance_debug_pub.publish.call_args.args[0].data)
    assert debug['dynamic_completed']==1


def test_active_zero_speed_fixed_path_explicitly_retains_braking_steering(node):
    node.publish_avoidance(dict(state='AVOID_ENTRY',points=[(0.,0.,0.),
        (1.,0.,0.)],blocked=False,active=True,reason='',speed_cap_kmh=0.,
        selected_strategy='DYNAMIC_OVERTAKE'))
    control=json.loads(
        node.avoidance_control_state_pub.publish.call_args.args[0].data)
    assert control['committed_path_braking_hold'] is True
    assert control['blocked'] is False


def test_active_time_reacquisition_is_forwarded_only_on_bounded_control_state(node):
    node.publish_avoidance(dict(state='AVOID_ENTRY',points=[(0.,0.,0.),
        (1.,0.,0.)],blocked=False,active=True,speed_cap_kmh=4.,
        selected_strategy='DYNAMIC_OVERTAKE',dynamic_debug=dict(
            tracking_reacquisition=dict(active=True))))
    control=json.loads(
        node.avoidance_control_state_pub.publish.call_args.args[0].data)
    assert control['time_reacquisition'] is True
