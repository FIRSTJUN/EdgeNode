import pytest
from edgenode_bringup.safety_shadow import attachment_plan,acquire_safety_lock


def baseline():
    return {'/planning/target_speed':['planning_node'],'/ctrl_cmd':['control_node'],
            '/planning/global_path':['planning_node'],'/planning/local_path':['planning_node']}


def test_only_missing_diagnostics_start_and_command_nodes_are_never_created():
    result=attachment_plan(baseline(),{'planning_node','control_node'})
    assert result==dict(lane_occupancy_node=True,avoidance_input_diagnostics=True,safety_input_monitor=True)


def test_existing_single_diagnostics_are_reused():
    p=baseline();p.update({'/perception/lane_occupancy':['lane_occupancy_node'],
        '/planning/avoidance_shadow':['avoidance_input_diagnostics'],
        '/planning/safety_input_status':['safety_input_monitor']})
    result=attachment_plan(p,{'lane_occupancy_node','avoidance_input_diagnostics','safety_input_monitor'})
    assert not any(result.values())


@pytest.mark.parametrize('fault',['duplicate','unexpected','misconfigured','command_missing'])
def test_bad_owner_is_rejected_before_any_launch(fault):
    p=baseline();names=set()
    if fault=='duplicate':p['/planning/avoidance_shadow']=['avoidance_input_diagnostics']*2
    if fault=='unexpected':p['/planning/avoidance_shadow']=['other']
    if fault=='misconfigured':names.add('avoidance_input_diagnostics')
    if fault=='command_missing':p['/ctrl_cmd']=[]
    with pytest.raises(RuntimeError):attachment_plan(p,names)


def test_interprocess_lock_refuses_second_launch_owner(tmp_path):
    a=acquire_safety_lock(str(tmp_path/'shadow.lock'))
    try:
        with pytest.raises(RuntimeError):acquire_safety_lock(str(tmp_path/'shadow.lock'))
    finally:a.close()
