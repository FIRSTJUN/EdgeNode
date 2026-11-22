"""Launch wiring and ownership checks, without starting operational nodes."""
import importlib.util
from pathlib import Path
from unittest.mock import patch
import pytest
from launch import LaunchContext
from launch_ros.actions import Node

spec = importlib.util.spec_from_file_location('autonomy', Path(__file__).parents[1] / 'launch/autonomy_legacy_development.launch.py')
autonomy = importlib.util.module_from_spec(spec)
spec.loader.exec_module(autonomy)


def context(mode='apf', localization='true'):
    c = LaunchContext()
    c.launch_configurations.update(planning_mode=mode, start_localization=localization, start_safety_shadow='true',
        map_dir='/workspace/local_data/kcity_mgeo', model_path='/workspace/yolo26n.pt',
        safety_shadow_config='/workspace/ros2_ws/src/edgenode_perception/config/avoidance_shadow.yaml',
        fusion_config='/workspace/ros2_ws/src/edgenode_perception/config/pedestrian_fusion.yaml',
        camera_calibration_path='', fusion_evidence_path='', evidence_path='',simple_evidence_path='',
        normal_driving_qualification_path='',normal_drive_speed_cap_kmh='2.0',normal_drive_duration_s='10.0',
        simulation_drive_mode='false',simulation_external_ctrl_confirmed='false',
        morai_function_test_mode='false',morai_overtake_enabled='false',
        occupancy_topic='/perception/lane_occupancy')
    return c


@pytest.mark.parametrize('mode,localization,count', [('normal','true',7), ('apf','true',8), ('apf','false',7),('apf_simple','true',8),('apf_lane','true',11)])
def test_single_control_and_planning(mode, localization, count):
    with patch.object(autonomy, 'preflight') as preflight, patch.object(autonomy,'acquire_safety_lock'):
        actions = autonomy.configure(context(mode, localization))
    nodes = [n for n in actions if isinstance(n, Node)]
    assert len(nodes) == count
    executables = [n.node_executable for n in nodes]
    assert executables.count('legacy_control_node') == executables.count('legacy_planning_node') == 1
    assert not any('apf_drive' in x or x == 'lane_maneuver_shadow' for x in executables)
    assert ('apf_planning_provider' in executables) == (mode != 'normal')
    assert ('lane_detection_node' in executables)==(mode=='apf_lane')
    assert ('person_detector_node' in executables)==(mode=='apf_lane')
    assert executables.count('lane_occupancy_node')==1
    assert executables.count('avoidance_input_diagnostics')==1
    assert executables.count('safety_input_monitor')==1
    preflight.assert_called_once_with(localization == 'true', mode != 'normal', '/perception/lane_occupancy',mode not in ('apf','apf_simple'),safety_shadow=True)


def test_invalid_mode_and_occupied_chain_do_not_launch():
    with pytest.raises(RuntimeError):
        autonomy.configure(context('typo'))
    with patch.object(autonomy, 'preflight', side_effect=RuntimeError('occupied')):
        with pytest.raises(RuntimeError, match='occupied'):
            autonomy.configure(context())


@pytest.mark.parametrize('apf', [False, True])
def test_preflight_refuses_live_duplicate_and_accepts_retained_localization(apf):
    import rclpy
    rclpy.init()
    node = rclpy.create_node('bringup_ownership_fixture')
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float32
    odom = node.create_publisher(Odometry, '/localization/odometry', 1)
    try:
        with patch.object(rclpy, 'spin_once', side_effect=AssertionError('executor forbidden')):
            autonomy.preflight(False, apf)
            with pytest.raises(RuntimeError, match='/localization/odometry'):
                autonomy.preflight(True, apf)
        speed = node.create_publisher(Float32, '/planning/target_speed', 1)
        try:
            with pytest.raises(RuntimeError, match='/planning/target_speed'):
                autonomy.preflight(False, apf)
        finally:
            node.destroy_publisher(speed)
    finally:
        node.destroy_publisher(odom)
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('mode', ['normal', 'apf'])
def test_graph_error_aborts_configure_and_cleans_up(mode):
    from rclpy.node import Node as ROSNode
    original_destroy = ROSNode.destroy_node
    destroyed = []
    def destroy(node):
        destroyed.append(node.get_name())
        return original_destroy(node)
    with patch.object(ROSNode, 'count_publishers', side_effect=RuntimeError('graph unavailable')), \
         patch.object(ROSNode, 'destroy_node', destroy), \
         patch.object(autonomy, 'Node') as operational_node:
        with pytest.raises(RuntimeError, match='preflight failed.*graph unavailable'):
            autonomy.configure(context(mode))
        operational_node.assert_not_called()
    assert destroyed == ['autonomy_bringup_preflight']


def test_safety_gate_cannot_launch_without_its_shadow_inputs():
    c=context('normal');c.launch_configurations['start_safety_shadow']='false'
    with patch.object(autonomy,'Node') as nodes:
        with pytest.raises(RuntimeError,match='safety gate requires'):
            autonomy.configure(c)
        nodes.assert_not_called()


def test_bringup_starts_parked_with_gate_on_and_overtake_off():
    with patch.object(autonomy,'preflight'),patch.object(autonomy,'acquire_safety_lock'), \
         patch.object(autonomy,'Node',wraps=Node) as factory:
        autonomy.configure(context('normal'))
    call=next(c for c in factory.call_args_list if c.kwargs['executable']=='legacy_planning_node')
    override=call.kwargs['parameters'][-1]
    assert override['control_integration_enabled'] is True
    assert override['enable_drive'] is False
    assert override['overtake_execution_enabled'] is False
    assert override['max_drive_speed_kmh'] == 2.
    assert override['drive_duration_sec'] == 10.


def test_normal_qualification_is_shared_by_occupancy_and_shadow():
    c=context('normal');c.launch_configurations['normal_driving_qualification_path']='/fixture/reviewed.json'
    with patch.object(autonomy,'preflight'),patch.object(autonomy,'acquire_safety_lock'), \
         patch('edgenode_perception.apf_simple_evidence.load_simple_evidence',
               return_value=({'max_ego_speed_mps':1.},[])), \
         patch.object(autonomy,'Node',wraps=Node) as factory:
        autonomy.configure(c)
    calls={v.kwargs['executable']:v.kwargs['parameters'] for v in factory.call_args_list}
    assert calls['lane_occupancy_node'][-1]['simple_evidence_path']=='/fixture/reviewed.json'
    assert calls['avoidance_input_diagnostics'][-1]['qualification_file']=='/fixture/reviewed.json'


def test_simulation_mode_uses_single_existing_command_chain_and_starts_disabled():
    c=context('normal');c.launch_configurations.update(simulation_drive_mode='true',simulation_external_ctrl_confirmed='true')
    with patch.object(autonomy,'preflight'),patch.object(autonomy,'acquire_safety_lock'), \
         patch.object(autonomy,'Node',wraps=Node) as factory:
        autonomy.configure(c)
    calls=[v.kwargs for v in factory.call_args_list]
    assert sum(v['executable']=='legacy_control_node' for v in calls)==1
    assert sum(v['executable']=='legacy_planning_node' for v in calls)==1
    plan=next(v for v in calls if v['executable']=='legacy_planning_node')['parameters'][-1]
    ctrl=next(v for v in calls if v['executable']=='legacy_control_node')['parameters'][-1]
    assert plan['simulation_drive_mode'] and not plan['enable_drive'] and not plan['overtake_execution_enabled']
    assert ctrl==dict(simulation_drive_mode=True,morai_function_test_mode=False,morai_overtake_enabled=False,path_selection_enabled=False)


@pytest.mark.parametrize('key,value',[('simulation_external_ctrl_confirmed','false'),
    ('planning_mode','apf'),('normal_drive_speed_cap_kmh','3.'),('normal_drive_duration_s','11.')])
def test_invalid_simulation_trial_refuses_start(key,value):
    c=context('normal');c.launch_configurations.update(simulation_drive_mode='true',simulation_external_ctrl_confirmed='true')
    c.launch_configurations[key]=value
    with patch.object(autonomy,'Node') as factory:
        with pytest.raises(RuntimeError):autonomy.configure(c)
        factory.assert_not_called()


def test_function_mode_wires_existing_lidar_and_trial_without_certificate_path():
    c=context('normal');c.launch_configurations.update(simulation_drive_mode='true',
        simulation_external_ctrl_confirmed='true',morai_function_test_mode='true')
    with patch.object(autonomy,'preflight'),patch.object(autonomy,'acquire_safety_lock'), \
         patch('edgenode_perception.apf_simple_evidence.load_simple_evidence') as loader, \
         patch.object(autonomy,'Node',wraps=Node) as factory:
        autonomy.configure(c)
    loader.assert_not_called()
    calls={v.kwargs['executable']:v.kwargs['parameters'][-1] for v in factory.call_args_list}
    assert calls['legacy_planning_node']['morai_function_test_mode'] is True
    assert 'max_drive_speed_kmh' not in calls['legacy_planning_node']
    assert 'drive_duration_sec' not in calls['legacy_planning_node']
    assert calls['legacy_control_node']['morai_function_test_mode'] is True
    assert calls['lane_occupancy_node']['morai_function_test_mode'] is True
    assert calls['lane_occupancy_node']['simple_evidence_path']==''
    assert calls['lane_occupancy_node']['simulation_self_filter_config'].endswith('vehicle_self_filter.candidate.yaml')


def test_function_mode_cannot_be_enabled_outside_simulation():
    c=context('normal');c.launch_configurations['morai_function_test_mode']='true'
    with patch.object(autonomy,'Node') as factory:
        with pytest.raises(RuntimeError):autonomy.configure(c)
        factory.assert_not_called()


@pytest.mark.parametrize('fault',['missing','invalid','speed','nan','duration','mode'])
def test_bad_normal_setup_never_starts_nodes(fault):
    c=context('normal');c.launch_configurations['normal_driving_qualification_path']='/fixture/reviewed.json'
    evidence,errors={'max_ego_speed_mps':1.},[]
    if fault=='missing':evidence,errors={},['SIMPLE_EVIDENCE_MISSING']
    if fault=='invalid':evidence,errors={},['SIMPLE_EVIDENCE_INVALID']
    if fault=='speed':c.launch_configurations['normal_drive_speed_cap_kmh']='10.'
    if fault=='nan':c.launch_configurations['normal_drive_speed_cap_kmh']='nan'
    if fault=='duration':c.launch_configurations['normal_drive_duration_s']='0'
    if fault=='mode':c.launch_configurations['planning_mode']='apf'
    with patch('edgenode_perception.apf_simple_evidence.load_simple_evidence',return_value=(evidence,errors)), \
         patch.object(autonomy,'Node') as factory:
        with pytest.raises(RuntimeError):autonomy.configure(c)
        factory.assert_not_called()


def test_overtake_requires_function_mode_and_wires_single_control_and_existing_generator():
    c=context('normal');c.launch_configurations['morai_overtake_enabled']='true'
    with pytest.raises(RuntimeError):autonomy.configure(c)
    c.launch_configurations.update(simulation_drive_mode='true',simulation_external_ctrl_confirmed='true',morai_function_test_mode='true')
    with patch.object(autonomy,'preflight'),patch.object(autonomy,'acquire_safety_lock'),patch.object(autonomy,'Node',wraps=Node) as factory:
        autonomy.configure(c)
    calls=[v.kwargs for v in factory.call_args_list]
    assert sum(v['executable']=='legacy_control_node' for v in calls)==1
    ctrl=next(v for v in calls if v['executable']=='legacy_control_node')['parameters'][-1]
    assert ctrl['morai_overtake_enabled'] and not ctrl['path_selection_enabled']
    shadow=next(v for v in calls if v['executable']=='avoidance_input_diagnostics')['parameters']
    assert any(p.get('shadow_partial_overtake_preview') is True for p in shadow if isinstance(p,dict))
