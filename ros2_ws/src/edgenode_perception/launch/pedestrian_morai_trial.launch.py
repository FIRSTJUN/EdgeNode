"""No operational nodes, no simulator command publisher; stage 3 is locked."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def configure(context):
    enabled = LaunchConfiguration('enabled').perform(context).lower() == 'true'
    stage = int(LaunchConfiguration('stage').perform(context))
    if stage not in (1, 2):
        raise RuntimeError('STAGE_3_BLOCKED: independent validation and road occupancy unavailable')
    record = LaunchConfiguration('stage_one_record').perform(context)
    if stage == 2 and enabled:
        from edgenode_perception.morai_trial import validate_stage_two
        if not validate_stage_two(record):
            raise RuntimeError('STAGE_2_BLOCKED: reviewed stationary stage-one log required')
    if not enabled:
        return []
    cfg = os.path.join(get_package_share_directory('edgenode_perception'), 'config', 'pedestrian_morai_trial.yaml')
    nodes = [Node(package='edgenode_perception', executable='pedestrian_morai_trial',
                  name='pedestrian_morai_trial', parameters=[cfg, {'enabled': True, 'stage': stage, 'stage_one_record': record}], output='screen')]
    if stage == 2:
        # Existing Control implementation, unchanged gains/safety constraints.
        # Every control diagnostic is remapped to prevent operational-topic pollution.
        control_cfg = os.path.join(get_package_share_directory('edgenode_control'), 'config', 'control.yaml')
        nodes.append(Node(package='edgenode_control', executable='control_node', name='control_node',
                          namespace='pedestrian_test', parameters=[control_cfg, {
                              'target_speed_topic':'/pedestrian_test/target_speed',
                              'local_path_topic':'/pedestrian_test/local_path',
                              'target_error_topic':'/pedestrian_test/target_error',
                              'ctrl_cmd_topic':'/pedestrian_test/ctrl_cmd',
                              'max_front_steer_normalized':.7}],
                          remappings=[('/control/'+n, '/pedestrian_test/control/'+n) for n in [
                              'steering_diagnostics', 'path_error', 'target_left', 'target_forward',
                              'pure_pursuit_steering', 'lookahead_distance']]))
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('enabled', default_value='false'),
                              DeclareLaunchArgument('stage', default_value='1'),
                              DeclareLaunchArgument('stage_one_record', default_value=''), OpaqueFunction(function=configure)])
