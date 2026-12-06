"""Run preserved Phase A plus independent Phase B through one atomic selector."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    env = {'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}
    static_config = os.path.join(
        get_package_share_directory('edgenode_static_avoidance'),
        'config', 'static_avoidance.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('enable_drive', default_value='false'),
        DeclareLaunchArgument(
            'planning_profile_file',
            default_value='/workspace/config/s4_a/planning-normal-only-v3.yaml'),
        DeclareLaunchArgument(
            'dynamic_classification_enabled', default_value='false'),
        Node(
            package='edgenode_localization', executable='localization_node',
            parameters=['/workspace/config/s4_a/localization_node.yaml'],
            additional_env=env, output='screen'),
        Node(
            package='edgenode_perception', executable='lidar_obstacle_node',
            parameters=['/workspace/config/s4_a/perception.yaml'],
            additional_env=env, output='screen'),
        Node(
            package='edgenode_normal_experiment', executable='normal_planning_node',
            parameters=[LaunchConfiguration('planning_profile_file'), {
                'enable_drive': ParameterValue(
                    LaunchConfiguration('enable_drive'), value_type=bool),
                'behavior_plan_topic': '/behavior/normal/plan',
                'behavior_module_id': 'phase_a_normal',
                'behavior_selection_topic': '/behavior/selected_module',
            }], additional_env=env, output='screen'),
        Node(
            package='edgenode_static_avoidance',
            executable='static_avoidance_node', parameters=[static_config, {
                'dynamic_classification_enabled': ParameterValue(
                    LaunchConfiguration('dynamic_classification_enabled'),
                    value_type=bool),
            }],
            additional_env=env, output='screen'),
        Node(
            package='edgenode_behavior_manager',
            executable='behavior_manager_node', output='screen'),
        Node(
            package='edgenode_control', executable='control_node',
            parameters=['/workspace/config/s4_a/control_node.yaml', {
                'behavior_plan_topic': '/behavior/selected_plan'}],
            additional_env=env, output='screen'),
    ])
