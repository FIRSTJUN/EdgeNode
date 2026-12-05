"""Unchanged Phase A planner routed through the exclusive behavior manager."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    env = {'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}
    return LaunchDescription([
        DeclareLaunchArgument('enable_drive', default_value='false'),
        DeclareLaunchArgument(
            'planning_profile_file',
            default_value='/workspace/config/s4_a/planning-normal-only-v3.yaml'),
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
                    LaunchConfiguration('enable_drive'), value_type=bool)}],
            remappings=[
                ('/planning/local_path', '/behavior/normal/local_path'),
                ('/planning/target_speed', '/behavior/normal/target_speed'),
                ('/planning/target_error', '/behavior/normal/target_error'),
                ('/planning/avoidance_state', '/behavior/normal/avoidance_state'),
            ], additional_env=env, output='screen'),
        Node(
            package='edgenode_behavior_manager',
            executable='behavior_manager_node', output='screen'),
        Node(
            package='edgenode_control', executable='control_node',
            parameters=['/workspace/config/s4_a/control_node.yaml'],
            additional_env=env, output='screen'),
    ])
