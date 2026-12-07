"""Preserved ABC stack plus independent rear perception/tracking and D."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package = get_package_share_directory('edgenode_dynamic_overtake')
    abc_launch = os.path.join(
        get_package_share_directory('edgenode_dynamic_tracking'),
        'launch', 's4_modular_abc.launch.py')
    rear_config = os.path.join(package, 'config', 'rear_perception.yaml')
    d_config = os.path.join(package, 'config', 'dynamic_overtake.yaml')
    env = {'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}
    return LaunchDescription([
        DeclareLaunchArgument('enable_drive', default_value='false'),
        DeclareLaunchArgument('dynamic_control_enabled', default_value='false'),
        DeclareLaunchArgument(
            'planning_profile_file',
            default_value='/workspace/config/s4_a/planning-normal-only-v3.yaml'),
        DeclareLaunchArgument(
            'tracking_config',
            default_value='/workspace/config/s4_c/tracking.yaml'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(abc_launch),
            launch_arguments={
                'enable_drive': LaunchConfiguration('enable_drive'),
                'planning_profile_file': LaunchConfiguration(
                    'planning_profile_file'),
                'tracking_config': LaunchConfiguration('tracking_config'),
            }.items()),
        Node(
            package='edgenode_perception', executable='lidar_obstacle_node',
            name='rear_lidar_obstacle_node', parameters=[rear_config],
            remappings=[
                ('/perception/lidar_frame', '/perception/rear_lidar_frame'),
                ('/perception/lidar_diagnostics',
                 '/perception/rear_lidar_diagnostics'),
            ], additional_env=env, output='screen'),
        Node(
            package='edgenode_dynamic_tracking',
            executable='dynamic_tracking_node',
            name='rear_dynamic_tracking_node',
            parameters=[LaunchConfiguration('tracking_config'), {
                'lidar_frame_topic': '/perception/rear_lidar_frame',
                'high_body_observation_topic': '',
            }],
            remappings=[
                ('/dynamic_tracking/tracks', '/dynamic_overtake/rear_tracks'),
                ('/dynamic_tracking/reset', '/dynamic_overtake/rear_reset'),
            ], additional_env=env, output='screen'),
        Node(
            package='edgenode_dynamic_overtake',
            executable='dynamic_overtake_node',
            parameters=[d_config, {
                'control_enabled': ParameterValue(
                    LaunchConfiguration('dynamic_control_enabled'),
                    value_type=bool),
            }], additional_env=env, output='screen'),
    ])
