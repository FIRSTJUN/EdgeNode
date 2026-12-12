"""Add independent Phase C tracking to the preserved modular A/B stack."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ab_launch = os.path.join(
        get_package_share_directory('edgenode_behavior_manager'),
        'launch', 's4_modular_ab.launch.py')
    env = {'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}
    return LaunchDescription([
        DeclareLaunchArgument('enable_drive', default_value='false'),
        DeclareLaunchArgument(
            'planning_profile_file',
            default_value='/workspace/config/s4_a/planning-normal-only-v3.yaml'),
        DeclareLaunchArgument(
            'tracking_config',
            default_value='/workspace/config/s4_c/tracking.yaml'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ab_launch),
            launch_arguments={
                'enable_drive': LaunchConfiguration('enable_drive'),
                'planning_profile_file': LaunchConfiguration(
                    'planning_profile_file'),
                'dynamic_classification_enabled': 'true',
            }.items()),
        Node(
            package='edgenode_dynamic_tracking',
            executable='dynamic_tracking_node',
            parameters=[LaunchConfiguration('tracking_config'), {
                'lidar_frame_topic': '/phase_bc/lidar_frame',
                'high_body_observation_topic': '/perception/high_body_frame',
            }],
            additional_env=env,
            output='screen'),
    ])
