"""Run preserved Phase A plus independent Phase B through one atomic selector."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    env = {'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}
    static_config = os.path.join(
        get_package_share_directory('edgenode_static_avoidance'),
        'config', 'static_avoidance.yaml')
    school_exit_config = os.path.join(
        get_package_share_directory('edgenode_planning'),
        'config', 'kcity_school_exit.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('enable_drive', default_value='false'),
        DeclareLaunchArgument(
            'planning_profile_file',
            default_value='/workspace/config/s4_a/planning-normal-only-v3.yaml'),
        DeclareLaunchArgument(
            'dynamic_classification_enabled', default_value='false'),
        DeclareLaunchArgument('enable_construction', default_value='false'),
        DeclareLaunchArgument('enable_school_zone', default_value='false'),
        DeclareLaunchArgument('enable_pedestrian', default_value='false'),
        DeclareLaunchArgument('enable_crosswalk_lidar', default_value='false'),
        DeclareLaunchArgument('enable_overtaking', default_value='false'),
        DeclareLaunchArgument('enable_traffic_light', default_value='false'),
        DeclareLaunchArgument('enable_overload_diagnostics', default_value='false'),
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
                'enable_traffic_light': ParameterValue(
                    LaunchConfiguration('enable_traffic_light'), value_type=bool),
                'signal_catalog': os.path.join(
                    get_package_share_directory('edgenode_planning'),
                    'config', 'signal_catalog.json'),
                'behavior_plan_topic': '/behavior/normal/plan',
                'behavior_module_id': 'phase_a_normal',
                'behavior_selection_topic': '/behavior/selected_module',
                'external_speed_cap_enabled': ParameterValue(
                    LaunchConfiguration('enable_construction'), value_type=bool),
                'external_speed_cap_topic': '/construction/speed_cap',
                'external_speed_cap_source': 'construction',
                'school_zone_enabled': ParameterValue(
                    LaunchConfiguration('enable_school_zone'), value_type=bool),
                'school_zone_state_topic': '/school_zone/state',
                'school_zone_exit_file': school_exit_config,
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
            package='edgenode_planning',
            executable='crosswalk_lidar_safety_node',
            condition=IfCondition(
                LaunchConfiguration('enable_crosswalk_lidar')),
            parameters=[{
                'mgeo_dir': '/workspace/local_data/kcity_mgeo',
                'hdmap_dir': '/workspace/local_data/kcity_hdmap',
                'lidar_frame_topic': '/perception/lidar_frame',
                'selected_plan_topic': '/behavior/selected_plan',
            }], additional_env=env, output='screen'),
        Node(
            package='edgenode_behavior_manager',
            executable='behavior_manager_node', parameters=[{
                'external_speed_cap_enabled': ParameterValue(
                    LaunchConfiguration('enable_construction'), value_type=bool),
                'external_speed_cap_topic': '/construction/speed_cap',
                'external_speed_cap_source': 'construction',
                'school_zone_enabled': ParameterValue(
                    LaunchConfiguration('enable_school_zone'), value_type=bool),
                'school_zone_state_topic': '/school_zone/state',
                'pedestrian_enabled': ParameterValue(
                    LaunchConfiguration('enable_pedestrian'), value_type=bool),
                'pedestrian_speed_cap_topic': '/pedestrian/speed_cap',
                'crosswalk_lidar_enabled': ParameterValue(
                    LaunchConfiguration('enable_crosswalk_lidar'),
                    value_type=bool),
                'crosswalk_lidar_speed_cap_topic':
                    '/crosswalk_lidar/speed_cap',
                'dynamic_overtaking_enabled': ParameterValue(
                    LaunchConfiguration('enable_overtaking'), value_type=bool),
                'traffic_light_enabled': ParameterValue(
                    LaunchConfiguration('enable_traffic_light'), value_type=bool),
                'traffic_light_speed_cap_topic': '/traffic_light/speed_cap',
                'diagnostics_enabled': ParameterValue(
                    LaunchConfiguration('enable_overload_diagnostics'),
                    value_type=bool),
            }], output='screen'),
        Node(
            package='edgenode_control', executable='control_node',
            parameters=['/workspace/config/s4_a/control_node.yaml', {
                'behavior_plan_topic': '/behavior/selected_plan'}],
            additional_env=env, output='screen'),
    ])
