"""Add independent Phase C tracking to the preserved modular A/B stack."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    ab_launch = os.path.join(
        get_package_share_directory('edgenode_behavior_manager'),
        'launch', 's4_modular_ab.launch.py')
    construction_config = os.path.join(
        get_package_share_directory('edgenode_construction'),
        'config', 'kcity_construction.yaml')
    dynamic_config = os.path.join(
        get_package_share_directory('edgenode_dynamic_behavior'),
        'config', 'dynamic_behavior.yaml')
    traffic_catalog = os.path.join(
        get_package_share_directory('edgenode_planning'),
        'config', 'kcity_traffic_signals.json')
    env = {'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}
    construction_runtime = PythonExpression([
        "'", LaunchConfiguration('enable_construction'), "'.lower() == 'true' or '",
        LaunchConfiguration('enable_construction_visualization'),
        "'.lower() == 'true'",
    ])
    school_runtime = PythonExpression([
        "'", LaunchConfiguration('enable_school_zone'), "'.lower() == 'true' or '",
        LaunchConfiguration('enable_school_zone_visualization'),
        "'.lower() == 'true'",
    ])
    pedestrian_runtime = PythonExpression([
        "'", LaunchConfiguration('enable_pedestrian'), "'.lower() == 'true' or '",
        LaunchConfiguration('enable_pedestrian_visualization'),
        "'.lower() == 'true'",
    ])
    traffic_light_runtime = PythonExpression([
        "'", LaunchConfiguration('enable_traffic_light'), "'.lower() == 'true' or '",
        LaunchConfiguration('enable_traffic_light_visualization'),
        "'.lower() == 'true'",
    ])
    camera_runtime = IfCondition(PythonExpression([
        "'", LaunchConfiguration('enable_construction'), "'.lower() == 'true' or '",
        LaunchConfiguration('enable_construction_visualization'), "'.lower() == 'true' or '",
        LaunchConfiguration('enable_school_zone'), "'.lower() == 'true' or '",
        LaunchConfiguration('enable_school_zone_visualization'),
        "'.lower() == 'true' or '",
        LaunchConfiguration('enable_pedestrian'), "'.lower() == 'true' or '",
        LaunchConfiguration('enable_pedestrian_visualization'),
        "'.lower() == 'true' or '",
        LaunchConfiguration('enable_traffic_light'), "'.lower() == 'true' or '",
        LaunchConfiguration('enable_traffic_light_visualization'),
        "'.lower() == 'true'",
    ]))
    return LaunchDescription([
        DeclareLaunchArgument('enable_drive', default_value='false'),
        DeclareLaunchArgument('enable_construction', default_value='false'),
        DeclareLaunchArgument(
            'enable_construction_visualization', default_value='false'),
        DeclareLaunchArgument('enable_school_zone', default_value='false'),
        DeclareLaunchArgument(
            'enable_school_zone_visualization', default_value='false'),
        DeclareLaunchArgument('enable_pedestrian', default_value='false'),
        DeclareLaunchArgument('enable_crosswalk_lidar', default_value='false'),
        DeclareLaunchArgument(
            'enable_pedestrian_visualization', default_value='false'),
        DeclareLaunchArgument('enable_overtaking', default_value='false'),
        DeclareLaunchArgument('enable_traffic_light', default_value='false'),
        DeclareLaunchArgument(
            'enable_traffic_light_visualization', default_value='false'),
        DeclareLaunchArgument(
            'enable_overload_diagnostics', default_value='false'),
        DeclareLaunchArgument('dynamic_config', default_value=dynamic_config),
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
                'enable_construction': LaunchConfiguration(
                    'enable_construction'),
                'enable_school_zone': LaunchConfiguration(
                    'enable_school_zone'),
                'enable_pedestrian': LaunchConfiguration(
                    'enable_pedestrian'),
                'enable_crosswalk_lidar': LaunchConfiguration(
                    'enable_crosswalk_lidar'),
                'enable_overtaking': LaunchConfiguration(
                    'enable_overtaking'),
                'enable_traffic_light': LaunchConfiguration(
                    'enable_traffic_light'),
                'enable_overload_diagnostics': LaunchConfiguration(
                    'enable_overload_diagnostics'),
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
        Node(
            package='edgenode_dynamic_behavior',
            executable='dynamic_behavior_node',
            condition=IfCondition(LaunchConfiguration('enable_overtaking')),
            parameters=[LaunchConfiguration('dynamic_config')],
            additional_env=env,
            output='screen'),
        Node(
            package='edgenode_recognition',
            executable='shared_camera_perception',
            name='shared_camera_perception',
            condition=camera_runtime,
            parameters=[{
                'enable_construction_model': ParameterValue(
                    construction_runtime, value_type=bool),
                'enable_school_zone_model': ParameterValue(
                    school_runtime, value_type=bool),
                'enable_person_model': ParameterValue(
                    pedestrian_runtime, value_type=bool),
                'enable_traffic_light_model': ParameterValue(
                    traffic_light_runtime, value_type=bool),
                'model_path': '/workspace/models/sign_cone_v3/best.pt',
                'school_zone_model_path':
                    '/workspace/runs/school_zone/school_zone_v1/weights/best.pt',
                'person_model_path': '/workspace/yolo26n.pt',
                'traffic_light_model_path':
                    '/workspace/models/traffic_light_left_turn/train_v1/weights/best.pt',
                'camera_topic': '/camera/image/compressed',
                'expected_frame_id': 'Camera-4',
                'device': '0',
                'confidence': 0.25,
                'image_size': 640,
                'max_fps': 5.0,
                'high_resolution_roi': True,
                'visualization_enabled': ParameterValue(
                    LaunchConfiguration('enable_construction_visualization'),
                    value_type=bool),
                'school_zone_visualization_enabled': ParameterValue(
                    LaunchConfiguration('enable_school_zone_visualization'),
                    value_type=bool),
                'person_visualization_enabled': ParameterValue(
                    LaunchConfiguration('enable_pedestrian_visualization'),
                    value_type=bool),
                'traffic_light_visualization_enabled': ParameterValue(
                    LaunchConfiguration('enable_traffic_light_visualization'),
                    value_type=bool),
                'school_zone_max_fps': 5.0,
                'person_max_fps': 8.0,
                'traffic_light_max_fps': 5.0,
                'traffic_light_confidence': 0.5,
                'person_confidence': 0.35,
                'person_post_nms_iou': 0.5,
                'morai_pavement_exit': True,
                'half_precision': True,
            }], additional_env=env, output='screen'),
        Node(
            package='edgenode_planning',
            executable='traffic_light_safety_node',
            condition=IfCondition(LaunchConfiguration('enable_traffic_light')),
            parameters=[{
                'association_file': traffic_catalog,
                'mgeo_dir': '/workspace/local_data/kcity_mgeo',
                'hdmap_dir': '/workspace/local_data/kcity_hdmap',
                'route_start_link_id': 'A219BS010380',
                'route_node_ids': [
                    'A119BS010174', 'A119BS010164', 'A119BS010702',
                    'A119BS010283', 'A119BS010227', 'A119BS010191',
                    'A119BS010147', 'A119BS010752', 'A119BS010142',
                    'A119BS010145', 'A119BS010206', 'A119BS010299',
                    'A119BS010312', 'A119BS010263', 'A119BS010341',
                    'A119BS010328', 'A119BS010260', 'A119BS010184',
                ],
                'maximum_clear_cap_kmh': 60.0,
                'input_timeout_sec': 0.5,
            }], additional_env=env, output='screen'),
        Node(
            package='edgenode_diagnostics',
            executable='overload_diagnostics_node',
            condition=IfCondition(
                LaunchConfiguration('enable_overload_diagnostics')),
            parameters=[{
                'output_dir': '/workspace/local_data/diagnostics',
                'construction_enabled': ParameterValue(
                    LaunchConfiguration('enable_construction'), value_type=bool),
                'school_zone_enabled': ParameterValue(
                    LaunchConfiguration('enable_school_zone'), value_type=bool),
                'pedestrian_enabled': ParameterValue(
                    LaunchConfiguration('enable_pedestrian'), value_type=bool),
                'crosswalk_lidar_enabled': ParameterValue(
                    LaunchConfiguration('enable_crosswalk_lidar'),
                    value_type=bool),
                'overtaking_enabled': ParameterValue(
                    LaunchConfiguration('enable_overtaking'), value_type=bool),
                'traffic_light_enabled': ParameterValue(
                    LaunchConfiguration('enable_traffic_light'), value_type=bool),
            }], additional_env=env, output='screen'),
        Node(
            package='edgenode_construction',
            executable='construction_node',
            condition=IfCondition(LaunchConfiguration('enable_construction')),
            parameters=[construction_config],
            additional_env=env,
            output='screen'),
        Node(
            package='edgenode_recognition',
            executable='school_zone_manager',
            condition=IfCondition(LaunchConfiguration('enable_school_zone')),
            parameters=[{'morai_pavement_exit': True}],
            additional_env=env,
            output='screen'),
        Node(
            package='edgenode_recognition',
            executable='person_safety_node',
            condition=IfCondition(LaunchConfiguration('enable_pedestrian')),
            parameters=[{
                'expected_frame_id': 'Camera-4',
                'expected_width': 1280,
                'expected_height': 960,
                'horizontal_fov_deg': 90.0,
                'camera_offset_x_m': 1.85,
                'dynamic_overtaking_enabled': ParameterValue(
                    LaunchConfiguration('enable_overtaking'), value_type=bool),
            }],
            additional_env=env,
            output='screen'),
    ])
