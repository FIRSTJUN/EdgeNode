"""Disarmed planning baseline with route-editor input and camera restrictions."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def config(package, filename):
    return str(Path(get_package_share_directory(package)) / 'config' / filename)


def generate_launch_description():
    limits = {'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}
    return LaunchDescription([
        DeclareLaunchArgument('trial_timer_enabled', default_value='true'),
        DeclareLaunchArgument('drive_duration_sec', default_value='15.0'),
        DeclareLaunchArgument('morai_camera_first_unreviewed', default_value='false'),
        DeclareLaunchArgument('morai_unprotected_right', default_value='false'),
        DeclareLaunchArgument('morai_small_signal_recovery', default_value='false'),
        DeclareLaunchArgument('morai_pavement_exit', default_value='false'),
        DeclareLaunchArgument('signal_catalog', default_value=''),
        DeclareLaunchArgument('speed_sign_enabled', default_value='false'),
        DeclareLaunchArgument('morai_speed_sign_distance_demo', default_value='false'),
        DeclareLaunchArgument('speed_sign_hold_distance_m', default_value='100.0'),
        DeclareLaunchArgument('max_drive_speed_kmh', default_value=PythonExpression([
            "50.0 if '", LaunchConfiguration('morai_speed_sign_distance_demo'),
            "'.lower() == 'true' and '", LaunchConfiguration('speed_sign_enabled'),
            "'.lower() == 'true' else 5.0",
        ])),
        DeclareLaunchArgument('cruise_speed_kmh', default_value='50.0'),
        DeclareLaunchArgument('reviewed_clear_speed_kmh', default_value='20.0'),
        DeclareLaunchArgument('speed_sign_roi', default_value='false'),
        DeclareLaunchArgument('speed_sign_diagnostic', default_value='false'),
        DeclareLaunchArgument('speed_sign_catalog', default_value=''),
        DeclareLaunchArgument('speed_sign_model_path',
                              default_value='/workspace/models/traffic_sign_yolo/weights.pt'),
        DeclareLaunchArgument('morai_straight_speed_trial', default_value='false'),
        DeclareLaunchArgument('control_timing_diagnostics', default_value='false'),
        DeclareLaunchArgument('object_fusion_enabled', default_value='false'),
        DeclareLaunchArgument('object_fusion_viewer', default_value='false'),
        DeclareLaunchArgument('signal_hdmap_dir', default_value='/workspace/local_data/kcity_hdmap_original'),
        Node(package='edgenode_localization', executable='localization_node',
             parameters=[config('edgenode_localization', 'localization.yaml')], additional_env=limits),
        Node(package='edgenode_planning', executable='planning_node',
             parameters=[config('edgenode_planning', 'planning.yaml'), {
                 'camera_behaviors_enabled': True, 'enable_drive': False, 'goal_node_id': '',
                 'morai_speed_sign_distance_demo': ParameterValue(
                     LaunchConfiguration('morai_speed_sign_distance_demo'), value_type=bool),
                 'speed_sign_hold_distance_m': ParameterValue(
                     LaunchConfiguration('speed_sign_hold_distance_m'), value_type=float),
                 'speed_sign_enabled': ParameterValue(LaunchConfiguration('speed_sign_enabled'), value_type=bool),
                 'morai_straight_speed_trial': ParameterValue(
                     LaunchConfiguration('morai_straight_speed_trial'), value_type=bool),
                 'speed_sign_bindings_file': ParameterValue(LaunchConfiguration('speed_sign_catalog'), value_type=str),
                 'school_zone_exit_file': config('edgenode_planning', 'kcity_school_exit.yaml'),
                 'cruise_speed_kmh': ParameterValue(
                     LaunchConfiguration('cruise_speed_kmh'), value_type=float),
                 'reviewed_clear_speed_kmh': ParameterValue(
                     LaunchConfiguration('reviewed_clear_speed_kmh'), value_type=float),
                 'max_drive_speed_kmh': ParameterValue(
                     LaunchConfiguration('max_drive_speed_kmh'), value_type=float),
                 'trial_timer_enabled': ParameterValue(LaunchConfiguration('trial_timer_enabled'), value_type=bool),
                 'drive_duration_sec': ParameterValue(LaunchConfiguration('drive_duration_sec'), value_type=float),
                 'morai_camera_first_unreviewed': ParameterValue(
                     LaunchConfiguration('morai_camera_first_unreviewed'), value_type=bool),
                 'morai_small_signal_recovery': ParameterValue(
                     LaunchConfiguration('morai_small_signal_recovery'), value_type=bool),
                 'morai_unprotected_right': ParameterValue(
                     LaunchConfiguration('morai_unprotected_right'), value_type=bool),
                 'traffic_light_associations_file': ParameterValue(LaunchConfiguration('signal_catalog'), value_type=str),
                 'traffic_light_hdmap_dir': ParameterValue(LaunchConfiguration('signal_hdmap_dir'), value_type=str),
             }], additional_env=limits),
        Node(package='edgenode_control', executable='control_node',
             parameters=[config('edgenode_control', 'control.yaml'), {
                 'control_timing_diagnostics': ParameterValue(
                     LaunchConfiguration('control_timing_diagnostics'), value_type=bool),
             }], additional_env=limits),
        Node(package='edgenode_recognition', executable='traffic_light_detector',
             parameters=[config('edgenode_recognition', 'traffic_light_recognition_only.yaml'),
                         {'opencv_lamp_layout': 'horizontal_rylg',
                          'camera_topic': ParameterValue(PythonExpression([
                              "'/camera/native/compressed' if '", LaunchConfiguration('morai_camera_first_unreviewed'),
                              "'.lower() == 'true' and '", LaunchConfiguration('speed_sign_roi'),
                              "'.lower() == 'true' else '/camera/image/compressed'"]), value_type=str)}], additional_env=limits),
        Node(package='edgenode_recognition', executable='sign_cone_yolo_live',
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('speed_sign_enabled'), "'.lower() == 'true' or '",
                 LaunchConfiguration('speed_sign_diagnostic'), "'.lower() == 'true'",
             ])),
             parameters=[{'model_path': ParameterValue(
                 LaunchConfiguration('speed_sign_model_path'), value_type=str),
                 'high_resolution_roi': ParameterValue(LaunchConfiguration('speed_sign_roi'), value_type=bool),
                 'publish_legacy_camera': ParameterValue(LaunchConfiguration('speed_sign_roi'), value_type=bool),
                 'diagnostic_only': ParameterValue(LaunchConfiguration('speed_sign_diagnostic'), value_type=bool),
                 'camera_topic': ParameterValue(PythonExpression([
                     "'/camera/native/compressed' if '", LaunchConfiguration('speed_sign_roi'),
                     "'.lower() == 'true' else '/camera/image/compressed'"]), value_type=str),
                 'max_fps': ParameterValue(PythonExpression([
                     "15.0 if '", LaunchConfiguration('speed_sign_roi'), "'.lower() == 'true' else 5.0"
                 ]), value_type=float)}],
             additional_env=limits),
        Node(package='edgenode_recognition', executable='obstacle_fusion',
             condition=IfCondition(LaunchConfiguration('object_fusion_enabled')),
             parameters=[config('edgenode_recognition', 'obstacle_fusion.kcity.yaml')],
             additional_env=limits),
        Node(package='edgenode_recognition', executable='obstacle_live_viewer',
             condition=IfCondition(LaunchConfiguration('object_fusion_viewer')),
             additional_env=limits),
        *[Node(package='edgenode_recognition', executable=name, additional_env=limits,
               parameters=[{'morai_pavement_exit': ParameterValue(
                   LaunchConfiguration('morai_pavement_exit'), value_type=bool)}])
          for name in ('school_zone_yolo_node', 'school_zone_road_node', 'school_zone_manager')],
    ])
