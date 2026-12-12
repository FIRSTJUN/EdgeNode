"""Phase E bus-stop overtaking using the preserved B/C/D single stack."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('enable_drive', default_value='false'),
        DeclareLaunchArgument('planning_profile_file',
            default_value='/workspace/config/s4_d/planning_optimized_af.yaml'),
        DeclareLaunchArgument('tracking_profile_file',
            default_value='/workspace/config/s4_e/tracking_busstop_optimized.yaml'),
        DeclareLaunchArgument('use_source_gps_velocity', default_value='true'),
        DeclareLaunchArgument('localization_trace_file', default_value=''),
        DeclareLaunchArgument('planning_callback_scheduling',
            default_value='serialized_priority_rpc'),
        DeclareLaunchArgument('obstacle_worker_cpu_isolation',
            default_value='false'),
        DeclareLaunchArgument('rear_evidence_on_demand',
            default_value='false'),
        DeclareLaunchArgument('planning_cpu_affinity', default_value=''),
        DeclareLaunchArgument('support_cpu_affinity', default_value=''),
        DeclareLaunchArgument('perception_input_scheduling',
            default_value='serialized_drain_fast_ground'),
        DeclareLaunchArgument('main_source_ingress',
            default_value='COORDINATED_ORIGINAL_CDR_V1'),
        DeclareLaunchArgument('coordinated_reference_depth', default_value='2'),
        DeclareLaunchArgument('native_support_bounds', default_value='true'),
        DeclareLaunchArgument('native_ground_neighbors', default_value='true'),
        DeclareLaunchArgument('exact_point_filter', default_value='true'),
        DeclareLaunchArgument('bounded_past_pose_support', default_value='true'),
        DeclareLaunchArgument('bounded_past_pose_observation_padding_m',
            default_value='0.15'),
        DeclareLaunchArgument('native_lane_clearance_headroom_m',
            default_value='0.20'),
        DeclareLaunchArgument('stationary_body_envelope_enabled',
            default_value='true'),
        DeclareLaunchArgument('measured_steering_recovery_tolerance_rad',
            default_value='0.000872664626'),
        DeclareLaunchArgument('early_road_offset_entry', default_value='true'),
        DeclareLaunchArgument('minimum_road_offset_transition_m',
            default_value='20.0'),
        DeclareLaunchArgument('road_offset_proof_speed_cap_kmh',
            default_value='10.0'),
        DeclareLaunchArgument('cruise_speed_kmh', default_value='60.0'),
        DeclareLaunchArgument('sharp_curve_speed_kmh', default_value='30.0'),
        DeclareLaunchArgument('avoidance_speed_kmh', default_value='20.0'),
        DeclareLaunchArgument('dynamic_avoidance_speed_kmh', default_value='0.0'),
        DeclareLaunchArgument('entry_speed_kmh', default_value='18.0'),
        DeclareLaunchArgument('entry_command_speed_kmh', default_value='0.0'),
        DeclareLaunchArgument('max_rear_traffic_speed_kmh',
            default_value='30.0'),
        DeclareLaunchArgument('mixed_traffic_normal_enabled',
            default_value='false'),
        DeclareLaunchArgument('vehicle_center_native_distance_m',
            default_value='2.2'),
        DeclareLaunchArgument('control_horizon_m', default_value='20.0'),
        DeclareLaunchArgument('native_global_handoff_m', default_value='12.0'),
        DeclareLaunchArgument('fallback_transport_profile_file',
            default_value=EnvironmentVariable('EDGENODE_D_FALLBACK_DDS_PROFILE',
                default_value=EnvironmentVariable(
                    'FASTRTPS_DEFAULT_PROFILES_FILE', default_value=''))),
    ]
    forwarded = {name: LaunchConfiguration(name) for name in (
        'enable_drive', 'planning_profile_file', 'tracking_profile_file',
        'use_source_gps_velocity', 'localization_trace_file',
        'planning_callback_scheduling', 'planning_cpu_affinity',
        'obstacle_worker_cpu_isolation',
        'rear_evidence_on_demand',
        'support_cpu_affinity',
        'perception_input_scheduling',
        'main_source_ingress',
        'coordinated_reference_depth', 'native_support_bounds',
        'native_ground_neighbors', 'exact_point_filter',
        'bounded_past_pose_support',
        'bounded_past_pose_observation_padding_m',
        'native_lane_clearance_headroom_m',
        'stationary_body_envelope_enabled',
        'measured_steering_recovery_tolerance_rad',
        'early_road_offset_entry',
        'minimum_road_offset_transition_m',
        'road_offset_proof_speed_cap_kmh',
        'cruise_speed_kmh', 'sharp_curve_speed_kmh',
        'avoidance_speed_kmh', 'dynamic_avoidance_speed_kmh',
        'entry_speed_kmh', 'entry_command_speed_kmh',
        'max_rear_traffic_speed_kmh',
        'mixed_traffic_normal_enabled',
        'vehicle_center_native_distance_m',
        'control_horizon_m',
        'native_global_handoff_m',
        'fallback_transport_profile_file')}
    d_launch = os.path.join(get_package_share_directory('edgenode_bringup'),
        'launch', 's4_d_overtake.launch.py')
    arguments.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(d_launch),
        launch_arguments=forwarded.items()))
    return LaunchDescription(arguments)
