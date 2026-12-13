"""Phase F 60 km/h mixed traffic using the preserved A through E stack."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
    OpaqueFunction, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration


_REQUIRED_RMEM_MAX = 8 * 1024 * 1024


def _require_udp_receive_buffer(_context):
    path = Path('/proc/sys/net/core/rmem_max')
    try:
        actual = int(path.read_text().strip())
    except (OSError, ValueError) as error:
        raise RuntimeError(
            f'Phase F cannot verify net.core.rmem_max from {path}: {error}') from error
    if actual < _REQUIRED_RMEM_MAX:
        raise RuntimeError(
            'Phase F requires net.core.rmem_max >= 8388608 before Launch; '
            f'current value is {actual}. Set it on the MORAI host first.')
    return []


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('enable_drive', default_value='false'),
        DeclareLaunchArgument('planning_profile_file',
            default_value='/workspace/config/s4_d/planning_optimized_af.yaml'),
        DeclareLaunchArgument('tracking_profile_file',
            default_value='/workspace/config/s4_d/tracking_optimized_af.yaml'),
        DeclareLaunchArgument('phase_b_normal_tracking_clearance_enabled',
            default_value='true'),
        DeclareLaunchArgument('fixed_static_scenario_manifest',
            default_value=''),
        DeclareLaunchArgument('cruise_speed_kmh', default_value='60.0'),
        DeclareLaunchArgument('sharp_curve_speed_kmh', default_value='30.0'),
        DeclareLaunchArgument('avoidance_speed_kmh', default_value='20.0'),
        DeclareLaunchArgument('dynamic_avoidance_speed_kmh', default_value='30.0'),
        DeclareLaunchArgument('entry_speed_kmh', default_value='30.0'),
        # Use the same 30 km/h for certified geometry and the entry command.
        # A lower command lengthens rear exposure after the measured 30 km/h
        # state has already passed the current 60 km/h rear proof; all live
        # measured-speed, PP and timed-traffic gates still run before ENTRY.
        DeclareLaunchArgument('entry_command_speed_kmh', default_value='30.0'),
        DeclareLaunchArgument('max_rear_traffic_speed_kmh',
            default_value='60.0'),
        DeclareLaunchArgument('mixed_traffic_normal_enabled',
            default_value='true'),
        # F rejects an inferred traffic centre outside the usable native-lane
        # band. The exact raw surface remains in static/collision processing.
        # D/E keep their existing 2.2 m default through the included launch.
        DeclareLaunchArgument('vehicle_center_native_distance_m',
            default_value='1.5'),
        # At the measured 32.4 km/h overshoot seen during the first F entry,
        # the unchanged 2 s rollout, PP lookahead and body/tracking support
        # exceed 25 m. D/E retain 20 m; F publishes and validates the same
        # 30 m window without relaxing any tracking or collision gate.
        DeclareLaunchArgument('control_horizon_m', default_value='30.0'),
        # F's longer control/rollout tail consumes more native preview. This
        # extends only the exact active Global Path after the paired return;
        # the lateral pair limit and every live safety gate are unchanged.
        DeclareLaunchArgument('native_global_handoff_m', default_value='16.0'),
        DeclareLaunchArgument('use_source_gps_velocity', default_value='true'),
        DeclareLaunchArgument('localization_trace_file', default_value=''),
        DeclareLaunchArgument('planning_callback_scheduling',
            default_value='serialized_priority_rpc'),
        DeclareLaunchArgument('obstacle_worker_cpu_isolation',
            default_value='true'),
        DeclareLaunchArgument('rear_evidence_on_demand',
            default_value='true'),
        # Keep two CPUs for the serialized Planning owner and its independent
        # sensor inbox callbacks. Rear decode, geometry/search, exact-current
        # live validation and proposal/history each receive a separate CPU;
        # no optional maneuver queue can postpone fresh Planning publication.
        # MORAI's measured main thread remains on 11 and every obstacle/rear
        # worker remains outside the two owner CPUs after the existing split.
        DeclareLaunchArgument('planning_cpu_affinity', default_value='2-7'),
        DeclareLaunchArgument('support_cpu_affinity',
            default_value='0-1,8-10,12-15'),
        DeclareLaunchArgument('perception_input_scheduling',
            default_value='serialized_drain_fast_ground'),
        # NORMAL collision safety consumes the original main PointCloud2
        # directly.  Three-view tracking still joins exact source stamps in
        # RoadTrackingNode, so a slow roof/rear acknowledgement cannot stall
        # the always-on main safety stream.
        DeclareLaunchArgument('main_source_ingress',
            default_value='DIRECT_ORIGINAL_POINTCLOUD2_V1'),
        DeclareLaunchArgument('coordinated_reference_depth', default_value='1'),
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
        DeclareLaunchArgument('fallback_transport_profile_file',
            default_value=EnvironmentVariable('EDGENODE_D_FALLBACK_DDS_PROFILE',
                default_value=EnvironmentVariable(
                    'FASTRTPS_DEFAULT_PROFILES_FILE', default_value=''))),
    ]
    names = (
        'enable_drive', 'planning_profile_file', 'tracking_profile_file',
        'phase_b_normal_tracking_clearance_enabled',
        'fixed_static_scenario_manifest',
        'cruise_speed_kmh', 'sharp_curve_speed_kmh',
        'avoidance_speed_kmh', 'dynamic_avoidance_speed_kmh',
        'entry_speed_kmh', 'entry_command_speed_kmh',
        'max_rear_traffic_speed_kmh',
        'mixed_traffic_normal_enabled',
        'vehicle_center_native_distance_m',
        'control_horizon_m',
        'native_global_handoff_m',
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
        'early_road_offset_entry', 'minimum_road_offset_transition_m',
        'road_offset_proof_speed_cap_kmh',
        'fallback_transport_profile_file')
    e_launch = os.path.join(get_package_share_directory('edgenode_bringup'),
        'launch', 's4_e_busstop.launch.py')
    profile = LaunchConfiguration('fallback_transport_profile_file')
    arguments.extend([
        OpaqueFunction(function=_require_udp_receive_buffer),
        # Every DDS participant must request the proved 8 MiB UDP receive
        # buffer. Passing the profile only to the rear fallback participant
        # leaves the main/coordinator/planning sockets at the kernel default.
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', profile),
        SetEnvironmentVariable('FASTDDS_DEFAULT_PROFILES_FILE', profile),
        SetEnvironmentVariable('EDGENODE_D_FALLBACK_DDS_PROFILE', profile),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(e_launch),
            launch_arguments={name: LaunchConfiguration(name)
                for name in names}.items()),
    ])
    return LaunchDescription(arguments)
