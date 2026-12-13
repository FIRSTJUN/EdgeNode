"""D dynamic overtaking with preserved A/B safety and source-time C tracks."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition,UnlessCondition
from launch.substitutions import LaunchConfiguration,EnvironmentVariable,PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
def generate_launch_description():
    env={'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'}
    support_prefix=PythonExpression(["'taskset -c ' + '",
        LaunchConfiguration('support_cpu_affinity'),
        "' if '",LaunchConfiguration('support_cpu_affinity'),"' else ''"])
    reference_options={'d_original_reference_depth':ParameterValue(LaunchConfiguration('coordinated_reference_depth'),value_type=int)}
    detector_options=dict(reference_options,d_native_support_bounds=ParameterValue(LaunchConfiguration('native_support_bounds'),value_type=bool),d_native_ground_neighbors=ParameterValue(LaunchConfiguration('native_ground_neighbors'),value_type=bool),d_exact_point_filter=ParameterValue(LaunchConfiguration('exact_point_filter'),value_type=bool),d_bounded_past_pose_support=ParameterValue(LaunchConfiguration('bounded_past_pose_support'),value_type=bool),publish_detailed_diagnostics=False)
    fallback_env=dict(env,FASTRTPS_DEFAULT_PROFILES_FILE=LaunchConfiguration('fallback_transport_profile_file'))
    return LaunchDescription([
        DeclareLaunchArgument('enable_drive',default_value='false'),
        DeclareLaunchArgument('planning_profile_file',default_value='/workspace/config/s4_d/planning_20.yaml'),
        DeclareLaunchArgument('tracking_profile_file',default_value='/workspace/config/s4_d/tracking.yaml'),
        DeclareLaunchArgument('phase_b_normal_tracking_clearance_enabled',default_value='true',choices=['false','true']),
        DeclareLaunchArgument('fixed_static_scenario_manifest',default_value=''),
        DeclareLaunchArgument('use_source_gps_velocity',default_value='false',choices=['false','true']),
        DeclareLaunchArgument('localization_trace_file',default_value=''),
        DeclareLaunchArgument('planning_callback_scheduling',default_value='legacy',choices=['legacy','serialized_priority_rpc']),
        DeclareLaunchArgument('obstacle_worker_cpu_isolation',default_value='false',choices=['false','true']),
        DeclareLaunchArgument('rear_evidence_on_demand',default_value='false',choices=['false','true']),
        # Optional, measured host-local scheduling isolation.  The empty
        # default preserves every existing D/E/F launch.  Keep the planning
        # process and its worker children on the fixed host-local core set.
        # The six-core F value leaves two CPUs for owner/ingress and gives
        # rear, geometry, live validation and proposal independent workers.
        DeclareLaunchArgument('planning_cpu_affinity',default_value='',choices=['','4-7','3-7','2-7']),
        # Keep sensor, tracking and control work off the measured MORAI main
        # thread and off Planning's dedicated set when the fixed host selects
        # an affinity. Empty preserves standalone D/E behavior.
        DeclareLaunchArgument('support_cpu_affinity',default_value='',
            choices=['','0-3,8-10,12-15','0-2,8-10,12-15',
                '0-1,8-10,12-15']),
        DeclareLaunchArgument('perception_input_scheduling',default_value='independent',choices=['independent','serialized_drain','serialized_drain_fast_ground']),
        DeclareLaunchArgument('main_source_ingress',
            default_value='COORDINATED_ORIGINAL_CDR_V1',
            choices=['COORDINATED_ORIGINAL_CDR_V1',
                'DIRECT_ORIGINAL_POINTCLOUD2_V1']),
        DeclareLaunchArgument('coordinated_reference_depth',default_value='1',choices=['1','2']),
        DeclareLaunchArgument('native_support_bounds',default_value='false',choices=['false','true']),
        DeclareLaunchArgument('native_ground_neighbors',default_value='false',choices=['false','true']),
        DeclareLaunchArgument('exact_point_filter',default_value='false',choices=['false','true']),
        DeclareLaunchArgument('bounded_past_pose_support',default_value='false',choices=['false','true']),
        DeclareLaunchArgument('bounded_past_pose_observation_padding_m',default_value='0.1',choices=['0.1','0.15']),
        DeclareLaunchArgument('native_lane_clearance_headroom_m',default_value='0.0'),
        DeclareLaunchArgument('stationary_body_envelope_enabled',default_value='false',choices=['false','true']),
        DeclareLaunchArgument('measured_steering_recovery_tolerance_rad',default_value='0.0'),
        DeclareLaunchArgument('early_road_offset_entry',default_value='false',choices=['false','true']),
        DeclareLaunchArgument('minimum_road_offset_transition_m',default_value='0.0'),
        DeclareLaunchArgument('road_offset_proof_speed_cap_kmh',default_value='0.0'),
        DeclareLaunchArgument('cruise_speed_kmh',default_value='60.0'),
        DeclareLaunchArgument('sharp_curve_speed_kmh',default_value='30.0'),
        DeclareLaunchArgument('avoidance_speed_kmh',default_value='20.0'),
        DeclareLaunchArgument('dynamic_avoidance_speed_kmh',default_value='0.0'),
        DeclareLaunchArgument('entry_speed_kmh',default_value='18.0'),
        DeclareLaunchArgument('entry_command_speed_kmh',default_value='0.0'),
        DeclareLaunchArgument('max_rear_traffic_speed_kmh',default_value='30.0'),
        DeclareLaunchArgument('mixed_traffic_normal_enabled',default_value='false',choices=['false','true']),
        DeclareLaunchArgument('vehicle_center_native_distance_m',default_value='2.2'),
        DeclareLaunchArgument('control_horizon_m',default_value='20.0'),
        DeclareLaunchArgument('native_global_handoff_m',default_value='12.0'),
        DeclareLaunchArgument('fallback_transport_profile_file',default_value=EnvironmentVariable('EDGENODE_D_FALLBACK_DDS_PROFILE',default_value=EnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',default_value=''))),
        Node(package='edgenode_static20_experiment',executable='static20_localization_node',prefix=support_prefix,parameters=['/workspace/config/s4_d/localization_source_time.yaml'],additional_env=env,output='screen',condition=UnlessCondition(LaunchConfiguration('use_source_gps_velocity'))),
        Node(package='edgenode_dynamic_overtake',executable='source_gps_localization_node',prefix=support_prefix,parameters=['/workspace/config/s4_d/localization_source_time.yaml',{'d_localization_trace_file':LaunchConfiguration('localization_trace_file')}],additional_env=env,output='screen',condition=IfCondition(LaunchConfiguration('use_source_gps_velocity'))),
        Node(package='edgenode_dynamic_overtake',executable=PythonExpression(["'throughput_main_perception_node' if '",LaunchConfiguration('perception_input_scheduling'),"' == 'serialized_drain_fast_ground' else 'serialized_main_perception_node' if ('",LaunchConfiguration('bounded_past_pose_support'),"' == 'true' or '",LaunchConfiguration('perception_input_scheduling'),"' == 'serialized_drain') else 'coordinated_main_perception_node'"]),name='lidar_obstacle_node',prefix=support_prefix,parameters=['/workspace/config/s4_d/perception.yaml',detector_options,{'d_source_ingress':LaunchConfiguration('main_source_ingress')}],additional_env=env,output='screen'),
        Node(package='edgenode_dynamic_overtake',executable='three_view_cloud_coordinator_node',prefix=support_prefix,parameters=[reference_options],additional_env=env,output='screen'),
        Node(package='edgenode_dynamic_overtake',executable='imu_source_transport_node',prefix=support_prefix,additional_env=env,output='screen'),
        Node(package='edgenode_dynamic_overtake',executable=PythonExpression(["'throughput_roof_perception_node' if '",LaunchConfiguration('perception_input_scheduling'),"' == 'serialized_drain_fast_ground' else 'serialized_roof_perception_node' if ('",LaunchConfiguration('bounded_past_pose_support'),"' == 'true' or '",LaunchConfiguration('perception_input_scheduling'),"' == 'serialized_drain') else 'fixed_roof_perception_node'"]),name='rear_lidar_obstacle_node',prefix=support_prefix,parameters=['/workspace/config/s4_d/perception_rear.yaml',detector_options],remappings=[('/dynamic_overtake/rear_raw_cloud','/dynamic_overtake/paired_roof_raw_cloud'),('/perception/lidar_frame','/perception/rear_lidar_frame'),('/perception/lidar_diagnostics','/perception/rear_lidar_diagnostics')],additional_env=env,output='screen'),
        Node(package='edgenode_dynamic_overtake',executable='rear_sensing_node',prefix=support_prefix,parameters=['/workspace/config/s4_d/rear_sensing.yaml',{'d_rear_evidence_on_demand':ParameterValue(LaunchConfiguration('rear_evidence_on_demand'),value_type=bool)}],additional_env=env,output='screen'),
        Node(package='edgenode_dynamic_overtake',executable='rear_original_fallback_node',prefix=support_prefix,additional_env=fallback_env,output='screen'),
        Node(package='edgenode_dynamic_overtake',executable='rear_raw_transport_node',prefix=support_prefix,additional_env=env,output='screen'),
        Node(package='edgenode_dynamic_overtake',executable=PythonExpression(["'throughput_roof_perception_node' if '",LaunchConfiguration('perception_input_scheduling'),"' == 'serialized_drain_fast_ground' else 'serialized_roof_perception_node' if ('",LaunchConfiguration('bounded_past_pose_support'),"' == 'true' or '",LaunchConfiguration('perception_input_scheduling'),"' == 'serialized_drain') else 'roof_front_perception_node'"]),name='roof_front_lidar_obstacle_node',prefix=support_prefix,parameters=['/workspace/config/s4_d/perception_roof_front.yaml',detector_options],remappings=[('/dynamic_overtake/rear_raw_cloud','/dynamic_overtake/paired_roof_raw_cloud'),('/perception/lidar_frame','/perception/roof_front_lidar_frame'),('/perception/lidar_diagnostics','/perception/roof_front_lidar_diagnostics')],additional_env=env,output='screen'),
        Node(package='edgenode_dynamic_overtake',executable='dynamic_planning_node',prefix=PythonExpression(["'taskset -c ' + '",LaunchConfiguration('planning_cpu_affinity'),"' if '",LaunchConfiguration('planning_cpu_affinity'),"' else ''"]),parameters=[LaunchConfiguration('planning_profile_file'),{'enable_drive':ParameterValue(LaunchConfiguration('enable_drive'),value_type=bool),'phase_b_normal_tracking_clearance_enabled':ParameterValue(LaunchConfiguration('phase_b_normal_tracking_clearance_enabled'),value_type=bool),'fixed_static_scenario_manifest':LaunchConfiguration('fixed_static_scenario_manifest'),'cruise_speed_kmh':ParameterValue(LaunchConfiguration('cruise_speed_kmh'),value_type=float),'sharp_curve_speed_kmh':ParameterValue(LaunchConfiguration('sharp_curve_speed_kmh'),value_type=float),'avoidance_avoid_speed_kmh':ParameterValue(LaunchConfiguration('avoidance_speed_kmh'),value_type=float),'phase_f_dynamic_avoid_speed_kmh':ParameterValue(LaunchConfiguration('dynamic_avoidance_speed_kmh'),value_type=float),'phase_d_entry_speed_kmh':ParameterValue(LaunchConfiguration('entry_speed_kmh'),value_type=float),'phase_f_entry_command_speed_kmh':ParameterValue(LaunchConfiguration('entry_command_speed_kmh'),value_type=float),'phase_d_native_global_handoff_m':ParameterValue(LaunchConfiguration('native_global_handoff_m'),value_type=float),'d_planning_callback_scheduling':LaunchConfiguration('planning_callback_scheduling'),'phase_d_obstacle_worker_cpu_isolation':ParameterValue(LaunchConfiguration('obstacle_worker_cpu_isolation'),value_type=bool),'d_bounded_past_pose_support':ParameterValue(LaunchConfiguration('bounded_past_pose_support'),value_type=bool),'avoidance_observation_padding_m':ParameterValue(LaunchConfiguration('bounded_past_pose_observation_padding_m'),value_type=float),'phase_e_native_lane_clearance_headroom_m':ParameterValue(LaunchConfiguration('native_lane_clearance_headroom_m'),value_type=float),'phase_e_stationary_body_envelope_enabled':ParameterValue(LaunchConfiguration('stationary_body_envelope_enabled'),value_type=bool),'phase_e_measured_steering_recovery_tolerance_rad':ParameterValue(LaunchConfiguration('measured_steering_recovery_tolerance_rad'),value_type=float),'phase_e_early_road_offset_entry':ParameterValue(LaunchConfiguration('early_road_offset_entry'),value_type=bool),'phase_e_minimum_road_offset_transition_m':ParameterValue(LaunchConfiguration('minimum_road_offset_transition_m'),value_type=float),'phase_e_road_offset_proof_speed_cap_kmh':ParameterValue(LaunchConfiguration('road_offset_proof_speed_cap_kmh'),value_type=float),'phase_f_max_rear_traffic_speed_kmh':ParameterValue(LaunchConfiguration('max_rear_traffic_speed_kmh'),value_type=float),'phase_f_mixed_traffic_normal_enabled':ParameterValue(LaunchConfiguration('mixed_traffic_normal_enabled'),value_type=bool),'s4_control_horizon_m':ParameterValue(LaunchConfiguration('control_horizon_m'),value_type=float)}],additional_env=env,output='screen'),
        Node(package='edgenode_dynamic_overtake',executable='guarded_control_node',prefix=support_prefix,parameters=['/workspace/config/s4_d/control_node.yaml'],additional_env=env,output='screen'),
        Node(package='edgenode_dynamic_overtake',executable='road_tracking_node',prefix=support_prefix,parameters=[LaunchConfiguration('tracking_profile_file'),{'phase_f_vehicle_center_native_distance_m':ParameterValue(LaunchConfiguration('vehicle_center_native_distance_m'),value_type=float)}],additional_env=env,output='screen'),
    ])
