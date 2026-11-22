"""Existing Planning selects APF; this launch never starts or replaces Control."""
import os,time,yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def apply_preflight():
    import rclpy
    from rclpy.context import Context
    from rclpy.node import Node as RclNode
    from rcl_interfaces.srv import GetParameters
    from rclpy.executors import SingleThreadedExecutor
    ctx=Context();rclpy.init(args=[],context=ctx);node=RclNode('apf_planning_apply_preflight',context=ctx);executor=SingleThreadedExecutor(context=ctx);executor.add_node(node)
    try:
        start=time.monotonic()
        while time.monotonic()-start<1.5:executor.spin_once(timeout_sec=.05)
        errors=[]
        for topic in ['/planning/local_path','/planning/target_speed','/planning/global_path']:
            if node.count_publishers(topic)!=0:errors.append(topic+': existing Planning publisher; manual handover required')
        owners=node.get_publishers_info_by_topic('/ctrl_cmd')
        if len(owners)!=1 or owners[0].node_name!='control_node' or owners[0].node_namespace!='/':errors.append('Exactly one existing /control_node command owner required')
        for topic in ['/localization/odometry','/ego_vehicle_status']:
            if node.count_publishers(topic)!=1:errors.append(topic+': exactly one producer required')
        for topic in ['/planning/local_path','/planning/target_speed']:
            subscribers=node.get_subscriptions_info_by_topic(topic)
            if not any(s.node_name=='control_node' and s.node_namespace=='/' for s in subscribers):errors.append(topic+': existing Control subscription missing')
        consumers=node.get_subscriptions_info_by_topic('/ctrl_cmd')
        if len(consumers)!=1 or consumers[0].node_name!='MoraiSimNode':errors.append('MORAI-only command consumer required')
        if not errors:
            client=node.create_client(GetParameters,'/control_node/get_parameters')
            if not client.wait_for_service(timeout_sec=1.):errors.append('Control parameter services unavailable')
            else:
                future=client.call_async(GetParameters.Request(names=['local_path_topic','target_speed_topic','ctrl_cmd_topic']));rclpy.spin_until_future_complete(node,future,executor=executor,timeout_sec=1.)
                response=future.result();expected=['/planning/local_path','/planning/target_speed','/ctrl_cmd']
                if response is None or [p.string_value for p in response.values]!=expected:errors.append('Existing Control input/output interface mismatch')
        if errors:raise RuntimeError('APF apply blocked: '+'; '.join(errors))
    finally:executor.shutdown();node.destroy_node();ctx.try_shutdown()


def setup(context):
    arg=lambda key:LaunchConfiguration(key).perform(context)
    apply=arg('apply_to_existing_control').lower()=='true'
    if apply:
        if arg('morai_simulator')!='MORAI_SIMULATION':raise RuntimeError('Explicit morai_simulator:=MORAI_SIMULATION required')
        apply_preflight()
    prefix='/planning' if apply else '/shadow/apf_integration'
    file=os.path.join(get_package_share_directory('edgenode_planning'),'config','planning.yaml')
    with open(file) as stream:config=yaml.safe_load(stream)['planning_node']['ros__parameters']
    output_keys=['target_error_topic','target_speed_topic','state_topic','current_link_topic','map_match_status_topic','map_match_distance_topic','map_match_heading_diff_topic','global_path_topic','local_path_topic','local_path_index_topic','local_path_progress_topic','drive_status_topic','fsm_state_topic','recommended_speed_topic','speed_mode_topic','speed_curvature_topic','speed_max_curvature_topic']
    for key in output_keys:config[key]=prefix+'/'+key.removesuffix('_topic').replace('global_path','global_path').replace('local_path_progress','local_path_progress_m')
    config.update(enable_drive=False,apf_integration_enabled=True,apf_shadow_only=not apply,apf_provider_name='/apf_planning_provider' if apply else '/apf_planning_provider_shadow',mgeo_dir=arg('map_dir'))
    hardcoded=['last_safety_stop','corner_speed_profile','traffic_light_gate','reference_local_path','apf_reference','apf_status','apf_proposal','apf_selected_path','apf_emergency_stop']
    planning_remaps=[('/planning/'+name,prefix+'/'+name) for name in hardcoded]
    planning_remaps+=[('/planning/reinitialize_progress',prefix+'/reinitialize_progress')]
    provider_remaps=[('/planning/local_path',prefix+'/reference_local_path'),('/planning/global_path',prefix+'/global_path')]
    provider_remaps += [('/planning/'+name,prefix+'/'+name) for name in ['apf_reference','apf_proposal','apf_provider_status','apf_selected_preview','apf_candidate_left','apf_candidate_right','apf_emergency_stop']]
    provider_remaps += [('/perception/pedestrian_fusion_diagnostics',arg('fusion_topic')),('/shadow/lane_maneuver/occupancy',arg('occupancy_topic'))]
    return [Node(package='edgenode_planning',executable='planning_node',name='planning_node' if apply else 'apf_planning_shadow',parameters=[config],remappings=planning_remaps,output='screen'),Node(package='edgenode_perception',executable='apf_planning_provider',name='apf_planning_provider' if apply else 'apf_planning_provider_shadow',parameters=[dict(enabled=True,map_dir=arg('map_dir'),evidence_path=arg('evidence_path'),camera_calibration_path=arg('camera_calibration_path'),record_dir=arg('record_dir'))],remappings=provider_remaps,output='screen')]


def generate_launch_description():
    args=dict(apply_to_existing_control='false',morai_simulator='DISABLED',map_dir='/workspace/local_data/kcity_mgeo',evidence_path='',camera_calibration_path='',fusion_topic='/perception/pedestrian_fusion_diagnostics',occupancy_topic='/shadow/lane_maneuver/occupancy',record_dir='')
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in args.items()]+[OpaqueFunction(function=setup)])
