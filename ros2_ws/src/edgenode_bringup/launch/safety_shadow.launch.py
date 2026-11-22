"""Attach existing safety diagnostics ONLY to a retained, stopped command chain."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction,RegisterEventHandler,EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from edgenode_bringup.safety_shadow import probe_attachment


def configure(context):
    arg=lambda key:LaunchConfiguration(key).perform(context)
    occupancy=arg('occupancy_topic');plan=probe_attachment(occupancy)
    config=os.path.join(get_package_share_directory('edgenode_perception'),'config','avoidance_shadow.yaml')
    nodes=[]
    if plan['lane_occupancy_node']:
        nodes.append(Node(package='edgenode_perception',executable='lane_occupancy_node',name='lane_occupancy_node',output='screen',
            parameters=[dict(map_dir=arg('map_dir'),output_topic=occupancy,simple_evidence_path='')]))
    if plan['avoidance_input_diagnostics']:
        nodes.append(Node(package='edgenode_perception',executable='avoidance_input_diagnostics',name='avoidance_input_diagnostics',output='screen',
            parameters=[config,dict(map_dir=arg('map_dir'))],remappings=[('/perception/lane_occupancy',occupancy)]))
    if plan['safety_input_monitor']:
        nodes.append(Node(package='edgenode_perception',executable='safety_input_monitor',name='safety_input_monitor',output='screen',
            parameters=[dict(occupancy_topic=occupancy)]))
    handlers=[RegisterEventHandler(OnProcessExit(target_action=n,on_exit=[EmitEvent(event=Shutdown(reason='Safety diagnostic member exited'))])) for n in nodes]
    return handlers+nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('map_dir',default_value='/workspace/local_data/kcity_mgeo'),
        DeclareLaunchArgument('occupancy_topic',default_value='/perception/lane_occupancy'),OpaqueFunction(function=configure)])
