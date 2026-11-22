"""Opt-in pixel/BEV/path diagnostics with one shared calibration artifact.

Does not start sensor observers, Localization, Planning, Control or APF.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def configure(context):
    if LaunchConfiguration('enabled').perform(context).lower()!='true':return []
    calibration=LaunchConfiguration('calibration_path').perform(context)
    sim=LaunchConfiguration('use_sim_time').perform(context).lower()=='true'
    config=os.path.join(get_package_share_directory('edgenode_perception'),'config','lane_detection.kcity.yaml')
    return [Node(package='edgenode_perception',executable='lane_detection_node',name='lane_detection_node',
                 parameters=[config,dict(enabled=True,bev_calibration_path=calibration,use_sim_time=sim)],output='screen'),
            Node(package='edgenode_perception',executable='lane_path_alignment_diagnostics',
                 name='lane_path_alignment_diagnostics',parameters=[dict(calibration_path=calibration,use_sim_time=sim)],output='screen')]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('enabled',default_value='false'),
        DeclareLaunchArgument('calibration_path',default_value=''),
        DeclareLaunchArgument('use_sim_time',default_value='false'),OpaqueFunction(function=configure)])
