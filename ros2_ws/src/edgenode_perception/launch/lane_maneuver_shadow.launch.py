"""Starts only the isolated visualization node; never starts/restarts operators."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def configure(context):
    if LaunchConfiguration('enabled').perform(context).lower()!='true':return []
    return [Node(package='edgenode_perception',executable='lane_maneuver_shadow',name='lane_maneuver_shadow',output='screen',parameters=[dict(enabled=True,map_dir=LaunchConfiguration('map_dir'),evidence_path=LaunchConfiguration('evidence_path'),camera_calibration_path=LaunchConfiguration('camera_calibration_path'))])]

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('enabled',default_value='false'),DeclareLaunchArgument('map_dir',default_value='/workspace/local_data/kcity_mgeo'),DeclareLaunchArgument('evidence_path',default_value=''),DeclareLaunchArgument('camera_calibration_path',default_value=''),OpaqueFunction(function=configure)])
