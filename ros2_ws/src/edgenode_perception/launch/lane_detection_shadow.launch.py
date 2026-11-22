"""Camera pixel diagnostics only; existing perception/drive nodes untouched."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def configure(context):
    if LaunchConfiguration('enabled').perform(context).lower()!='true':return []
    profile=LaunchConfiguration('profile').perform(context)
    if profile not in ('kcity','ctrack'):raise ValueError('profile must be kcity or ctrack')
    config=os.path.join(get_package_share_directory('edgenode_perception'),'config','lane_detection.'+profile+'.yaml')
    return [Node(package='edgenode_perception',executable='lane_detection_node',name='lane_detection_node',
                 parameters=[config,{'enabled':True}],output='screen')]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('enabled',default_value='false'),
                              DeclareLaunchArgument('profile',default_value='kcity'),OpaqueFunction(function=configure)])
