"""Dedicated APF visualization only. No Control, detector or operating restart."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def configure(context):
    if LaunchConfiguration('enabled').perform(context).lower() != 'true':
        return []
    names=('status','reference_path','selected_path','candidate_left','candidate_right',
           'local_path','target_speed','emergency_stop')
    return [Node(package='edgenode_perception',executable='pedestrian_morai_trial',
                 name='pedestrian_apf_shadow',output='screen',
                 parameters=[{'enabled':True,'stage':1,'input_timeout_s':.5}],
                 remappings=[('/pedestrian_test/'+n,'/pedestrian_test/apf/'+n) for n in names])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('enabled',default_value='false'),
                              OpaqueFunction(function=configure)])
