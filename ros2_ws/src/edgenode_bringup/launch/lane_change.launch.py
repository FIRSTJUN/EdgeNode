from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from edgenode_bringup.extension_launch import extension_node, guard


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('enabled', default_value='false'),
        guard('lane-change', {'lane_change_node'}, ['/planning/lane_change_proposal']),
        extension_node('edgenode_planning', 'lane_change_node', [dict(
            enabled=ParameterValue(LaunchConfiguration('enabled'), value_type=bool))]),
    ])
