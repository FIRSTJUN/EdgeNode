from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from edgenode_bringup.extension_launch import extension_node, guard


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('traffic_light_enabled', default_value='false'),
        DeclareLaunchArgument('stop_enabled', default_value='true'),
        DeclareLaunchArgument('lane_change_enabled', default_value='false'),
        guard('driving-selector', {'driving_selector_node'}, ['/planning/selected_input']),
        extension_node('edgenode_planning', 'driving_selector_node', [dict(
            traffic_light_enabled=ParameterValue(LaunchConfiguration('traffic_light_enabled'), value_type=bool),
            stop_enabled=ParameterValue(LaunchConfiguration('stop_enabled'), value_type=bool),
            lane_change_enabled=ParameterValue(LaunchConfiguration('lane_change_enabled'), value_type=bool))]),
    ])
