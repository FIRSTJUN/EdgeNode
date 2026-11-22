from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from edgenode_bringup.extension_launch import config, extension_node, guard


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_dir', default_value='/workspace/local_data/kcity_mgeo'),
        DeclareLaunchArgument('design_file', default_value=config('edgenode_planning', 'avoidance_test_design.json')),
        guard('obstacle-avoidance', {'obstacle_avoidance_node'}, ['/planning/avoidance_candidate']),
        extension_node('edgenode_planning', 'obstacle_avoidance_node', [dict(
            map_dir=LaunchConfiguration('map_dir'), design_file=LaunchConfiguration('design_file'))]),
    ])
