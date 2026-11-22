from launch import LaunchDescription
from edgenode_bringup.extension_launch import extension_node, guard


def generate_launch_description():
    return LaunchDescription([
        guard('obstacle-stop', {'obstacle_stop_node'}, ['/planning/obstacle_stop_request']),
        extension_node('edgenode_planning', 'obstacle_stop_node'),
    ])
