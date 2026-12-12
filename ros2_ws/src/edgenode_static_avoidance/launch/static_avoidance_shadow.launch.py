"""Run Phase B as a disconnected candidate producer beside unchanged A."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('edgenode_static_avoidance'),
        'config', 'static_avoidance.yaml')
    return LaunchDescription([
        Node(
            package='edgenode_static_avoidance',
            executable='static_avoidance_node',
            parameters=[config],
            additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'},
            output='screen',
        ),
    ])
