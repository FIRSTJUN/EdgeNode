"""Signal-enabled experimental preset; drive remains disabled in baseline YAML.

Camera/path-only MORAI trial. Never overlays a
running core: the included experimental launch retains its ownership guards.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    defaults = {
        'traffic_light_model': '/workspace/models/traffic_light_left_turn/train_v1/weights/best.pt',
        'camera_topic': '/camera/image/compressed',
        'traffic_light_viewer': 'false',
        'start_perception': 'true',
    }
    path = os.path.join(get_package_share_directory('edgenode_bringup'),
                        'launch', 'autonomy_experimental.launch.py')
    return LaunchDescription([
        *[DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()],
        IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments={
            **{key: LaunchConfiguration(key) for key in defaults},
            'traffic_light_enabled': 'true',
        }.items()),
    ])
