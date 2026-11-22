"""One baseline chain plus opt-in extension groups. Refuses an existing core."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    directory = os.path.join(get_package_share_directory('edgenode_bringup'), 'launch')
    def include(filename, arguments=None, condition=None):
        kwargs = dict(launch_arguments=(arguments or {}).items())
        if condition is not None:
            kwargs['condition'] = condition
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(directory, filename)), **kwargs)
    return LaunchDescription([
        DeclareLaunchArgument('traffic_light_enabled', default_value='false'),
        DeclareLaunchArgument('traffic_light_model', default_value='/workspace/models/traffic_light_left_turn/train_v1/weights/best.pt'),
        DeclareLaunchArgument('camera_topic', default_value='/camera/image/compressed'),
        DeclareLaunchArgument('traffic_light_viewer', default_value='false'),
        DeclareLaunchArgument('start_perception', default_value='true'),
        DeclareLaunchArgument('start_avoidance', default_value='false'),
        DeclareLaunchArgument('start_lane_change', default_value='false'),
        DeclareLaunchArgument('lane_change_enabled', default_value='false'),
        include('autonomy.launch.py', {'extensions_enabled': 'true'}),
        include('perception_extensions.launch.py', {
            'traffic_light_debug_topic': '/perception/traffic_light/legacy_debug/compressed'},
            condition=IfCondition(LaunchConfiguration('start_perception'))),
        include('obstacle_stop.launch.py'),
        include('intersection_traffic.launch.py', {
            'camera_topic': LaunchConfiguration('camera_topic'),
            'traffic_light_viewer': LaunchConfiguration('traffic_light_viewer'),
            'traffic_light_model': LaunchConfiguration('traffic_light_model')},
            condition=IfCondition(LaunchConfiguration('traffic_light_enabled'))),
        include('obstacle_avoidance.launch.py', condition=IfCondition(LaunchConfiguration('start_avoidance'))),
        include('lane_change.launch.py', {'enabled': LaunchConfiguration('lane_change_enabled')},
                condition=IfCondition(LaunchConfiguration('start_lane_change'))),
        include('driving_selector.launch.py', {'lane_change_enabled': LaunchConfiguration('lane_change_enabled'),
            'traffic_light_enabled': LaunchConfiguration('traffic_light_enabled')}),
    ])
