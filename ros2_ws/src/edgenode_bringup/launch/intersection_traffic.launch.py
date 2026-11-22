"""Opt-in YOLO camera/path signal extension with exclusive ownership guard."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from edgenode_bringup.extension_launch import extension_node, guard


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('traffic_light_model', default_value='/workspace/models/traffic_light_left_turn/train_v1/weights/best.pt'),
        DeclareLaunchArgument('camera_topic', default_value='/camera/image/compressed'),
        DeclareLaunchArgument('traffic_light_viewer', default_value='false'),
        guard('intersection-traffic', {'traffic_light_detector','traffic_light_debug_viewer',
              'traffic_light_behavior_node'},
              ['/perception/traffic_light/detections','/planning/traffic_light_behavior']),
        extension_node('edgenode_perception','traffic_light_detector', [dict(
            backend='yolo', yolo_model_path=LaunchConfiguration('traffic_light_model'),
            camera_topic=LaunchConfiguration('camera_topic'))]),
        extension_node('edgenode_perception','traffic_light_debug_viewer', [],
            condition=IfCondition(LaunchConfiguration('traffic_light_viewer'))),
        extension_node('edgenode_planning','traffic_light_behavior_node', []),
    ])
