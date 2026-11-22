from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from edgenode_bringup.extension_launch import extension_node, config, guard


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_dir', default_value='/workspace/local_data/kcity_mgeo'),
        DeclareLaunchArgument('traffic_sign_model', default_value='/workspace/models/traffic_sign_yolo/weights.pt'),
        DeclareLaunchArgument('traffic_light_debug_topic', default_value='/perception/traffic_light/debug/compressed'),
        guard('perception-extensions', {'lane_detection_node', 'traffic_sign_node', 'traffic_light_node',
                                      'obstacle_detection_node', 'object_tracking_node', 'lane_occupancy_node',
                                      'crosswalk_detector'},
              ['/perception/lane_occupancy', '/perception/crosswalk/status']),
        extension_node('edgenode_perception', 'crosswalk_detector',
                       [config('edgenode_perception', 'crosswalk.yaml')]),
        extension_node('edgenode_perception', 'lane_detection_node',
                       [config('edgenode_perception', 'lane_detection.kcity.yaml'), {'enabled': True}]),
        extension_node('edgenode_perception', 'traffic_sign_node',
                       [dict(model_path=LaunchConfiguration('traffic_sign_model'))]),
        extension_node('edgenode_perception', 'traffic_light_node',
                       [config('edgenode_perception', 'traffic_light.yaml')],
                       remappings=[('/perception/traffic_light/debug/compressed',
                                    LaunchConfiguration('traffic_light_debug_topic'))]),
        extension_node('edgenode_perception', 'obstacle_detection_node',
                       [dict(map_dir=LaunchConfiguration('map_dir'))]),
        extension_node('edgenode_perception', 'object_tracking_node'),
    ])
