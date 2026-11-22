from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from edgenode_bringup.extension_launch import guard
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    localization_cfg = os.path.join(
        get_package_share_directory('edgenode_localization'),
        'config',
        'main_baseline.yaml',
    )

    planning_cfg = os.path.join(
        get_package_share_directory('edgenode_planning'),
        'config',
        'main_baseline.yaml',
    )

    control_cfg = os.path.join(
        get_package_share_directory('edgenode_control'),
        'config',
        'main_baseline.yaml',
    )

    return LaunchDescription([
        DeclareLaunchArgument('extensions_enabled', default_value='false'),
        guard('core', {'localization_node', 'planning_node', 'control_node'},
              ['/ctrl_cmd', '/planning/local_path', '/planning/target_speed']),
        Node(
            package='edgenode_localization',
            executable='localization_node',
            name='localization_node',
            output='screen',
            parameters=[localization_cfg],
            additional_env={
                'OPENBLAS_NUM_THREADS': '1',
                'OMP_NUM_THREADS': '1',
                'MKL_NUM_THREADS': '1',
                'NUMEXPR_NUM_THREADS': '1',
            },
        ),

        Node(
            package='edgenode_planning',
            executable='planning_node',
            name='planning_node',
            output='screen',
            parameters=[planning_cfg, {'extension_context_enabled': ParameterValue(
                LaunchConfiguration('extensions_enabled'), value_type=bool)}],
        ),

        Node(
            package='edgenode_control',
            executable='control_node',
            name='control_node',
            output='screen',
            parameters=[control_cfg, {'extension_input_enabled': ParameterValue(
                LaunchConfiguration('extensions_enabled'), value_type=bool)}],
        ),
    ])
