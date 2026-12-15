"""Disarmed MORAI integration with the reviewed ROI 01 demonstration settings."""
import fcntl
import os
import subprocess

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def preflight(context):
    from ament_index_python.packages import get_package_prefix

    lock = open(f'/tmp/edgenode-morai-{os.getenv("ROS_DOMAIN_ID", "0")}.lock', 'a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        raise RuntimeError('MORAI integration already running') from exc
    context.edgenode_lock = lock
    graph = subprocess.check_output(['ros2', 'node', 'list'], timeout=8, text=True)
    names = {line.split('/')[-1] for line in graph.splitlines()}
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            args = path.read_bytes().split(b'\0')
            names.update(os.path.basename(os.fsdecode(arg)) for arg in args[:2])
        except OSError:
            continue
    if names.intersection({'planning_node', 'control_node'}):
        raise RuntimeError('Existing planning or control node detected')
    for key in ('signal_catalog', 'speed_sign_catalog'):
        path = Path(LaunchConfiguration(key).perform(context))
        if not path.is_file():
            raise FileNotFoundError(path)
    package = 'edgenode_recognition'
    lib = Path(get_package_prefix(package)) / 'lib' / package
    for name in ('traffic_light_detector', 'sign_cone_yolo_live', 'obstacle_fusion',
                 'school_zone_yolo_node', 'school_zone_road_node', 'school_zone_manager'):
        if not os.access(lib / name, os.X_OK):
            raise FileNotFoundError(lib / name)
    for name in ('traffic_light_recognition_only.yaml', 'obstacle_fusion.kcity.yaml'):
        path = Path(get_package_share_directory(package)) / 'config' / name
        if not path.is_file():
            raise FileNotFoundError(path)


def generate_launch_description():
    bringup = Path(get_package_share_directory('edgenode_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'signal_catalog',
            default_value='/workspace/local_data/morai_operator_left/signal_catalog.json',
            description='Reviewed signal and stop-line catalog for the selected MGeo route.',
        ),
        DeclareLaunchArgument(
            'speed_sign_catalog',
            default_value='/workspace/local_data/sign_red_single_link/reviewed_sdk_signs.json',
            description='Reviewed speed-sign positions and lane bindings for the selected scene.',
        ),
        DeclareLaunchArgument('max_drive_speed_kmh', default_value='60.0'),
        DeclareLaunchArgument('cruise_speed_kmh', default_value='60.0'),
        DeclareLaunchArgument('reviewed_clear_speed_kmh', default_value='60.0'),
        DeclareLaunchArgument('control_timing_diagnostics', default_value='false'),
        DeclareLaunchArgument('object_fusion_viewer', default_value='false'),
        DeclareLaunchArgument('trial_timer_enabled', default_value='false'),
        DeclareLaunchArgument('drive_duration_sec', default_value='15.0'),
        OpaqueFunction(function=preflight),
        RegisterEventHandler(OnProcessExit(on_exit=lambda event, ctx: [] if ctx.is_shutdown
                             else [Shutdown(reason='Integrated process exited: ' + event.process_name)])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch' / 'autonomy_camera_baseline.launch.py')),
            launch_arguments={
                'trial_timer_enabled': LaunchConfiguration('trial_timer_enabled'),
                'drive_duration_sec': LaunchConfiguration('drive_duration_sec'),
                'signal_catalog': LaunchConfiguration('signal_catalog'),
                'speed_sign_catalog': LaunchConfiguration('speed_sign_catalog'),
                'max_drive_speed_kmh': LaunchConfiguration('max_drive_speed_kmh'),
                'cruise_speed_kmh': LaunchConfiguration('cruise_speed_kmh'),
                'reviewed_clear_speed_kmh': LaunchConfiguration('reviewed_clear_speed_kmh'),
                'control_timing_diagnostics': LaunchConfiguration('control_timing_diagnostics'),
                'object_fusion_viewer': LaunchConfiguration('object_fusion_viewer'),
                'morai_camera_first_unreviewed': 'true',
                'morai_unprotected_right': 'true',
                'morai_small_signal_recovery': 'false',
                'morai_pavement_exit': 'true',
                'object_fusion_enabled': 'true',
                'morai_speed_sign_distance_demo': 'true',
                'speed_sign_hold_distance_m': '100.0',
                'speed_sign_enabled': 'true',
                'speed_sign_roi': 'true',
                'speed_sign_diagnostic': 'false',
                'speed_sign_model_path': '/workspace/models/sign_cone_roi_experiment_01/weights/best.pt',
                'morai_straight_speed_trial': 'false',
            }.items(),
        ),
    ])
