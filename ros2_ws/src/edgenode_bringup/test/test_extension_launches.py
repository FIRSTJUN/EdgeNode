"""Validate launch membership and duplicate refusal without starting autonomy."""
import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch_ros.actions import Node
import pytest
import rclpy
from morai_ros2_msgs.msg import CtrlCmd

from edgenode_bringup import extension_launch


def description(filename):
    path = Path(__file__).parents[1]/'launch'/filename
    spec = importlib.util.spec_from_file_location(filename.replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def test_baseline_has_exactly_three_nodes():
    actions = description('autonomy.launch.py').entities
    assert sum(isinstance(a, Node) for a in actions) == 3


@pytest.mark.parametrize('filename,count', [
    ('perception_extensions.launch.py', 6), ('obstacle_stop.launch.py', 1),
    ('obstacle_avoidance.launch.py', 1), ('lane_change.launch.py', 1),
    ('driving_selector.launch.py', 1), ('autonomy_experimental.launch.py', 0)])
def test_extension_launches_have_no_hidden_core_nodes(filename, count):
    actions = description(filename).entities
    nodes = [a for a in actions if isinstance(a, Node)]
    assert len(nodes) == count
    # The launch source declares extension executable names explicitly.
    path = Path(__file__).parents[1]/'launch'/filename
    text = path.read_text()
    assert "'control_node'" not in text and "'planning_node'" not in text


def test_core_guard_refuses_existing_control_without_stopping_it():
    rclpy.init(args=[])
    existing = rclpy.create_node('control_node')
    publisher = existing.create_publisher(CtrlCmd, '/ctrl_cmd', 10)
    try:
        with pytest.raises(RuntimeError, match='Existing nodes/publishers'):
            extension_launch.guard('test-core', {'control_node'}, ['/ctrl_cmd']).execute(LaunchContext())
        assert existing.context.ok()
        publisher.publish(CtrlCmd())
    finally:
        existing.destroy_node()
        rclpy.shutdown()


def test_shared_launch_lock_refuses_concurrent_core_start():
    before = len(extension_launch._locks)
    try:
        extension_launch.guard('test-lock', set()).execute(LaunchContext())
        with pytest.raises(RuntimeError, match='already running'):
            extension_launch.guard('test-lock', set()).execute(LaunchContext())
    finally:
        while len(extension_launch._locks) > before:
            extension_launch._locks.pop().close()


def test_signal_preset_enables_complete_chain_without_arming_drive():
    from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
    actions=description('autonomy_signal.launch.py').entities
    includes=[a for a in actions if isinstance(a,IncludeLaunchDescription)]
    assert len(includes)==1
    args=dict(includes[0].launch_arguments)
    assert args['traffic_light_enabled']=='true'
    assert 'enable_drive' not in args
    intersection=description('intersection_traffic.launch.py').entities
    assert sum(isinstance(a,Node) for a in intersection)==3
    defaults={a.name:a.default_value for a in intersection if isinstance(a,DeclareLaunchArgument)}
    ctx=LaunchContext()
    assert ''.join(x.perform(ctx) for x in defaults['camera_topic'])=='/camera/image/compressed'
    assert ''.join(x.perform(ctx) for x in defaults['traffic_light_viewer'])=='false'
