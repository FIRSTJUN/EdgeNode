"""Exercise the actual main Control with an enabled optional selection adapter."""
import json
from types import SimpleNamespace
from unittest.mock import Mock

import rclpy
from rclpy.time import Time
from std_msgs.msg import Float32, String
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from morai_ros2_msgs.msg import EgoVehicleStatus

from edgenode_control.extension_control_node import ControlNode
from edgenode_control.extension_input import path_id


def test_adapter_stop_selected_drive_and_expiry_preserve_baseline_callbacks():
    rclpy.init(args=['--ros-args', '-p', 'extension_input_enabled:=true'])
    node = ControlNode()
    node.ctrl_pub = Mock()
    node.get_clock = Mock()
    node.get_clock.return_value.now.return_value = Time(seconds=100)
    node.get_publishers_info_by_topic = Mock(return_value=[
        SimpleNamespace(node_name='driving_selector_node', node_namespace='/')])
    try:
        path = Path()
        for x in (0., 10., 20.):
            pose = PoseStamped()
            pose.pose.position.x = x
            path.poses.append(pose)
        odom = Odometry()
        odom.pose.pose.orientation.w = 1.
        node.local_path_cb(path)
        node.localization_cb(odom)
        node.status_cb(EgoVehicleStatus())
        node.target_speed_cb(Float32(data=2.))
        node.last_control_ns = 99_900_000_000
        node.control_loop()
        assert node.ctrl_pub.publish.call_args.args[0].accel == 0.
        assert node.ctrl_pub.publish.call_args.args[0].brake > 0.
        points = node.local_path_points
        packet = dict(stamp_s=100., valid_until_s=100.1, frame_id='map',
                      normal_path_hash=path_id(points), path_hash=path_id(points),
                      points_xyz=points, target_speed_kmh=1.)
        node.receive_selection(String(data=json.dumps(packet)))
        node.control_loop()
        assert node.ctrl_pub.publish.call_args.args[0].accel > 0.
        assert node.target_speed_kmh == 2. and node.local_path_points == points
        node.get_clock.return_value.now.return_value = Time(seconds=100.2)
        node.control_loop()
        assert node.ctrl_pub.publish.call_args.args[0].accel == 0.
        assert node.ctrl_pub.publish.call_args.args[0].brake > 0.
    finally:
        node.destroy_node()
        rclpy.shutdown()
