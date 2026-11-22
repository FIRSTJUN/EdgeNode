"""main Control plus an explicitly enabled atomic input adapter."""
import json
import time

import rclpy
from std_msgs.msg import String
from rcl_interfaces.msg import ParameterDescriptor

from .main_baseline.control_node import ControlNode as MainControlNode
from .extension_input import select_input


class ControlNode(MainControlNode):
    def __init__(self):
        super().__init__()
        self.declare_parameter('extension_input_enabled', False, ParameterDescriptor(read_only=True))
        self.selection = None
        self.selection_received = None
        if self.get_parameter('extension_input_enabled').value:
            self.create_subscription(String, '/planning/selected_input', self.receive_selection, 10)

    def receive_selection(self, msg):
        try:
            self.selection = json.loads(msg.data)
        except (ValueError, TypeError):
            self.selection = None
        self.selection_received = time.monotonic()

    def control_loop(self):
        # getattr also permits the base constructor to finish creating timers.
        if not hasattr(self, 'selection') or not self.get_parameter('extension_input_enabled').value:
            return super().control_loop()
        points, speed = self.local_path_points, self.target_speed_kmh
        endpoints = self.get_publishers_info_by_topic('/planning/selected_input')
        owner_valid = (len(endpoints) == 1 and endpoints[0].node_name == 'driving_selector_node'
                       and endpoints[0].node_namespace == '/')
        selected, target, _ = select_input(
            self.selection, now=self.now_ns()/1e9, received=self.selection_received,
            monotonic_s=time.monotonic(), normal_points=points, normal_speed=speed,
            owner_valid=owner_valid)
        self.local_path_points, self.target_speed_kmh = selected, target
        try:
            # Main's watchdogs, Pure Pursuit, PID and sole CtrlCmd publisher remain in charge.
            return super().control_loop()
        finally:
            self.local_path_points, self.target_speed_kmh = points, speed


def main(args=None):
    rclpy.init(args=args)
    node = ControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_safe_stop()
        node.destroy_node()
        rclpy.shutdown()
