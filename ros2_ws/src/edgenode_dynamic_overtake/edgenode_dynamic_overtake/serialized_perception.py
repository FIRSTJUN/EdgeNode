"""Opt-in D input scheduling over the unchanged calibrated detectors.

All input callbacks share the detector's mutually exclusive group. Before
cloud admission, consume the queued ORIGINAL pose/IMU samples in DDS order.
This prevents an executor scheduling delay from becoming a false missing-pose
pair; no source is synthesized, reordered, restamped or exempted from checks.
"""
import json

import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .imu_transport import decode
from .main_perception import MainPerceptionNode
from .roof_front_perception import RoofFrontPerceptionNode


class OriginalInputDrain:
    def configure_original_input_drain(self):
        # The inherited callbacks retain all frame/quaternion/order/age gates.
        self.destroy_subscription(self.localization_sub)
        self.destroy_subscription(self._d_imu_subscription)
        self.localization_sub = self.create_subscription(
            Odometry, self.get_parameter('localization_topic').value,
            self.localization_callback, 10)
        self._d_imu_subscription = self.create_subscription(
            String, '/dynamic_overtake/imu_source_frame', self.original_imu,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
        self.declare_parameter('d_input_scheduling', 'SERIALIZED_ORIGINAL_SOURCE_DRAIN_V1',
                               ParameterDescriptor(read_only=True))
        self.original_inputs_drained = 0

    def original_imu(self, message):
        self.imu_callback(decode(json.loads(message.data)))

    def drain_original_inputs(self):
        # Both these subscriptions and this caller are in ONE mutually
        # exclusive group: no callback can hold an older, already-taken
        # message while this drain advances its source history.
        for subscription, callback, depth in (
                (self.localization_sub, self.localization_callback, 10),
                (self._d_imu_subscription, self.original_imu, 100)):
            for _ in range(depth):
                with subscription.handle:
                    taken = subscription.handle.take_message(subscription.msg_type, subscription.raw)
                if taken is None:
                    break
                self.original_inputs_drained += 1
                callback(taken[0])

    def process_pending_cloud(self):
        if hasattr(self, 'original_inputs_drained'):
            self.drain_original_inputs()
        return super().process_pending_cloud()


class SerializedMainPerceptionNode(OriginalInputDrain, MainPerceptionNode):
    def __init__(self):
        super().__init__()
        self.configure_original_input_drain()

    def reference(self, message):
        self.drain_original_inputs()
        return super().reference(message)


class SerializedRoofPerceptionNode(OriginalInputDrain, RoofFrontPerceptionNode):
    def __init__(self):
        super().__init__()
        self.configure_original_input_drain()

    def raw_reference(self, message):
        self.drain_original_inputs()
        return super().raw_reference(message)


def _main(node_type, args):
    rclpy.init(args=args)
    node = node_type()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):
    _main(SerializedMainPerceptionNode, args)


def roof_main(args=None):
    _main(SerializedRoofPerceptionNode, args)
