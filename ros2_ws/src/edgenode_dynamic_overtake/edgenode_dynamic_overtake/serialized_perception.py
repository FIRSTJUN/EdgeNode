"""Opt-in D input scheduling over the unchanged calibrated detectors.

All input callbacks share the detector's mutually exclusive group. Before
cloud admission, consume the queued ORIGINAL pose/IMU samples in DDS order.
This prevents an executor scheduling delay from becoming a false missing-pose
pair; no source is synthesized, reordered, restamped or exempted from checks.
"""
import json
import math

import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .imu_transport import decode
from .main_perception import MainPerceptionNode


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
        self.declare_parameter('d_input_scheduling', 'SERIALIZED_ORIGINAL_SOURCE_DRAIN_V2',
                               ParameterDescriptor(read_only=True))
        self.original_inputs_drained = 0
        self.original_complete_successor_promotions = 0
        bounded_pose=self.declare_parameter('d_bounded_past_pose_support',False,
            ParameterDescriptor(read_only=True)).value
        if type(bounded_pose)is not bool:
            raise ValueError('D bounded past pose selection must be boolean')
        self._d_bounded_pose_history=None
        if bounded_pose:
            from .bounded_past_pose import (BoundedPastPoseHistory,
                vehicle_observation_radius)
            config=self.config
            radius=vehicle_observation_radius(
                config.roi_min_x,config.roi_max_x,
                config.roi_min_y,config.roi_max_y,
                config.lidar_offset_x_m,config.lidar_offset_y_m)
            self._poses=BoundedPastPoseHistory(self._poses,radius)
            self._d_bounded_pose_history=self._poses
        from .epoch_ingress import install_reference_queue
        install_reference_queue(self)
        selected=self.declare_parameter('d_native_support_bounds',False,
            ParameterDescriptor(read_only=True)).value
        expected='ALL_ORIGINAL_POINT_SUPPORTS_NATIVE_V1'if selected else'ORIGINAL'
        if self.declare_parameter('d_support_bounds_backend',expected,
                ParameterDescriptor(read_only=True)).value!=expected:
            raise ValueError('D_SUPPORT_BOUNDS_BACKEND_SELECTION_MISMATCH')
        if selected:
            from .native_support_bounds import detector_variant
            from edgenode_perception import lidar_obstacle_node as detector
            detector.detect_clusters=detector_variant(detector.detect_clusters)
        ground_selected=self.declare_parameter('d_native_ground_neighbors',False,
            ParameterDescriptor(read_only=True)).value
        ground_expected='ALL_ORIGINAL_GROUND_SEEDS_EXACT_RADIUS_V1'if ground_selected else'ORIGINAL'
        if self.declare_parameter('d_ground_neighbors_backend',ground_expected,
                ParameterDescriptor(read_only=True)).value!=ground_expected:
            raise ValueError('D_GROUND_NEIGHBORS_BACKEND_SELECTION_MISMATCH')
        if ground_selected:
            from .ground_neighbors import detector_variant
            from edgenode_perception import lidar_obstacle_node as detector
            detector.detect_clusters=detector_variant(detector.detect_clusters)
        filter_selected=self.declare_parameter('d_exact_point_filter',False,
            ParameterDescriptor(read_only=True)).value
        if filter_selected:
            from .exact_point_filter import detector_variant
            from edgenode_perception import lidar_obstacle_node as detector
            detector.detect_clusters=detector_variant(detector.detect_clusters)

    def original_imu(self, message):
        self.imu_callback(decode(json.loads(message.data)))

    def localization_callback(self,message):
        super().localization_callback(message)
        history=getattr(self,'_d_bounded_pose_history',None)
        if history is None or not getattr(self,'pose_stamp_ordered',False):return
        stamp=message.header.stamp.sec*10**9+message.header.stamp.nanosec
        if getattr(self,'pose_source_stamp_ns',None)!=stamp:return
        linear=message.twist.twist.linear;angular=message.twist.twist.angular
        history.record_motion(stamp,math.sqrt(linear.x**2+linear.y**2+linear.z**2),angular.z,
            message.twist.covariance,message.pose.covariance)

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
            # Reference admission already permits a newer COMPLETE cloud to
            # replace a pending unpairable predecessor. Apply the SAME rule
            # when original pose/IMU callbacks complete a queued successor.
            # Otherwise a two-epoch coordinator can wait for the predecessor
            # timeout even though its second epoch has fully valid inputs.
            pending = self._pending_cloud
            successor = self._next_cloud
            if pending is not None and successor is not None:
                source = lambda row: (row[0].header.stamp.sec * 10**9
                                      + row[0].header.stamp.nanosec)
                old_ns, new_ns = source(pending), source(successor)
                if (new_ns > old_ns and not self._inputs_paired(old_ns)
                        and self._inputs_paired(new_ns)):
                    self._pending_cloud = successor
                    self._next_cloud = None
                    self.original_complete_successor_promotions += 1
        return super().process_pending_cloud()


class SerializedMainPerceptionNode(OriginalInputDrain, MainPerceptionNode):
    def __init__(self):
        super().__init__()
        self.configure_original_input_drain()

    def reference(self, message):
        self.drain_original_inputs()
        return super().reference(message)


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
