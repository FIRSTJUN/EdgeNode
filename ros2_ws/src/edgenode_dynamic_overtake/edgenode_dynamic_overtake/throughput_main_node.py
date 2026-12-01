"""Integrated-F latest-value main safety detector."""
from copy import copy
import threading

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from edgenode_perception import lidar_obstacle_node as completed_node

from .main_perception import DIRECT_INGRESS
from .serialized_perception import SerializedMainPerceptionNode
from .throughput_roof import detect_clusters


# Keep every detector predicate, point, ground proof and footprint unchanged.
# Only the complete radius graph representation changes from all SciPy pairs
# to an exact native spanning forest, as already used by both F roof workers.
completed_node.detect_clusters = detect_clusters


class ThroughputMainPerceptionNode(SerializedMainPerceptionNode):
    def __init__(self):
        super().__init__()
        self._d_direct_latest_enabled = False
        self._d_direct_cloud_lock = threading.Lock()
        self._d_direct_cloud = None
        self._d_direct_cloud_received = 0
        self._d_direct_cloud_replaced = 0
        self._d_direct_unpaired_since_ns = None
        if self._d_source_ingress == DIRECT_INGRESS:
            # Raw reception is a tiny latest-value write on the other executor
            # worker.  It never touches detector state.  The original default
            # group remains the sole owner of pairing, geometry and publish.
            old = self.lidar_sub
            qos = copy(old.qos_profile)
            topic, kind, raw = old.topic_name, old.msg_type, old.raw
            self.destroy_subscription(old)
            self._d_direct_cloud_group = MutuallyExclusiveCallbackGroup()
            self.lidar_sub = self.create_subscription(
                kind, topic, self._queue_direct_cloud, qos, raw=raw,
                callback_group=self._d_direct_cloud_group,
            )
            self._d_direct_latest_enabled = True
        self.declare_parameter(
            'd_main_computation',
            'LATEST_ORIGINAL_EXACT_NATIVE_V1',
            ParameterDescriptor(read_only=True),
        )

    @staticmethod
    def _cloud_source_ns(row):
        stamp = row[0].header.stamp
        return stamp.sec * 10**9 + stamp.nanosec

    def _queue_direct_cloud(self, message):
        row = (message, self.get_clock().now().nanoseconds)
        with self._d_direct_cloud_lock:
            if self._d_direct_cloud is not None:
                self._d_direct_cloud_replaced += 1
            self._d_direct_cloud = row
            self._d_direct_cloud_received += 1

    def _take_direct_cloud(self):
        with self._d_direct_cloud_lock:
            row = self._d_direct_cloud
            self._d_direct_cloud = None
            return row

    def process_pending_cloud(self):
        if not getattr(self, '_d_direct_latest_enabled', False):
            return super().process_pending_cloud()

        # This callback stays in the detector's original mutually-exclusive
        # group.  Admit the newest original pose/IMU samples before selecting
        # a cloud, exactly as the completed serialized detector did.
        self.drain_original_inputs()
        rows = [row for row in (
            self._pending_cloud, self._next_cloud,
            self._take_direct_cloud(),
        ) if row is not None]
        self._pending_cloud = self._next_cloud = None
        if not rows:
            return

        # Multiple paths can expose the same Python message during the launch
        # transition.  Keep one immutable original per source identity.
        by_source = {}
        for row in rows:
            by_source[self._cloud_source_ns(row)] = row
        rows = list(by_source.values())
        complete = [row for row in rows
                    if self._inputs_paired(self._cloud_source_ns(row))]
        if complete:
            selected = max(complete, key=self._cloud_source_ns)
            selected_ns = self._cloud_source_ns(selected)
            # If a newer cloud still lacks its matching pose/IMU, preserve it
            # for the next turn; never process an older complete cloud twice.
            later = [row for row in rows
                     if self._cloud_source_ns(row) > selected_ns]
            if later:
                self._pending_cloud = max(later, key=self._cloud_source_ns)
                if self._d_direct_unpaired_since_ns is None:
                    self._d_direct_unpaired_since_ns = self._pending_cloud[1]
            else:
                self._d_direct_unpaired_since_ns = None
            return self.lidar_callback(selected[0], allow_defer=False)

        # Latest-value replacement must not mask a genuinely missing pairing.
        # Start one continuous deadline across replacements and publish the
        # existing conservative IMU/localization failure when it expires.
        newest = max(rows, key=self._cloud_source_ns)
        self._pending_cloud = newest
        if self._d_direct_unpaired_since_ns is None:
            self._d_direct_unpaired_since_ns = min(row[1] for row in rows)
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self._d_direct_unpaired_since_ns >= self._source_pair_wait_ns:
            self._pending_cloud = None
            self._d_direct_unpaired_since_ns = None
            return self.lidar_callback(newest[0], allow_defer=False)


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=2)
    try:
        node = ThroughputMainPerceptionNode()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
