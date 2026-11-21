"""Explicit D roof worker with exact throughput improvements only."""
from rcl_interfaces.msg import ParameterDescriptor
from edgenode_perception import lidar_obstacle_node as completed_node
from .serialized_roof_perception import SerializedRoofPerceptionNode
from .serialized_perception import _main
from .throughput_roof import detect_clusters

# This entry runs in a dedicated D roof process, never the main detector.
completed_node.detect_clusters = detect_clusters


class ThroughputRoofPerceptionNode(SerializedRoofPerceptionNode):
    def __init__(self):
        super().__init__()
        self.declare_parameter('d_roof_computation', 'EXACT_LAZY_TREE_BOUNDED_SEEDS_V1',
                               ParameterDescriptor(read_only=True))


def main(args=None):
    _main(ThroughputRoofPerceptionNode, args)
