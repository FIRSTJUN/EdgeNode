"""D-only forward interpretation of the EXISTING fixed HDL64 raw source.

The completed Perception implementation performs all filtering, source-pose,
gravity, clustering and atomic status checks unchanged. This adapter replaces
only its large DDS ingress with the original-byte local transport.
"""
import json
import rclpy
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String
from edgenode_perception.lidar_obstacle_node import LidarObstacleNode
from .raw_cloud_transport import read_cloud

class RoofFrontPerceptionNode(LidarObstacleNode):
    def __init__(self):
        super().__init__()
        self.destroy_subscription(self.lidar_sub)
        self.lidar_sub=self.create_subscription(String,'/dynamic_overtake/rear_raw_cloud',self.raw_reference,5)
    def raw_reference(self,message):
        cloud=read_cloud(json.loads(message.data))
        if cloud.header.frame_id!='d_roof_lidar':raise ValueError('User-fixed HDL64 source frame changed')
        self.lidar_callback(cloud)

def main(args=None):
    rclpy.init(args=args);node=RoofFrontPerceptionNode();executor=MultiThreadedExecutor(num_threads=2)
    try:rclpy.spin(node,executor=executor)
    except KeyboardInterrupt:pass
    finally:
        executor.shutdown();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
