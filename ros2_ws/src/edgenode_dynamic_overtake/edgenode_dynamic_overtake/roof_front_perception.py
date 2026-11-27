"""D-only front/rear interpretation of the EXISTING fixed HDL64 raw source.

The completed Perception implementation performs all filtering, source-pose,
gravity, clustering and atomic status checks unchanged. This adapter replaces
its large DDS ingress with original-byte local transport and its complete
radius edge list with an exactly equivalent linear-size spanning forest.
"""
import json
import rclpy
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String
from rcl_interfaces.msg import ParameterDescriptor
from .provenance import implementation_sha256,manifest
from edgenode_perception.lidar_obstacle_node import LidarObstacleNode
from .raw_cloud_transport import read_cloud
from .radius_components import detect_clusters
from .imu_transport import attach
import edgenode_perception.lidar_obstacle_node as completed_node
# This Python process belongs only to the explicit D roof adapter.
completed_node.detect_clusters=detect_clusters

class RoofFrontPerceptionNode(LidarObstacleNode):
    def __init__(self):
        super().__init__()
        self._d_imu_subscription=attach(self,self.imu_callback)
        self.declare_parameter('d_radius_component_backend','EXACT_RADIUS_FOREST_V1',ParameterDescriptor(read_only=True))
        self.detector_runtime=self.create_publisher(String,'/dynamic_overtake/'+self.get_name()+'/detector_runtime',1)
        self.create_timer(1.,self.publish_detector_runtime)
        self.destroy_subscription(self.lidar_sub)
        self.lidar_sub=self.create_subscription(String,'/dynamic_overtake/rear_raw_cloud',self.raw_reference,1)
    def publish_detector_runtime(self):
        pose_history=getattr(self,'_d_bounded_pose_history',None)
        self.detector_runtime.publish(String(data=json.dumps(dict(node=self.get_name(),implementation_sha256=implementation_sha256(),
            backend=self.get_parameter('d_radius_component_backend').value,native_binary_sha256=manifest().get('native_radius_binary'),
            original_points_filters_transforms_and_source_clocks_unchanged=True,
            d_bounded_past_pose=pose_history.snapshot()if pose_history is not None else dict(enabled=False)))))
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
