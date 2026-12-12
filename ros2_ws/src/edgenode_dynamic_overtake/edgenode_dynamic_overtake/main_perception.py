"""Unchanged completed main detector, scheduled by D's exact-source relay."""
import json
import rclpy
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String
from rcl_interfaces.msg import ParameterDescriptor
from edgenode_perception.lidar_obstacle_node import LidarObstacleNode
from .paired_clouds import read_main_cloud
from .provenance import implementation_sha256
from .imu_transport import attach

COORDINATED_INGRESS='COORDINATED_ORIGINAL_CDR_V1'
DIRECT_INGRESS='DIRECT_ORIGINAL_POINTCLOUD2_V1'

class MainPerceptionNode(LidarObstacleNode):
    def __init__(self):
        super().__init__()
        self._d_imu_subscription=attach(self,self.imu_callback)
        ingress=self.declare_parameter('d_source_ingress',COORDINATED_INGRESS,
            ParameterDescriptor(read_only=True)).value
        if ingress not in (COORDINATED_INGRESS,DIRECT_INGRESS):
            raise ValueError('Unsupported D main source ingress')
        self._d_source_ingress=ingress
        self.runtime_pub=self.create_publisher(String,'/dynamic_overtake/lidar_obstacle_node/detector_runtime',1)
        self.create_timer(1.,self.runtime)
        if ingress==COORDINATED_INGRESS:
            self.destroy_subscription(self.lidar_sub)
            self.lidar_sub=self.create_subscription(String,
                '/dynamic_overtake/paired_main_raw_cloud',self.reference,1)
    def reference(self,msg):self.lidar_callback(read_main_cloud(json.loads(msg.data)))
    def runtime(self):
        pose_history=getattr(self,'_d_bounded_pose_history',None)
        self.runtime_pub.publish(String(data=json.dumps(dict(implementation_sha256=implementation_sha256(),source_ingress=self.get_parameter('d_source_ingress').value,detector='ORIGINAL_UNCHANGED',all_original_message_fields_preserved=True,d_bounded_past_pose=pose_history.snapshot()if pose_history is not None else dict(enabled=False)))))

def main(args=None):
    rclpy.init(args=args);node=MainPerceptionNode();executor=MultiThreadedExecutor(num_threads=2)
    try:rclpy.spin(node,executor=executor)
    except KeyboardInterrupt:pass
    finally:
        executor.shutdown();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
