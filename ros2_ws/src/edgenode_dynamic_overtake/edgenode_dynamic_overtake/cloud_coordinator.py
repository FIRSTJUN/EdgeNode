"""Coordinate D detector work without modifying MORAI sensor configuration."""
import json
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from .paired_clouds import MainCloudFiles,CloudPairSchedule
from .raw_cloud_transport import source_stamp
from .provenance import implementation_sha256

class CloudCoordinator(Node):
    def __init__(self):
        super().__init__('d_cloud_coordinator');self.schedule=CloudPairSchedule();self.files=MainCloudFiles();self.sent=0;self.errors=0
        self.main_pub=self.create_publisher(String,'/dynamic_overtake/paired_main_raw_cloud',1)
        self.roof_pub=self.create_publisher(String,'/dynamic_overtake/paired_roof_raw_cloud',1)
        self.status_pub=self.create_publisher(String,'/dynamic_overtake/coordinated_source_status',1)
        self.create_subscription(PointCloud2,'/lidar/points',self.main,QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT),raw=True)
        self.create_subscription(String,'/dynamic_overtake/rear_raw_cloud',self.roof,5)
        for kind,topic in [('main','/perception/lidar_frame'),('roof','/perception/roof_front_lidar_frame')]:
            self.create_subscription(String,topic,lambda msg,k=kind:self.ack(k,msg),5)
        # Source and detector acknowledgements are the only events which can
        # make a new exact pair dispatchable.  Dispatch from those callbacks;
        # retain a low-rate timer only to advance the unchanged 350 ms failure
        # deadline when an acknowledgement never arrives.  The former 5 ms
        # polling loop consumed a core fraction while no pair state changed.
        self.create_timer(.05,self.tick);self.create_timer(.2,self.status)
    def main(self,raw):
        try:self.schedule.add('main',source_stamp(raw),raw);self.tick()
        except (ValueError,TypeError):self.errors+=1
    def roof(self,msg):
        try:
            value=json.loads(msg.data);self.schedule.add('roof',value['source_ns'],value);self.tick()
        except (ValueError,KeyError,TypeError):self.errors+=1
    def ack(self,kind,msg):
        try:
            status=json.loads(msg.data)['status'];self.schedule.acknowledge(kind,status['source_stamp_ns'],status['state'].startswith('READY_'));self.tick()
        except (ValueError,KeyError,TypeError):self.errors+=1
    def tick(self):
        pair=self.schedule.take(self.get_clock().now().nanoseconds)
        if pair is None:return
        stamp,raw,roof=pair
        try:
            # F consumes the original main PointCloud2 directly.  Keep its raw
            # sample in the epoch join, but do not hash and write a second CDR
            # copy when no coordinated-main detector subscribes.  D/E's
            # coordinated ingress still sees a subscriber and retains the
            # byte-identical file/reference transport.
            if self.main_pub.get_subscription_count():
                main=self.files.write(raw,stamp)
                self.main_pub.publish(String(data=json.dumps(main,separators=(',',':'))))
            self.roof_pub.publish(String(data=json.dumps(roof,separators=(',',':'))));self.sent+=1
        except (ValueError,OSError,TypeError):self.errors+=1
    def status(self):
        active=self.schedule.inflight
        self.status_pub.publish(String(data=json.dumps(dict(mode='COORDINATED_EXACT_SOURCE_PAIR_V1',implementation_sha256=implementation_sha256(),published_ns=self.get_clock().now().nanoseconds,pairs_sent=self.sent,errors=self.errors,processing_timeouts=self.schedule.timeouts,inflight=None if active is None else dict(active,done=sorted(active['done'])),original_source_clocks_and_all_points_unchanged=True,sensor_configuration_changed=False,vehicle_commands_published=False))))

def main(args=None):
    rclpy.init(args=args);node=CloudCoordinator()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
