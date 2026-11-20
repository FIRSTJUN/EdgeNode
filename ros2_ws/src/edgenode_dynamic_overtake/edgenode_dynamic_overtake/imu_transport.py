"""Complete original IMU CDR relay for D's independently scheduled readers."""
import base64,hashlib,json
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from rcl_interfaces.msg import ParameterDescriptor
from .raw_cloud_transport import source_stamp
from .provenance import implementation_sha256

def encode(raw):
    return dict(source_ns=source_stamp(raw),bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest(),original_cdr=base64.b64encode(raw).decode())

def decode(value):
    raw=base64.b64decode(value['original_cdr'],validate=True)
    if (len(raw)!=value['bytes'] or hashlib.sha256(raw).hexdigest()!=value['sha256']
            or source_stamp(raw)!=value['source_ns']):raise ValueError('Original IMU integrity or clock mismatch')
    return deserialize_message(raw,Imu)

def attach(node,callback):
    """Replace only this D process's DDS reader; preserve its original callback."""
    for sub in list(node.subscriptions):
        if sub.msg_type is Imu and sub.topic_name=='/Imu':node.destroy_subscription(sub)
    node.declare_parameter('d_imu_ingress','ORIGINAL_CDR_RELIABLE_V1',ParameterDescriptor(read_only=True))
    def receive(msg):callback(decode(json.loads(msg.data)))
    group=getattr(node,'_sensor_input_group',None)
    return node.create_subscription(String,'/dynamic_overtake/imu_source_frame',receive,
        QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE),callback_group=group)

class ImuTransport(Node):
    def __init__(self):
        super().__init__('d_imu_source_transport');self.last=None;self.count=0;self.errors=0;self.max_gap=0.
        self.pub=self.create_publisher(String,'/dynamic_overtake/imu_source_frame',QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE))
        self.status_pub=self.create_publisher(String,'/dynamic_overtake/imu_source_status',1)
        self.create_subscription(Imu,'/Imu',self.receive,QoSProfile(depth=100,reliability=ReliabilityPolicy.BEST_EFFORT),raw=True)
        self.create_timer(.2,self.status)
    def receive(self,raw):
        try:
            value=encode(raw);stamp=value['source_ns'];now=self.get_clock().now().nanoseconds
            if not -.05<=(now-stamp)/1e9<=.6 or self.last is not None and stamp<=self.last:return
            if self.last is not None:self.max_gap=max(self.max_gap,(stamp-self.last)/1e9)
            self.last=stamp;self.count+=1;self.pub.publish(String(data=json.dumps(value,separators=(',',':'))))
        except (ValueError,TypeError):self.errors+=1
    def status(self):
        self.status_pub.publish(String(data=json.dumps(dict(implementation_sha256=implementation_sha256(),published_ns=self.get_clock().now().nanoseconds,source_ns=self.last,original_sources=self.count,maximum_source_gap_s=self.max_gap,errors=self.errors,original_cdr_and_source_clock_unchanged=True,orientation_inferred=False,sensor_configuration_changed=False))))

def main(args=None):
    rclpy.init(args=args);node=ImuTransport()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
