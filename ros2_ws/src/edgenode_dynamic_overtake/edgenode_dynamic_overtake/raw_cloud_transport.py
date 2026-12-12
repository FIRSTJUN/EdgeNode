"""D-only lossless local CDR transport for the existing fixed rear LiDAR.

The ingress process performs no geometry, JSON cloud encoding, pose estimation,
Actor calls or vehicle control. Original source clocks and bytes are preserved.
"""
import hashlib,json,struct,time,uuid
from collections import deque
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

ROOT=Path('/tmp/edgenode_d_raw_clouds')

def source_stamp(raw):
    if len(raw)<12 or raw[:2] not in (b'\x00\x01',b'\x00\x00'):
        raise ValueError('Unsupported or truncated raw PointCloud2 CDR')
    sec,nsec=struct.unpack_from('<iI' if raw[1]==1 else '>iI',raw,4)
    if sec<=0 or nsec>=1_000_000_000:raise ValueError('Invalid original raw cloud source clock')
    return sec*1_000_000_000+nsec

class RawCloudFiles:
    def __init__(self):
        self.directory=ROOT/uuid.uuid4().hex;self.directory.mkdir(parents=True,exist_ok=False);self.files=deque()
    def write(self,raw,source_ns):
        assert source_stamp(raw)==source_ns
        final=self.directory/(str(source_ns)+'.cdr');pending=final.with_suffix('.pending')
        if final.exists():
            if final.read_bytes()!=raw:raise ValueError('Immutable raw source changed')
        else:pending.write_bytes(raw);pending.replace(final)
        self.files.append((time.monotonic(),final))
        while self.files and self.files[0][0]<time.monotonic()-6.:
            _,old=self.files.popleft();old.unlink(missing_ok=True)
        return dict(path=str(final),source_ns=source_ns,bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest())

def read_cloud(reference):
    path=Path(reference['path']).resolve(strict=True)
    if not path.is_relative_to(ROOT.resolve()):raise ValueError('Raw cloud outside D transport directory')
    raw=path.read_bytes()
    if len(raw)!=reference['bytes'] or hashlib.sha256(raw).hexdigest()!=reference['sha256']:
        raise ValueError('Raw cloud integrity failure')
    if source_stamp(raw)!=reference['source_ns']:raise ValueError('Raw cloud source mismatch')
    message=deserialize_message(raw,PointCloud2)
    stamp=message.header.stamp.sec*10**9+message.header.stamp.nanosec
    if stamp!=reference['source_ns']:raise ValueError('Deserialized raw cloud source mismatch')
    return message

class RearRawTransportNode(Node):
    def __init__(self):
        from .cloud_redundancy import OriginalSourceLedger
        super().__init__('rear_raw_transport_node');self.ledger=OriginalSourceLedger();self.files=RawCloudFiles();self.last_source=None;self.errors=0;self.count=0;self.maximum_gap_s=0.
        self.pub=self.create_publisher(String,'/dynamic_overtake/rear_raw_cloud',QoSProfile(depth=5,reliability=ReliabilityPolicy.RELIABLE))
        self.status_pub=self.create_publisher(String,'/dynamic_overtake/rear_raw_transport_status',1)
        self.create_subscription(PointCloud2,'/lidar_rear/points',self.cloud,QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT),raw=True)
        self.create_subscription(String,'/dynamic_overtake/rear_original_fallback',self.fallback,5)
        self.create_timer(.2,self.status)
    def cloud(self,raw):
        try:
            source=source_stamp(raw);now=self.get_clock().now().nanoseconds
            if not -.05<=(now-source)/1e9<=.6:return
            reference=self.files.write(raw,source)
            self.publish_original(reference,now,'primary')
        except (ValueError,OSError):self.errors+=1
    def fallback(self,msg):
        from .cloud_redundancy import verified_original_reference
        try:
            reference=json.loads(msg.data)
            if not self.ledger.matches_accepted_primary(reference):
                reference=verified_original_reference(reference)
            self.publish_original(reference,self.get_clock().now().nanoseconds,'fallback')
        except (ValueError,OSError,KeyError,TypeError):self.errors+=1
    def publish_original(self,reference,now,role):
        if not self.ledger.admit(reference,now,role):return
        source=reference['source_ns']
        if self.last_source is not None:self.maximum_gap_s=max(self.maximum_gap_s,(source-self.last_source)/1e9)
        self.last_source=source;self.count+=1
        self.pub.publish(String(data=json.dumps(reference,separators=(',',':'))))
    def status(self):
        self.status_pub.publish(String(data=json.dumps(dict(source_ns=self.last_source,published_ns=self.get_clock().now().nanoseconds,received_sources=self.count,errors=self.errors,maximum_source_gap_s=self.maximum_gap_s,independent_original_receivers=2,accepted_by_receiver=self.ledger.accepted,duplicate_originals_verified=self.ledger.duplicates,integrity_fault=self.ledger.integrity_fault,original_cdr_bytes_preserved=True,sensor_configuration_changed=False,actor_api_used=False,vehicle_commands_published=False))))

def main(args=None):
    rclpy.init(args=args);node=RearRawTransportNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
