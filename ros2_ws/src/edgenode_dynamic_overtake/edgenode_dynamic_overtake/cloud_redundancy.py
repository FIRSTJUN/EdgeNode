"""Merge independently received COMPLETE original clouds, never inferred data."""
from collections import OrderedDict
import hashlib,json
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

class OriginalSourceLedger:
    def __init__(self):
        self.sources=OrderedDict();self.accepted_roles={};self.latest=0;self.duplicates=0;self.accepted={'primary':0,'fallback':0};self.integrity_fault=False
    def matches_accepted_primary(self,reference):
        source=reference['source_ns'];identity=(reference['bytes'],reference['sha256'])
        return (self.accepted_roles.get(source)=='primary'
                and self.sources.get(source)==identity)
    def admit(self,reference,now,role):
        if self.integrity_fault:return False
        source=reference['source_ns'];identity=(reference['bytes'],reference['sha256'])
        if type(source) is not int or not -.05<=(now-source)/1e9<=.6:return False
        old=self.sources.get(source)
        if old is not None:
            if old!=identity:
                self.integrity_fault=True;raise ValueError('Same original cloud source has different bytes')
            self.duplicates+=1;return False
        self.sources[source]=identity
        while len(self.sources)>64:
            expired,_=self.sources.popitem(last=False)
            self.accepted_roles.pop(expired,None)
        if source<=self.latest:return False
        self.latest=source;self.accepted[role]+=1;self.accepted_roles[source]=role;return True

def verified_original_reference(reference):
    from .raw_cloud_transport import ROOT,source_stamp
    from pathlib import Path
    path=Path(reference['path']).resolve(strict=True)
    if not path.is_relative_to(ROOT.resolve()):raise ValueError('Fallback reference outside owned original transport')
    raw=path.read_bytes()
    if len(raw)!=reference['bytes'] or hashlib.sha256(raw).hexdigest()!=reference['sha256'] or source_stamp(raw)!=reference['source_ns']:
        raise ValueError('Fallback original CDR integrity failure')
    return reference

class FallbackOriginalCloudReceiver(Node):
    def __init__(self):
        from .raw_cloud_transport import RawCloudFiles
        super().__init__('d_rear_original_fallback');self.files=RawCloudFiles();self.latest=0;self.errors=0
        self.pub=self.create_publisher(String,'/dynamic_overtake/rear_original_fallback',5)
        self.create_subscription(PointCloud2,'/lidar_rear/points',self.cloud,QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT),raw=True)
    def cloud(self,raw):
        from .raw_cloud_transport import source_stamp
        try:
            source=source_stamp(raw);now=self.get_clock().now().nanoseconds
            if not -.05<=(now-source)/1e9<=.6 or source<=self.latest:return
            reference=self.files.write(raw,source);self.latest=source
            self.pub.publish(String(data=json.dumps(reference,separators=(',',':'))))
        except (ValueError,OSError):self.errors+=1

def main(args=None):
    rclpy.init(args=args);node=FallbackOriginalCloudReceiver()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
