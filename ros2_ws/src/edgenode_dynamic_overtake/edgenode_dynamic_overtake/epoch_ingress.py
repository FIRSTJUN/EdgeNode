"""Opt-in receive history matching D's existing two-epoch work bound.

Only internal original-CDR reference endpoints change. Sensor endpoints,
message bytes, source clocks, pairing/admission/processing deadlines and
complete-triple permission remain untouched.
"""
from copy import copy
import json
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String


def reference_depth(node):
    depth=node.declare_parameter('d_original_reference_depth',1,
        ParameterDescriptor(read_only=True)).value
    if type(depth)is not int or depth not in (1,2):
        raise ValueError('D_ORIGINAL_REFERENCE_DEPTH_INVALID')
    return depth


def install_reference_queue(node):
    depth=reference_depth(node)
    if depth==1:return
    old=node.lidar_sub;qos=copy(old.qos_profile);qos.depth=depth
    topic,kind,callback,raw,group=(old.topic_name,old.msg_type,old.callback,old.raw,old.callback_group)
    node.destroy_subscription(old)
    node.lidar_sub=node.create_subscription(kind,topic,callback,qos,raw=raw,callback_group=group)
    publish_depth_runtime(node,False)


def install_pair_publishers(node):
    depth=reference_depth(node)
    if depth==1:return
    for name in ('main_pub','roof_pub'):
        old=getattr(node,name);topic,kind=old.topic_name,old.msg_type
        qos=copy(old.qos_profile);qos.depth=depth
        node.destroy_publisher(old)
        setattr(node,name,node.create_publisher(kind,topic,qos))
    publish_depth_runtime(node,True)


def publish_depth_runtime(node,publisher):
    from .provenance import implementation_sha256
    node._d_reference_runtime_pub=node.create_publisher(String,
        '/dynamic_overtake/'+node.get_name()+'/original_reference_runtime',1)
    def tick():
        endpoints=[node.main_pub,node.roof_pub]if publisher else[node.lidar_sub]
        node._d_reference_runtime_pub.publish(String(data=json.dumps(dict(
            implementation_sha256=implementation_sha256(),node=node.get_name(),
            published_ns=node.get_clock().now().nanoseconds,
            kind='PUBLISHER'if publisher else'SUBSCRIPTION',
            endpoints=[dict(topic=x.topic_name,depth=x.qos_profile.depth,
                reliability=int(x.qos_profile.reliability),history=int(x.qos_profile.history))for x in endpoints],
            source_clocks_and_all_bytes_unchanged=True))))
    node._d_reference_runtime_timer=node.create_timer(1.,tick)
