"""Real DDS history must retain both admitted epochs while callbacks are busy."""
import time
import pytest
import rclpy
from rclpy.context import Context
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
from edgenode_dynamic_overtake.epoch_ingress import install_reference_queue,install_pair_publishers


@pytest.mark.parametrize('depth',[1,2])
def test_real_dds_two_original_references_waiting_for_a_busy_consumer(depth):
    context=Context();context.init(domain_id=117)
    options=[Parameter('d_original_reference_depth',value=depth)]
    sender=Node('d92_original_sender',context=context,parameter_overrides=options)
    receiver=Node('d92_original_receiver',context=context,parameter_overrides=options)
    sender.main_pub=sender.create_publisher(String,'/d92_main_original',1)
    sender.roof_pub=sender.create_publisher(String,'/d92_roof_original',1)
    received=[];callback=lambda msg:received.append(msg.data)
    receiver.lidar_sub=receiver.create_subscription(String,'/d92_main_original',callback,1)
    old=receiver.lidar_sub;old_pub=sender.main_pub
    try:
        install_reference_queue(receiver);install_pair_publishers(sender)
        assert receiver.lidar_sub.callback is callback
        assert receiver.lidar_sub.callback_group is receiver.default_callback_group
        assert receiver.lidar_sub.qos_profile.depth==sender.main_pub.qos_profile.depth==depth
        assert sender.roof_pub.qos_profile.depth==depth
        if depth==1:assert receiver.lidar_sub is old and sender.main_pub is old_pub
        deadline=time.monotonic()+3.
        while sender.main_pub.get_subscription_count()!=1 and time.monotonic()<deadline:time.sleep(.01)
        assert sender.main_pub.get_subscription_count()==1
        original=['{"source_ns":1795296252200000000,"sha256":"original-first"}',
                  '{"source_ns":1795296252309000000,"sha256":"original-second"}']
        for payload in original:
            sender.main_pub.publish(String(data=payload));time.sleep(.04)
        # No executor callback runs while the original detector is busy.
        time.sleep(.08);taken=[]
        while True:
            with receiver.lidar_sub.handle:
                row=receiver.lidar_sub.handle.take_message(String,False)
            if row is None:break
            taken.append(row[0].data)
        assert not received
        assert taken==(original if depth==2 else original[-1:])
    finally:
        receiver.destroy_node();sender.destroy_node();context.shutdown()


@pytest.mark.parametrize('depth',[0,3])
def test_unbounded_or_empty_queue_cannot_be_selected(depth):
    context=Context();context.init(domain_id=117)
    node=Node('d92_invalid_depth',context=context,parameter_overrides=[Parameter('d_original_reference_depth',value=depth)])
    try:
        with pytest.raises(ValueError,match='DEPTH_INVALID'):install_pair_publishers(node)
    finally:node.destroy_node();context.shutdown()


def test_default_leaves_original_reference_endpoint_untouched():
    context=Context();context.init(domain_id=117);node=Node('d92_default_depth',context=context)
    node.lidar_sub=node.create_subscription(String,'/d92_default_original',lambda msg:None,1)
    old=node.lidar_sub
    try:
        install_reference_queue(node)
        assert node.lidar_sub is old and node.get_parameter('d_original_reference_depth').value==1
    finally:node.destroy_node();context.shutdown()


def test_selected_roof_queue_keeps_original_pose_interpolation_limit():
    from edgenode_dynamic_overtake.serialized_roof_perception import SerializedRoofPerceptionNode
    rclpy.init(args=['--ros-args','-r','__node:=rear_lidar_obstacle_node','--params-file',
        '/workspace/config/s4_d/perception_rear.yaml','-p','d_original_reference_depth:=2'],domain_id=117)
    node=SerializedRoofPerceptionNode()
    try:
        assert node.lidar_sub.qos_profile.depth==2
        assert node._poses.max_gap_ns==250_000_000
        node._poses.add(1_000_000_000,(0.,0.,0.));node._poses.add(1_270_000_000,(0.,0.,0.))
        assert node._poses.sample(1_001_000_000)is None
        assert node._source_pair_wait_ns==250_000_000
        assert node.sensor_status.source_stamp_ns==0
    finally:node.destroy_node();rclpy.shutdown()
