"""대기한 원본 수신만 해소하고 보간·신선도 거부는 유지한다."""
from collections import deque
from types import SimpleNamespace
import time

import pytest
from morai_ros2_msgs.msg import EgoVehicleStatus
from nav_msgs.msg import Odometry
from edgenode_dynamic_tracking.ego_history import EgoHistory
from edgenode_dynamic_tracking.node import DynamicTrackingNode
from edgenode_dynamic_overtake.adaptive_ego_velocity import BASIS,measured_source_velocity
from edgenode_dynamic_overtake.ego_ingress import DEPTH,drain_original_ego
from edgenode_dynamic_overtake import tracking_node
from edgenode_dynamic_overtake.tracking_node import RoadTrackingNode
from edgenode_dynamic_overtake.kinematic_time import KinematicTimeHistory,LONG_WINDOW


def message(ns):
    msg=EgoVehicleStatus();msg.header.stamp.sec=ns//10**9;msg.header.stamp.nanosec=ns%10**9
    msg.position.x=ns/1e9*2.
    msg.velocity.x=2.
    return msg


def odometry(ns):
    msg=Odometry();msg.header.frame_id='map'
    msg.header.stamp.sec=ns//10**9;msg.header.stamp.nanosec=ns%10**9
    msg.pose.pose.position.x=ns/1e9*2.;msg.pose.pose.orientation.w=1.
    msg.twist.twist.linear.x=2.
    return msg


class Handle:
    def __init__(self,rows):self.rows=deque((row,{})for row in rows)
    def __enter__(self):return self
    def __exit__(self,*args):pass
    def take_message(self,*args):return self.rows.popleft()if self.rows else None


def owner(messages):
    node=SimpleNamespace(raw_ego_positions=EgoHistory(),kinematic_history=KinematicTimeHistory(),
                         _d_ego_drained=0,_d_ego_ingress={},_d_reported_ego_time_enabled=True)
    node.raw_ego_position_sub=SimpleNamespace(handle=Handle(messages),msg_type=EgoVehicleStatus,raw=False)
    node.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=2_100_000_000))
    node.get_parameter=lambda name:SimpleNamespace(value={
        'd_relative_ego_velocity_basis':BASIS,'acceleration_std_mps2':1.5}[name])
    node.raw_ego_position=lambda msg:RoadTrackingNode.raw_ego_position(node,msg)
    node.reported_ego_time=lambda msg:RoadTrackingNode.reported_ego_time(node,msg)
    node.original_ego_state=lambda msg:RoadTrackingNode.original_ego_state(node,msg)
    return node


def test_queued_originals_supply_the_same_epoch_without_extrapolation_or_rewritten_clock():
    messages=[message(1_500_000_000+i*50_000_000)for i in range(13)]
    node=owner(messages)
    assert measured_source_velocity(node.raw_ego_positions,2_000_000_000)is None
    sample=RoadTrackingNode.source_velocity(node,2_000_000_000)
    assert sample['speed_mps']==pytest.approx(2.)
    assert sample['source_bracket_ns']==[1_700_000_000,2_000_000_000]
    assert [ns for ns,_,_ in node.raw_ego_positions.rows]==[
        m.header.stamp.sec*10**9+m.header.stamp.nanosec for m in messages]
    assert node._d_ego_ingress['drained_this_lookup']==13
    assert node._d_ego_ingress['interpolation_max_gap_ns']==250_000_000
    assert node._d_ego_ingress['requested_source_ns']==2_000_000_000


def test_one_pending_original_stream_supplies_position_and_reported_time_at_identical_sources():
    messages=[message(1_500_000_000+i*50_000_000)for i in range(13)]
    node=owner(messages)
    assert RoadTrackingNode.source_velocity(node,2_000_000_000)is not None
    assert [r[0]for r in node.kinematic_history.rows]==[r[0]for r in node.raw_ego_positions.rows]
    clock=node.kinematic_history.estimate(2_000_000_000)
    assert clock is not None and clock['rate']==pytest.approx(1.)
    assert clock['last_source_ns']==2_000_000_000
    assert node._d_ego_ingress['original_ego_single_subscription']
    assert node._d_ego_ingress['latest_kinematic_source_ns']==2_100_000_000


def test_disabled_reported_time_stays_disabled_and_stale_packets_supply_neither_history():
    node=owner([message(1_500_000_000+i*50_000_000)for i in range(13)])
    node._d_reported_ego_time_enabled=False
    assert RoadTrackingNode.source_velocity(node,2_000_000_000)is not None
    assert not node.kinematic_history.rows
    node=owner([message(1_000_000_000)])
    assert RoadTrackingNode.source_velocity(node,2_000_000_000)is None
    assert not node.raw_ego_positions.rows and not node.kinematic_history.rows


def test_stale_originals_and_unpaired_current_source_still_cannot_grant_speed():
    node=owner([message(1_000_000_000)])
    assert RoadTrackingNode.source_velocity(node,2_000_000_000)is None
    assert not node.raw_ego_positions.rows
    node=owner([message(ns)for ns in [1_500_000_000,1_550_000_000,1_900_000_000,1_950_000_000]])
    assert RoadTrackingNode.source_velocity(node,1_700_000_000)is None
    assert not node._d_ego_ingress['current_pose_available']
    assert RoadTrackingNode.source_velocity(node,2_000_000_000)is None


def test_read_fault_never_falls_back_to_an_older_valid_sample():
    node=owner([])
    for i in range(13):node.raw_ego_positions.add(1_500_000_000+i*50_000_000,(i*.1,0.,0.),0.)
    assert measured_source_velocity(node.raw_ego_positions,2_000_000_000)is not None
    def fail(*args):raise RuntimeError('원본 수신 실패')
    node.raw_ego_position_sub.handle.take_message=fail
    assert RoadTrackingNode.source_velocity(node,2_000_000_000)is None
    assert '원본 수신 실패'in node._d_ego_ingress['error']


def test_drain_work_is_bounded_and_callback_errors_are_not_hidden():
    rows=[message(1_500_000_000+i)for i in range(DEPTH+3)]
    node=owner(rows);seen=[]
    assert drain_original_ego(node.raw_ego_position_sub,seen.append)==DEPTH
    assert seen==rows[:DEPTH]and len(node.raw_ego_position_sub.handle.rows)==3
    with pytest.raises(ValueError):drain_original_ego(node.raw_ego_position_sub,seen.append,limit=DEPTH+1)
    def reject(msg):raise ValueError('원본 callback 오류')
    with pytest.raises(ValueError,match='원본 callback 오류'):
        drain_original_ego(node.raw_ego_position_sub,reject)


def test_reset_rebinds_current_time_provider_to_recovery_proof_helper(monkeypatch):
    old=KinematicTimeHistory(uncertainty_model=LONG_WINDOW)
    node=object.__new__(RoadTrackingNode)
    node.kinematic_history=old;node._d_ego_upper_deadline=None
    node._d_motion_confidence_cache={};node.source_pairs=None;node.scene={}
    node.source_main_frame=None
    node._d_ego_upper_timer=SimpleNamespace(cancel=lambda:None)
    node.pub=tracking_node.TaggedPublisher(None,lambda:None,lambda:None,
        kinematic_time_provider=old.estimate_with_recovery_sources)
    response=SimpleNamespace()
    monkeypatch.setattr(DynamicTrackingNode,'reset',lambda self,request,value:value)
    assert RoadTrackingNode.reset(node,None,response)is response
    provider=node.pub.kinematic_time_provider
    assert provider.__self__ is node.kinematic_history
    assert provider.__func__ is KinematicTimeHistory.estimate_with_recovery_sources
    assert node.kinematic_history is not old
    assert node.kinematic_history.uncertainty_model==LONG_WINDOW


@pytest.fixture
def pending_ego_join(monkeypatch):
    clock = SimpleNamespace(now_ns=0)
    monkeypatch.setattr(tracking_node, 'time', SimpleNamespace(monotonic_ns=lambda: clock.now_ns))
    node = object.__new__(RoadTrackingNode)
    vars(node).update(vars(owner([])))
    node.original_ego_state = RoadTrackingNode.original_ego_state.__get__(node)
    node.raw_ego_position = RoadTrackingNode.raw_ego_position.__get__(node)
    node.reported_ego_time = RoadTrackingNode.reported_ego_time.__get__(node)
    node._d_ego_upper_deadline = None
    timer_calls = []
    node._d_ego_upper_timer = SimpleNamespace(reset=lambda: timer_calls.append('reset'),
                                             cancel=lambda: timer_calls.append('cancel'))
    for stamp in range(1_600_000_000, 2_050_000_000, 50_000_000):
        node.original_ego_state(message(stamp))
    source = 2_002_000_000
    node.last_source = 1_900_000_000
    node.pending = {'status': {'source_stamp_ns': source}}
    node.ego = SimpleNamespace(sample=lambda stamp: stamp)
    processed = []

    def commit(tracker):
        stamp = tracker.pending['status']['source_stamp_ns']
        processed.append((stamp, tracker.source_velocity(stamp)))
        tracker.pending = None

    monkeypatch.setattr(DynamicTrackingNode, 'process', commit)
    return node, source, timer_calls, processed, clock


@pytest.mark.parametrize('offset_ns',[0,2_000_000])
def test_nearby_lidar_epoch_waits_for_original_upper_bracket(pending_ego_join,offset_ns):
    node, source, timer_calls, processed, clock = pending_ego_join
    source += offset_ns
    node.pending['status']['source_stamp_ns'] = source
    node.process()
    clock.now_ns = 75_000_000
    node.process()
    assert timer_calls == ['reset']
    assert node._d_ego_upper_timer.timer_period_ns == 150_000_000
    assert processed == []
    node.receive_original_ego(message(2_050_000_000))
    assert timer_calls[-1] == 'cancel'
    assert node._d_ego_upper_deadline is None
    [(used_source, observation)] = processed
    assert used_source == source
    assert observation['source_bracket_ns'] == [source - 300_000_000, source]
    assert observation['speed_mps'] == pytest.approx(2.)


def test_adaptive_past_endpoint_waits_even_when_nominal_endpoint_is_unpaired(
        pending_ego_join):
    node,source,timer_calls,processed,_=pending_ego_join
    node.raw_ego_positions=EgoHistory()
    for stamp in (1_600_000_000,1_900_000_000,2_000_000_000):
        node.original_ego_state(message(stamp))
    assert node.raw_ego_positions.sample(source-300_000_000) is None

    node.process()

    assert timer_calls==['reset'] and processed==[]
    node.receive_original_ego(message(2_050_000_000))
    assert timer_calls[-1]=='cancel'
    [(used_source,observation)]=processed
    assert used_source==source
    assert observation['basis']==BASIS
    assert observation['source_bracket_ns']==[1_600_000_000,source]


def test_nearby_lidar_epoch_waits_for_localization_upper_bracket_too(
        pending_ego_join):
    node, source, timer_calls, processed, _ = pending_ego_join
    node.ego=EgoHistory()
    for stamp in range(1_600_000_000,2_050_000_000,50_000_000):
        node.ego.add(stamp,(stamp/1e9*2.,0.,0.),2.)
    node.process()
    assert timer_calls == ['reset'] and processed == []
    # Raw Ego status can arrive first without exposing a transient tracking
    # rejection while the same-source localization upper bracket is in flight.
    node.receive_original_ego(message(2_050_000_000))
    assert processed == []
    node.ego.add(2_050_000_000,(4.1,0.,0.),2.)
    node.process()
    assert timer_calls[-1] == 'cancel'
    [(used_source, observation)] = processed
    assert used_source == source
    assert observation['source_bracket_ns'] == [source-300_000_000,source]


def test_pending_epoch_drains_arrived_ego_and_localization_before_rejection(
        pending_ego_join):
    node, source, timer_calls, processed, _ = pending_ego_join
    node.ego=EgoHistory()
    for stamp in range(1_600_000_000,2_050_000_000,50_000_000):
        node.ego.add(stamp,(stamp/1e9*2.,0.,0.),2.)
    node.raw_ego_position_sub.handle=Handle([message(2_050_000_000)])
    node.odom_sub=SimpleNamespace(
        handle=Handle([odometry(2_050_000_000)]),msg_type=Odometry,raw=False)
    node._record_odom=DynamicTrackingNode._record_odom.__get__(node)
    node._d_localization_drained=0
    node.process()
    assert timer_calls==[]
    assert node._d_localization_drained==1
    [(used_source, observation)] = processed
    assert used_source==source
    assert observation['source_bracket_ns']==[source-300_000_000,source]


def test_unbridgeable_localization_gap_keeps_immediate_rejection(
        pending_ego_join):
    node, source, timer_calls, processed, _ = pending_ego_join
    node.ego=EgoHistory()
    for stamp in (1_500_000_000,1_600_000_000):
        node.ego.add(stamp,(0.,0.,0.),0.)
    node.process()
    assert processed == [(source,None)]
    assert timer_calls == []


def test_ego_wait_expiry_continues_through_original_rejection(pending_ego_join):
    node, source, timer_calls, processed, _ = pending_ego_join
    node.process()
    assert not processed
    node.expire_ego_upper_wait()
    assert processed == [(source, None)]
    assert timer_calls.count('reset') == 1
    assert node._d_ego_upper_deadline is None


def test_previous_source_expiry_caps_the_ego_join(pending_ego_join):
    node, source, timer_calls, processed, clock = pending_ego_join
    node.last_source = 1_610_000_000
    node.process()
    assert node._d_ego_upper_timer.timer_period_ns == 10_000_000
    clock.now_ns = 10_000_000
    node.process()
    assert processed == [(source, None)]
    assert timer_calls == ['reset', 'cancel']


def test_unbridgeable_ego_source_gap_does_not_delay_existing_rejection(pending_ego_join):
    node, _, timer_calls, processed, _ = pending_ego_join
    source = 2_000_000_000 + node.raw_ego_positions.max_gap_ns + 1
    node.pending['status']['source_stamp_ns'] = source
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=source))
    assert node.raw_ego_positions.sample(source-300_000_000) is not None
    node.process()
    assert processed == [(source, None)]
    assert timer_calls == []


def test_real_dds_pending_original_messages_are_consumed_without_executing_the_subscription_callback():
    import rclpy
    from rclpy.context import Context
    from rclpy.node import Node
    context=Context();context.init(domain_id=118)
    writer=Node('d_ego_ingress_writer',context=context)
    reader=Node('d_ego_ingress_reader',context=context)
    callback_rows=[]
    sub=reader.create_subscription(EgoVehicleStatus,'/d_ego_ingress_original',callback_rows.append,DEPTH)
    pub=writer.create_publisher(EgoVehicleStatus,'/d_ego_ingress_original',DEPTH)
    try:
        end=time.monotonic()+3.
        while not pub.get_subscription_count()and time.monotonic()<end:
            rclpy.spin_once(writer,timeout_sec=.01)
        assert pub.get_subscription_count()==1
        expected=[message(1_500_000_000+i*50_000_000)for i in range(13)]
        for msg in expected:pub.publish(msg)
        received=[];end=time.monotonic()+3.
        while len(received)<len(expected)and time.monotonic()<end:
            drain_original_ego(sub,received.append);time.sleep(.005)
        assert callback_rows==[]
        assert received==expected
    finally:
        writer.destroy_node();reader.destroy_node();context.shutdown()
