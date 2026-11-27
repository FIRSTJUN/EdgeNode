"""Actual R18 source-clock speed mismatch, preserved B and fresh input gates."""
import base64
import bisect
import copy
import importlib.util
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import rclpy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from morai_ros2_msgs.msg import EgoVehicleStatus,GPSMessage
from sensor_msgs.msg import Imu
from edgenode_static20_experiment.source_time_localization import SourceTimeLocalizationNode,source_ns
from edgenode_dynamic_overtake.source_localization import SourceGPSLocalizationNode


@pytest.fixture(scope='module')
def inputs():
    value=json.loads((Path(__file__).parent/'data/d100-r18-source-speed-vs-position.json').read_text())
    kinds={'/gps':GPSMessage,'/Imu':Imu,'/ego_vehicle_status':EgoVehicleStatus}
    return [(x['topic'],x['bag_ns'],deserialize_message(base64.b64decode(x['cdr_base64']),kinds[x['topic']]))for x in value['inputs']]


@pytest.fixture(scope='module')
def ros():
    previous=os.environ.get('ROS_DOMAIN_ID');os.environ['ROS_DOMAIN_ID']='118'
    rclpy.init(args=['--ros-args','--params-file','/workspace/config/s4_d/localization_source_time.yaml'])
    try:yield
    finally:
        rclpy.shutdown()
        if previous is None:os.environ.pop('ROS_DOMAIN_ID',None)
        else:os.environ['ROS_DOMAIN_ID']=previous


def replay(klass,inputs,*,alter_ego_positions=False):
    node=klass();clock=[inputs[0][1]];outputs=[]
    node.get_clock=lambda:SimpleNamespace(now=lambda:Time(nanoseconds=clock[0]))
    def publish(msg):
        outputs.append(dict(source_ns=source_ns(msg),position=[msg.pose.pose.position.x,msg.pose.pose.position.y],
            covariance=node.ekf.get_covariance().copy(),gps_velocity_source_ns=getattr(node,'_d_gps_velocity_ns',None)))
    node.odometry_publisher=SimpleNamespace(publish=publish)
    try:
        for topic,ns,original in inputs:
            clock[0]=ns;msg=original
            if alter_ego_positions and topic=='/ego_vehicle_status':
                msg=copy.deepcopy(original);msg.position.x=1e8;msg.position.y=-1e8
            callback=node.gps_callback if topic=='/gps'else node.imu_callback if topic=='/Imu'else node.vehicle_velocity_callback
            callback(msg)
        return node,clock,outputs
    except BaseException:node.destroy_node();raise


def test_actual_gps_source_speed_avoids_reported_clock_position_drift(ros,inputs):
    legacy,_,old=replay(SourceTimeLocalizationNode,inputs)
    node,_,new=replay(SourceGPSLocalizationNode,inputs)
    try:
        raw={source_ns(m):(m.position.x,m.position.y)for t,_,m in inputs if t=='/ego_vehicle_status'};times=sorted(raw)
        def errors(rows):
            result=[]
            for row in rows:
                ns=row['source_ns'];i=bisect.bisect_left(times,ns)
                if not 1795432295185475906<=ns or i==0 or i==len(times)or times[i]-times[i-1]>250_000_000:continue
                lo,hi=times[i-1],times[i];u=(ns-lo)/(hi-lo)
                actual=[(1-u)*a+u*b for a,b in zip(raw[lo],raw[hi])]
                result.append(math.dist(row['position'],actual))
            return result
        assert np.percentile(errors(old),95)>1.5
        assert np.percentile(errors(new),95)<.3
        assert {r['source_ns']for r in new}<={source_ns(m)for t,_,m in inputs if t=='/Imu'}
        assert any('vehicle_velocity'in e for e in legacy.ekf.events.values())
        assert not any('vehicle_velocity'in e for e in node.ekf.events.values())
        assert any(r['gps_velocity_source_ns']is not None for r in new)
        assert all(r['gps_velocity_source_ns']is None or r['gps_velocity_source_ns']<=r['source_ns']for r in new)
        for row in new:
            np.testing.assert_allclose(row['covariance'],row['covariance'].T,atol=1e-12)
            assert np.linalg.eigvalsh(row['covariance']).min()>-1e-12
    finally:legacy.destroy_node();node.destroy_node()


def test_absolute_ego_position_never_enters_the_source_filter(ros,inputs):
    first,_,a=replay(SourceGPSLocalizationNode,inputs)
    second,_,b=replay(SourceGPSLocalizationNode,inputs,alter_ego_positions=True)
    try:
        assert len(a)==len(b)>30
        for x,y in zip(a,b):
            assert x['source_ns']==y['source_ns']and x['position']==y['position']
            np.testing.assert_array_equal(x['covariance'],y['covariance'])
    finally:first.destroy_node();second.destroy_node()


def stamped(message,ns):
    message=copy.deepcopy(message);message.header.stamp=Time(nanoseconds=ns).to_msg();return message


def test_reported_stream_cannot_renew_stale_gps_and_valid_gps_position_recovers(ros,inputs):
    node,clock,outputs=replay(SourceGPSLocalizationNode,inputs)
    try:
        gps=next(m for t,_,m in reversed(inputs)if t=='/gps')
        imu=next(m for t,_,m in reversed(inputs)if t=='/Imu')
        ego=next(m for t,_,m in reversed(inputs)if t=='/ego_vehicle_status')
        now=max(source_ns(gps),source_ns(imu),source_ns(ego))+800_000_000;clock[0]=now+30_000_000
        before=len(outputs);node.vehicle_velocity_callback(stamped(ego,now+5_000_000));node.imu_callback(stamped(imu,now+20_000_000))
        assert len(outputs)==before
        assert node._pose_source_reason=='SOURCE_EPOCH_STALE_OR_UNAVAILABLE'
        # A gap beyond the existing .5s derivative gate supplies no speed
        # pseudo-measurement, but the current GPS position still informs the
        # original EKF. Its covariance and all original .6s guards remain.
        clock[0]+=100_000_000;node.gps_callback(stamped(gps,now+100_000_000));node.vehicle_velocity_callback(stamped(ego,now+105_000_000));node.imu_callback(stamped(imu,now+120_000_000))
        assert len(outputs)>before and node._pose_source_reason==''
        assert 'gps_velocity'not in node.ekf.events.get(now+100_000_000,{})
    finally:node.destroy_node()


def test_same_source_gps_arriving_after_imu_completes_original_epoch_once(ros,inputs):
    node,clock,outputs=replay(SourceGPSLocalizationNode,inputs)
    try:
        gps=next(m for t,_,m in reversed(inputs)if t=='/gps')
        imu=next(m for t,_,m in reversed(inputs)if t=='/Imu')
        ego=next(m for t,_,m in reversed(inputs)if t=='/ego_vehicle_status')
        previous=node.ekf.last_output_ns
        epoch=previous+700_000_000
        completions=node._d_late_gps_odometry_completions
        clock[0]=epoch+1_000_000
        node.vehicle_velocity_callback(stamped(ego,epoch-5_000_000))
        before=len(outputs);node.imu_callback(stamped(imu,epoch))
        assert len(outputs)==before
        assert node._pose_source_reason=='SOURCE_EPOCH_STALE_OR_UNAVAILABLE'
        assert node._d_pending_imu_odometry_ns==epoch

        # The original GPS has the same source epoch and arrives 1 ms later.
        # It is replayed through the unchanged EKF equations and the existing
        # .6 s GPS/IMU/Ego freshness gate before the original IMU stamp emits.
        clock[0]=epoch+2_000_000;node.gps_callback(stamped(gps,epoch))
        assert len(outputs)==before+1
        assert outputs[-1]['source_ns']==epoch
        assert node._pose_source_reason==''
        assert node._d_pending_imu_odometry_ns is None
        assert node._d_last_odometry_source_ns==epoch
        assert node._d_late_gps_odometry_completions==completions+1
        node.gps_callback(stamped(gps,epoch))
        assert len(outputs)==before+1
        assert node._d_late_gps_odometry_completions==completions+1
        np.testing.assert_allclose(outputs[-1]['covariance'],
            outputs[-1]['covariance'].T,atol=1e-12)
        assert np.linalg.eigvalsh(outputs[-1]['covariance']).min()>-1e-12
    finally:node.destroy_node()


def test_future_gps_cannot_complete_an_older_pending_imu_epoch(ros,inputs):
    node,clock,outputs=replay(SourceGPSLocalizationNode,inputs)
    try:
        gps=next(m for t,_,m in reversed(inputs)if t=='/gps')
        imu=next(m for t,_,m in reversed(inputs)if t=='/Imu')
        ego=next(m for t,_,m in reversed(inputs)if t=='/ego_vehicle_status')
        epoch=node.ekf.last_output_ns+700_000_000
        completions=node._d_late_gps_odometry_completions
        clock[0]=epoch+1_000_000
        node.vehicle_velocity_callback(stamped(ego,epoch-5_000_000))
        before=len(outputs);node.imu_callback(stamped(imu,epoch))
        assert node._d_pending_imu_odometry_ns==epoch
        clock[0]=epoch+2_000_000
        node.gps_callback(stamped(gps,epoch+1))
        assert len(outputs)==before
        assert node._d_last_odometry_source_ns!=epoch
        assert node._d_late_gps_odometry_completions==completions
    finally:node.destroy_node()


def test_late_same_source_completion_matches_gps_then_imu_state(ros,inputs):
    late,late_clock,late_outputs=replay(SourceGPSLocalizationNode,inputs)
    ordered,ordered_clock,ordered_outputs=replay(SourceGPSLocalizationNode,inputs)
    try:
        gps=next(m for t,_,m in reversed(inputs)if t=='/gps')
        imu=next(m for t,_,m in reversed(inputs)if t=='/Imu')
        ego=next(m for t,_,m in reversed(inputs)if t=='/ego_vehicle_status')
        assert late.ekf.last_output_ns==ordered.ekf.last_output_ns
        epoch=late.ekf.last_output_ns+700_000_000
        late_before=len(late_outputs);ordered_before=len(ordered_outputs)
        late_clock[0]=epoch+1_000_000
        late.vehicle_velocity_callback(stamped(ego,epoch-5_000_000))
        late.imu_callback(stamped(imu,epoch))
        late_clock[0]=epoch+2_000_000;late.gps_callback(stamped(gps,epoch))
        ordered_clock[0]=epoch;ordered.gps_callback(stamped(gps,epoch))
        ordered.vehicle_velocity_callback(stamped(ego,epoch-5_000_000))
        ordered_clock[0]=epoch+1_000_000;ordered.imu_callback(stamped(imu,epoch))
        assert len(late_outputs)==late_before+1
        assert len(ordered_outputs)==ordered_before+1
        assert late_outputs[-1]['source_ns']==ordered_outputs[-1]['source_ns']==epoch
        np.testing.assert_allclose(late.ekf.get_state(),ordered.ekf.get_state(),atol=1e-12)
        np.testing.assert_allclose(late.ekf.get_covariance(),ordered.ekf.get_covariance(),atol=1e-12)
        np.testing.assert_allclose(late_outputs[-1]['position'],ordered_outputs[-1]['position'],atol=1e-12)
    finally:late.destroy_node();ordered.destroy_node()


def test_already_published_epoch_is_not_republished_by_same_source_gps(ros,inputs):
    node,clock,outputs=replay(SourceGPSLocalizationNode,inputs)
    try:
        gps=next(m for t,_,m in reversed(inputs)if t=='/gps')
        imu=next(m for t,_,m in reversed(inputs)if t=='/Imu')
        ego=next(m for t,_,m in reversed(inputs)if t=='/ego_vehicle_status')
        epoch=node.ekf.last_output_ns+100_000_000
        clock[0]=epoch;node.gps_callback(stamped(gps,epoch))
        node.vehicle_velocity_callback(stamped(ego,epoch-5_000_000))
        before=len(outputs);node.imu_callback(stamped(imu,epoch))
        assert len(outputs)==before+1 and outputs[-1]['source_ns']==epoch
        completions=node._d_late_gps_odometry_completions
        clock[0]=epoch+1_000_000;node.gps_callback(stamped(gps,epoch))
        assert len(outputs)==before+1
        assert node._d_late_gps_odometry_completions==completions
    finally:node.destroy_node()


def test_late_gps_cannot_complete_when_ego_is_stale_or_reset_pending(ros,inputs):
    gps=next(m for t,_,m in reversed(inputs)if t=='/gps')
    imu=next(m for t,_,m in reversed(inputs)if t=='/Imu')
    ego=next(m for t,_,m in reversed(inputs)if t=='/ego_vehicle_status')
    for reset_pending in (False,True):
        node,clock,outputs=replay(SourceGPSLocalizationNode,inputs)
        try:
            epoch=node.ekf.last_output_ns+700_000_000
            clock[0]=epoch+1_000_000
            if reset_pending:
                node.vehicle_velocity_callback(stamped(ego,epoch-5_000_000))
            before=len(outputs);node.imu_callback(stamped(imu,epoch))
            if reset_pending:
                assert node._d_pending_imu_odometry_ns==epoch
                node._reset_pending=True
            else:assert node._d_pending_imu_odometry_ns is None
            clock[0]=epoch+2_000_000;node.gps_callback(stamped(gps,epoch))
            assert len(outputs)==before
            assert node._d_last_odometry_source_ns!=epoch
        finally:node.destroy_node()


def test_queued_future_gps_cannot_change_an_older_published_imu_state(ros,inputs):
    node,clock,outputs=replay(SourceGPSLocalizationNode,inputs)
    try:
        last=node.ekf.last_output_ns;state=node.ekf.get_state().copy();cov=node.ekf.get_covariance().copy()
        gps=next(m for t,_,m in reversed(inputs)if t=='/gps');clock[0]=last+110_000_000
        node.gps_callback(stamped(gps,last+100_000_000))
        np.testing.assert_array_equal(node.ekf.get_state(),state)
        np.testing.assert_array_equal(node.ekf.get_covariance(),cov)
        assert node.ekf.last_output_ns==last
        assert node._d_gps_velocity_ns is None or node._d_gps_velocity_ns<=last
    finally:node.destroy_node()


def test_completed_b_and_d_source_localizers_are_mutually_exclusive():
    from launch import LaunchContext
    from launch_ros.actions import Node
    from launch.utilities import perform_substitutions
    path=Path('/workspace/ros2_ws/src/edgenode_bringup/launch/s4_d_overtake.launch.py')
    spec=importlib.util.spec_from_file_location('d_source_launch_contract',path);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    nodes=[a for a in module.generate_launch_description().entities if isinstance(a,Node)]
    for value,expected in [('false','static20_localization_node'),('true','source_gps_localization_node')]:
        context=LaunchContext();context.launch_configurations['use_source_gps_velocity']=value
        candidates=[n for n in nodes if n.condition is not None and n.condition.evaluate(context)]
        assert len(candidates)==1
        executable=candidates[0].node_executable
        assert (executable if isinstance(executable,str)else perform_substitutions(context,executable))==expected


def test_bounded_pose_support_always_selects_serialized_detector_ingress():
    from launch import LaunchContext
    from launch_ros.actions import Node
    path=Path('/workspace/ros2_ws/src/edgenode_bringup/launch/s4_d_overtake.launch.py')
    spec=importlib.util.spec_from_file_location('d_bounded_pose_launch_contract',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    nodes=[action for action in module.generate_launch_description().entities
           if isinstance(action,Node)]
    # Humble resolves the public node_name only when the action executes.
    declared=lambda node:vars(node).get('_Node__node_name')
    executable=lambda context,node:(node.node_executable
        if isinstance(node.node_executable,str)
        else context.perform_substitution(node.node_executable))
    main=next(node for node in nodes if declared(node)=='lidar_obstacle_node')
    rear=next(node for node in nodes if declared(node)=='rear_lidar_obstacle_node')
    roof=next(node for node in nodes if declared(node)=='roof_front_lidar_obstacle_node')
    cases=(
        ('false','independent','coordinated_main_perception_node','fixed_roof_perception_node','roof_front_perception_node'),
        ('true','independent','serialized_main_perception_node','serialized_roof_perception_node','serialized_roof_perception_node'),
        ('false','serialized_drain','serialized_main_perception_node','serialized_roof_perception_node','serialized_roof_perception_node'),
        ('true','serialized_drain_fast_ground','serialized_main_perception_node','throughput_roof_perception_node','throughput_roof_perception_node'),
    )
    for bounded,scheduling,expected_main,expected_rear,expected_roof in cases:
        context=LaunchContext()
        context.launch_configurations.update(
            bounded_past_pose_support=bounded,
            perception_input_scheduling=scheduling)
        assert executable(context,main)==expected_main
        assert executable(context,rear)==expected_rear
        assert executable(context,roof)==expected_roof
