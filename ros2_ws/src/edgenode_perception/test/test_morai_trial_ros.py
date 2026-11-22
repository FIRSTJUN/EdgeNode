import json
from unittest.mock import Mock
import pytest
import rclpy
from rclpy.parameter import Parameter
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String, Bool
from edgenode_perception.morai_trial_node import MoraiTrialNode


@pytest.fixture
def trial():
    rclpy.init()
    node=MoraiTrialNode()
    node.status=Mock()
    node.speed=Mock()
    node.output_path=Mock()
    node.previews={s:Mock() for s in ('left','right')}
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_default_disabled_has_no_output(trial):
    trial.tick()
    trial.status.publish.assert_not_called()
    trial.speed.publish.assert_not_called()


def test_missing_input_reports_hold_and_clears_previews(trial):
    trial.set_parameters([Parameter('enabled',value=True)])
    trial.tick()
    r=json.loads(trial.status.publish.call_args.args[0].data)
    assert r['target_speed_kmh']==0 and not r['actuation_enabled']
    for pub in trial.previews.values():
        assert not pub.publish.call_args.args[0].poses


def test_stationary_live_callback_and_old_source_stamp(trial):
    trial.set_parameters([Parameter('enabled',value=True)])
    stamp=trial.get_clock().now().to_msg()
    path=Path();path.header.frame_id='map';path.header.stamp=stamp
    for x in range(41):
        p=PoseStamped();p.pose.position.x=float(x);path.poses.append(p)
    odom=Odometry();odom.header=path.header;odom.pose.pose.orientation.w=1.
    diag=dict(stamp_s=stamp.sec+stamp.nanosec*1e-9,pedestrian_risk_evaluation_status='UNKNOWN')
    for key,msg in [('path',path),('odom',odom),('diagnostic',String(data=json.dumps(diag)))]:
        trial.receive(key,msg)
    trial.tick()
    r=json.loads(trial.status.publish.call_args.args[0].data)
    assert r['ego_stopped_valid'] and r['selection_status']=='REFERENCE_ONLY_SHADOW'
    assert r['selected_points'] and not r['approved']
    assert not r['candidates']
    odom.header.stamp.sec=1
    trial.tick()
    r=json.loads(trial.status.publish.call_args.args[0].data)
    assert not r['ego_stopped_valid']
    assert not r['candidates']


def test_stage_change_at_runtime_is_not_allowed(trial):
    # Stage cannot bypass startup validation using ros2 param set.
    assert not trial.set_parameters([Parameter('stage',value=2)])[0].successful


def test_emergency_is_latched(trial):
    trial.estop(Bool(data=False))
    assert trial.emergency


def test_no_operational_publishers(trial):
    pubs=trial.get_publisher_names_and_types_by_node(trial.get_name(),'/')
    assert all(topic.startswith('/pedestrian_test/') or topic in ('/rosout','/parameter_events') for topic,_ in pubs)


def test_stage_two_existing_control_emits_stop_only_on_isolated_topic(tmp_path):
    import hashlib
    import time
    from rclpy.executors import SingleThreadedExecutor
    from morai_ros2_msgs.msg import CtrlCmd
    from edgenode_control.control_node import ControlNode
    log=tmp_path/'synthetic.jsonl'
    log.write_text('\n'.join(json.dumps(dict(stage=1,actuation_enabled=False,target_speed_kmh=0,state='STOP_HOLD',ego_stopped_valid=True)) for _ in range(10)))
    record=tmp_path/'synthetic-review.json'
    record.write_text(json.dumps(dict(schema=1,stage=1,reviewed=True,reviewer='synthetic regression only',scope='ISOLATED_MORAI_STOP_SINK',log_path=log.name,sha256=hashlib.sha256(log.read_bytes()).hexdigest())))
    rclpy.init(args=['--ros-args','-p','enabled:=true','-p','stage:=2','-p','stage_one_record:='+str(record),
                     '-r','/planning/target_speed:=/pedestrian_test/target_speed',
                     '-r','/planning/local_path:=/pedestrian_test/local_path',
                     '-r','/ctrl_cmd:=/pedestrian_test/ctrl_cmd'])
    trial=MoraiTrialNode();control=ControlNode();observer=rclpy.create_node('trial_stop_observer')
    commands=[]
    observer.create_subscription(CtrlCmd,'/pedestrian_test/ctrl_cmd',commands.append,10)
    executor=SingleThreadedExecutor()
    for node in (trial,control,observer):executor.add_node(node)
    try:
        end=time.monotonic()+1.
        while time.monotonic()<end:executor.spin_once(timeout_sec=.02)
        assert commands
        assert all(m.accel==0. and m.brake==.8 and m.front_steer==0. and m.rear_steer==0. for m in commands)
        assert observer.count_publishers('/ctrl_cmd')==0
    finally:
        executor.shutdown()
        for node in (trial,control,observer):node.destroy_node()
        rclpy.shutdown()


def test_apf_selection_publishes_only_visualization_never_control_input(trial):
    from test_apf_shadow import actor
    trial.set_parameters([Parameter('enabled',value=True)])
    trial.reference_pub=Mock();trial.selected_pub=Mock()
    stamp=trial.get_clock().now().to_msg()
    path=Path();path.header.frame_id='map';path.header.stamp=stamp
    for x in range(41):
        p=PoseStamped();p.pose.position.x=float(x);path.poses.append(p)
    odom=Odometry();odom.header=path.header;odom.pose.pose.orientation.w=1.
    diag=dict(stamp_s=stamp.sec+stamp.nanosec*1e-9,tracks=[actor()])
    for k,m in [('path',path),('odom',odom),('diagnostic',String(data=json.dumps(diag)))]:trial.receive(k,m)
    trial.tick()
    r=json.loads(trial.status.publish.call_args.args[0].data)
    assert r['selected_side']=='right' and not r['actuation_enabled']
    assert trial.selected_pub.publish.call_args.args[0].poses
    trial.speed.publish.assert_not_called()
    trial.output_path.publish.assert_not_called()
