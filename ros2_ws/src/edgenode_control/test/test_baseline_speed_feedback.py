"""No MORAI connection; run on an isolated DDS domain."""
import json
from unittest.mock import Mock

import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float32
from morai_ros2_msgs.msg import EgoVehicleStatus
from edgenode_control.main_baseline.control_node import ControlNode, PID


@pytest.fixture
def control():
    rclpy.init(args=[])
    node=ControlNode();clock={'ns':100_000_000_000}
    node.get_clock=Mock();node.get_clock.return_value.now.side_effect=lambda: Time(nanoseconds=clock['ns'])
    node.ctrl_pub=Mock();node.speed_diagnostics_pub=Mock()
    def feed(target=20., speed=25., ego=True, gps=False):
        node.last_control_ns=clock['ns']-100_000_000
        node.target_speed_cb(Float32(data=target))
        path=Path()
        for x in (0.,10.,20.):
            p=PoseStamped();p.pose.position.x=x;path.poses.append(p)
        node.local_path_cb(path)
        odom=Odometry();odom.header.stamp=Time(nanoseconds=clock['ns']).to_msg();odom.pose.pose.orientation.w=1.
        node.localization_cb(odom)
        if ego:
            msg=EgoVehicleStatus();msg.header.stamp=odom.header.stamp;msg.velocity.x=speed/3.6;node.status_cb(msg)
        if gps:
            node.gps_odometry_cb(odom);node.gps_speed_cb(Float32(data=speed/3.6))
    yield node,clock,feed
    node.destroy_node();rclpy.shutdown()


def output(node):
    node.control_loop()
    cmd=node.ctrl_pub.publish.call_args.args[0]
    assert not(cmd.accel>0 and cmd.brake>0)
    return cmd


def test_gps_fallback_uses_mps_and_brakes_overspeed(control):
    n,c,feed=control;feed(20.,36.,ego=False,gps=True)
    cmd=output(n)
    assert n.current_speed_kmh==pytest.approx(36.) and n.active_speed_source=='gps'
    assert cmd.accel==0 and cmd.brake>0
    assert json.loads(n.speed_diagnostics_pub.publish.call_args.args[0].data)['reason']=='OVERSPEED_BRAKING'


def test_fresh_ego_preferred_and_source_change_resets_integral(control):
    n,c,feed=control;feed(20.,10.,gps=True);output(n)
    assert n.active_speed_source=='ego'
    n.speed_pid.integral=12.;c['ns']+=700_000_000
    feed(5.,10.,ego=False,gps=True)
    cmd=output(n)
    assert n.active_speed_source=='gps' and cmd.accel==0 and cmd.brake>0
    assert n.speed_pid.integral<=0.


@pytest.mark.parametrize('target,speed',[(0.,20.),(10.,20.),(19.5,20.)])
def test_zero_target_and_overspeed_brake(control,target,speed):
    n,c,feed=control;feed(target,speed);cmd=output(n)
    assert cmd.accel==0 and cmd.brake>0


def test_accelerates_below_target_and_target_drop_releases_windup(control):
    n,c,feed=control;feed(50.,20.);assert output(n).accel>0
    n.speed_pid.integral=12.;n.speed_pid.prev_error=30.
    feed(19.5,20.);cmd=output(n)
    assert cmd.accel==0 and cmd.brake>0 and n.speed_pid.integral<=0.


def test_derivative_recovery_cannot_throttle_overspeed(control):
    n,c,feed=control;feed(19.5,20.);output(n)
    n.speed_pid.integral=12.;n.speed_pid.prev_error=-10.
    cmd=output(n)
    assert cmd.accel==0 and cmd.brake>0


def test_old_pid_windup_failure_is_numerically_reproducible():
    # Original formula with integral_limit=12 commands throttle at -0.5km/h error.
    old_output=.14*(-.5)+.015*(12.-.5*.1)
    assert old_output>0.10
    pid=PID(.14,.015,.02,12.)
    for _ in range(1000):pid.update(40.,.1)
    assert pid.integral==0.  # saturation cannot accumulate windup


@pytest.mark.parametrize('failure',['no_speed','stale','old_gps_stamp','old_ego_stamp','bad_gps','missing_imu_odometry'])
def test_missing_invalid_or_delayed_feedback_stops(control,failure):
    n,c,feed=control
    feed(20.,25.,ego=False,gps=failure not in ('no_speed','old_ego_stamp'))
    if failure=='stale':c['ns']+=700_000_000
    elif failure=='old_gps_stamp':n.gps_odometry_stamp_ns=c['ns']-700_000_000
    elif failure=='old_ego_stamp':
        msg=EgoVehicleStatus();msg.header.stamp=Time(seconds=99).to_msg();n.status_cb(msg)
    elif failure=='bad_gps':n.gps_speed_cb(Float32(data=float('nan')))
    elif failure=='missing_imu_odometry':n.localization_stamp_ns=c['ns']-700_000_000
    cmd=output(n)
    assert cmd.accel==0 and cmd.brake==.8


def test_gps_source_requires_fresh_source_stamp_when_present(control):
    n,c,feed=control;n.set_parameters([Parameter('speed_source',value='gps')])
    feed(10.,20.,gps=True);n.gps_odometry_stamp_ns=c['ns']+1_000_000
    assert output(n).brake==.8


def test_tracking_error_adds_braking_after_confirmation_without_changing_path(control):
    n,c,feed=control
    original_points=None
    for i in range(5):
        c['ns']=100_000_000_000+i*100_000_000
        feed(50.,40.)
        n.latest_pose=(0.,.7,0.)
        original_points=[list(p) for p in n.local_path_points]
        cmd=output(n)
    assert n.target_speed_kmh==50.  # upstream target is not overwritten
    assert n.control_target_speed_kmh<40. and cmd.accel==0. and cmd.brake>0.
    assert n.local_path_points==original_points
    diag=json.loads(n.speed_diagnostics_pub.publish.call_args.args[0].data)
    assert diag['tracking_guard']['reason']=='TRACKING_RISK_LIMIT'
    assert diag['tracking_guard']['cte_m']==pytest.approx(.7)
    assert diag['requested_controller_target_speed_kmh']==50.
    assert diag['controller_target_speed_kmh']<40.
    feed(0.,40.);assert output(n).accel==0. and output(n).brake>0.


def test_default_critical_heading_stops_instead_of_forcing_saturated_turn(control):
    n,c,feed=control;feed(50.,20.)
    path=Path()
    for x,y in [(0.,0.),(.2,1.)]:
        p=PoseStamped();p.pose.position.x=x;p.pose.position.y=y;path.poses.append(p)
    n.local_path_cb(path)
    cmd=output(n)
    assert cmd.accel==0. and cmd.brake>0.
    assert n.last_tracking_diagnostics['reason']=='TRACKING_CRITICAL_STOP'
    assert n.last_tracking_diagnostics['steering_utilization']>=1.
