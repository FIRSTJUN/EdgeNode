"""Gate tests use an in-memory command sink; never publish /ctrl_cmd."""
import copy,time
from types import SimpleNamespace
import pytest,rclpy
from rclpy.parameter import Parameter
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool,Float32
from std_srvs.srv import Trigger
from morai_ros2_msgs.msg import CtrlCmd
from edgenode_perception.apf_drive_command_gate_node import CommandGate


@pytest.fixture
def gate():
    rclpy.init();g=CommandGate()
    yield g
    g.output=None;g.destroy_node();rclpy.try_shutdown()


def test_default_has_no_real_publisher_and_claim_denied(gate,monkeypatch):
    before=[p for p in gate.publishers if p.topic_name=='/ctrl_cmd'];assert not before
    monkeypatch.setattr(gate,'count_publishers',lambda topic:2)
    r=gate.claim(Trigger.Request(),Trigger.Response())
    assert not r.success and 'EXISTING_CTRL_CMD_PUBLISHER' in r.message and 'ACTUATION_DISABLED' in r.message
    assert gate.output is None


class Sink:
    def __init__(self):self.commands=[]
    def publish(self,msg):self.commands.append(copy.deepcopy(msg))


def active(g,monkeypatch):
    now=g.get_clock().now().nanoseconds*1e-9;wall=time.monotonic();g.output=Sink();g.last_ros=now
    monkeypatch.setattr(g,'count_publishers',lambda topic:1)
    monkeypatch.setattr(g,'get_publishers_info_by_topic',lambda topic:[SimpleNamespace(node_name=g.get_name(),node_namespace=g.get_namespace())])
    monkeypatch.setattr(g,'source',lambda topic,name:True);monkeypatch.setattr(g,'simulator_errors',lambda now:[])
    cmd=CtrlCmd();cmd.header.stamp=g.get_clock().now().to_msg();cmd.longl_cmd_type=1;cmd.accel=.2
    path=Path();path.header.stamp=cmd.header.stamp;path.header.frame_id='map';path.poses=[PoseStamped() for _ in range(5)]
    g.data=dict(controller=cmd,path=path,speed=Float32(data=2.),decision=dict(mode='MORAI_DRIVE_TEST',source_provenance='REAL_KCITY_LIVE',approved=True,armed=True,stamp_s=now,input_expiry_s=now+.5,speed_kmh=2.))
    g.received={k:wall for k in g.data};return g.output


def test_stale_decision_latches_stop_and_cannot_recover(gate,monkeypatch):
    sink=active(gate,monkeypatch);gate.tick();assert sink.commands[-1].accel==.2
    decision=copy.deepcopy(gate.data['decision']);gate.data['decision']['stamp_s']-=1;gate.tick()
    assert gate.stop_latched and sink.commands[-1].brake==.8 and sink.commands[-1].accel==0
    gate.data['decision']=decision;gate.tick();assert sink.commands[-1].brake==.8


def test_emergency_false_does_not_clear(gate,monkeypatch):
    sink=active(gate,monkeypatch);gate.estop(Bool(data=True));gate.estop(Bool(data=False));gate.tick()
    assert gate.stop_latched and sink.commands[-1].brake==.8


def test_missing_path_and_bad_command_stop(gate,monkeypatch):
    sink=active(gate,monkeypatch);gate.data['controller'].front_steer=.8;gate.tick()
    assert gate.stop_latched and sink.commands[-1].brake==.8


def test_competitor_destroys_own_output_without_competing(gate,monkeypatch):
    sink=active(gate,monkeypatch);monkeypatch.setattr(gate,'get_publishers_info_by_topic',lambda topic:[SimpleNamespace(node_name='other',node_namespace='/')]);monkeypatch.setattr(gate,'destroy_publisher',lambda pub:True);gate.tick()
    assert gate.output is None and gate.stop_latched and not sink.commands


def test_drive_adapter_constructs_with_locked_disabled_defaults():
    from edgenode_perception.apf_drive_test_node import APFDriveTestNode
    rclpy.init();node=APFDriveTestNode()
    try:
        assert node.get_parameter('actuation_enabled').value is False
        assert node.get_parameter('simulator').value=='DISABLED'
        result=node.set_parameters([Parameter('actuation_enabled',value=True)])[0]
        assert not result.successful
        node.tick();assert node.last_drive['armed'] is False
    finally:node.destroy_node();rclpy.try_shutdown()
