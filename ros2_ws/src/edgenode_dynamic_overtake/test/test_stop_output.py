"""D safety publication must brake before diagnostics and discard staged paths."""
from pathlib import Path as FilePath
from types import SimpleNamespace
import importlib.util
import pytest
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32
from edgenode_dynamic_overtake.stop_output import StopBeforeEmptyPathPublisher
from edgenode_dynamic_overtake.queued_source import NormalOutputs


def path(count):
    message=Path();message.header.frame_id='map';message.header.stamp.sec=123
    for i in range(count):
        p=PoseStamped();p.pose.position.x=float(i)*5.;p.pose.orientation.w=1.
        message.poses.append(p)
    return message


@pytest.mark.parametrize('count',[0,1])
def test_stop_bypasses_later_diagnostics_without_changing_the_original_path(count):
    events=[];message=path(count)
    publisher=StopBeforeEmptyPathPublisher(
        SimpleNamespace(publish=lambda p:events.append(('path',p))),
        SimpleNamespace(publish=lambda s:events.append(('speed',s.data))))
    publisher.publish(message)
    events.append(('later_diagnostics',20_610_235))
    assert events==[('speed',0.),('path',message),('later_diagnostics',20_610_235)]
    assert message.header.stamp.sec==123 and len(message.poses)==count


def test_valid_motion_reference_does_not_publish_or_change_a_speed():
    events=[];message=path(3)
    publisher=StopBeforeEmptyPathPublisher(
        SimpleNamespace(publish=lambda p:events.append(p)),
        SimpleNamespace(publish=lambda s:pytest.fail('Valid path must keep original speed contract')))
    publisher.publish(message)
    assert events==[message] and events[0]is message


def test_stop_discards_a_cancelled_normal_path_before_the_direct_zero():
    events=[];owner=SimpleNamespace(_d_normal_transaction=True)
    raw_path=SimpleNamespace(publish=lambda p:events.append(('path',p)))
    raw_speed=SimpleNamespace(publish=lambda s:events.append(('speed',s.data)))
    outputs=NormalOutputs(StopBeforeEmptyPathPublisher(raw_path,raw_speed),raw_speed,owner)
    pending=path(3);stop=path(0)
    outputs.path.publish(pending)
    outputs.path.publish(stop)
    assert events==[('speed',0.),('path',stop)] and outputs.pending is None
    assert not owner.__dict__.get('_d_transaction_path_published',False)


def test_failed_target_writer_still_delivers_original_control_stop():
    seen=[];stop=path(0)
    def unavailable(message):raise RuntimeError('target endpoint unavailable')
    publisher=StopBeforeEmptyPathPublisher(SimpleNamespace(publish=seen.append),
                                           SimpleNamespace(publish=unavailable))
    with pytest.raises(RuntimeError,match='target endpoint'):
        publisher.publish(stop)
    assert seen==[stop]


def test_real_preserved_control_brakes_before_and_after_receiving_empty_path():
    source=FilePath(__file__).parents[2]/'edgenode_control/test/test_control_node.py'
    spec=importlib.util.spec_from_file_location('_original_control_fixture',source)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    fixture=module.ControlNodeTest();fixture.setUp()
    try:
        fixture.set_path([(0.,0.,0.),(10.,0.,0.),(20.,0.,0.)])
        fixture.node.target_speed_cb(Float32(data=18.))
        fixture.node.current_speed_kmh=18.
        commands=[]
        def zero(message):
            fixture.node.target_speed_cb(message)
            cmd=fixture.command()
            commands.append(('before_empty',cmd.accel,cmd.brake))
        def empty(message):
            fixture.node.local_path_cb(message)
            cmd=fixture.command()
            commands.append(('after_empty',cmd.accel,cmd.brake))
        StopBeforeEmptyPathPublisher(SimpleNamespace(publish=empty),
                                     SimpleNamespace(publish=zero)).publish(path(0))
        assert commands==[('before_empty',0.,.65),('after_empty',0.,.8)]
    finally:fixture.doCleanups()
