"""ROS adapter isolation, no control publishers or evidence bypass."""
import json
from unittest.mock import Mock
import pytest
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String
from edgenode_perception.lane_maneuver_shadow_node import LaneManeuverShadowNode,PREFIX

@pytest.fixture
def node():
    rclpy.init();n=LaneManeuverShadowNode()
    try:yield n
    finally:n.destroy_node();rclpy.shutdown()


def test_disabled_by_default_and_output_namespace_isolated(node):
    node.status=Mock();node.tick();node.status.publish.assert_not_called()
    pubs=node.get_publisher_names_and_types_by_node(node.get_name(),'/')
    assert all(topic.startswith(PREFIX+'/') or topic in ['/rosout','/parameter_events'] for topic,types in pubs)
    assert not any('/control' in topic or '/planning' in topic or '/ctrl_cmd' in topic or '/pedestrian_test' in topic for topic,types in pubs)


def test_missing_inputs_unknown_and_geometry_cleared(node):
    node.status=Mock();node.set_parameters([Parameter('enabled',value=True)]);node.tick()
    r=json.loads(node.status.publish.call_args.args[0].data)
    assert r['state']=='UNKNOWN' and not r['selected_points']
    assert r['stop_candidate']['target_speed_mps']==0
    assert not r['approved'] and not r['actuation_enabled']


def test_synthetic_or_invalid_occupancy_cannot_unlock_live(node):
    node.receive('occupancy',String(data=json.dumps(dict(provenance='SYNTHETIC',verified=True))))
    assert 'occupancy' not in node.data
    node.receive('fusion',String(data='{"stamp_s":NaN}'))
    assert 'fusion' not in node.data
    node.receive('lane',String(data='{}'));assert 'lane' in node.data
    node.receive('lane',String(data='broken'));assert 'lane' not in node.data
    assert not node.set_parameters([Parameter('evidence_path',value='/tmp/bypass.json')])[0].successful


def test_disable_after_output_emits_unknown_and_expiring_markers(node):
    node.status=Mock();node.markers=Mock();node.last_result=dict(state='LANE_CHANGE_OUT')
    node.tick();r=json.loads(node.status.publish.call_args.args[0].data)
    assert r['state']=='UNKNOWN' and r['rejection_reasons']==['NODE_DISABLED']
    assert not r['selected_points']
    markers=node.markers.publish.call_args.args[0].markers
    assert markers and all(m.lifetime.nanosec==500000000 for m in markers)
