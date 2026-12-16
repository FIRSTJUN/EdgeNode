import json
from pathlib import Path
from types import SimpleNamespace

from edgenode_behavior_manager.node import BehaviorManagerNode
from edgenode_behavior_manager.pedestrian_speed_limit import PedestrianSpeedLimit
from edgenode_behavior_manager.traffic_light_speed_limit import TrafficLightSpeedLimit
from edgenode_behavior_msgs.msg import BehaviorPlan
from edgenode_planning.school_zone_limit import SchoolZoneLimit
from edgenode_planning.speed_sign_limit import SpeedSignLimit


class Publisher:
    def __init__(self):
        self.message = None

    def publish(self, message):
        self.message = message


def observed(limit, payload, now):
    assert limit.observe(json.dumps(payload), now)
    return limit


def test_selected_dynamic_plan_receives_every_cap_and_zero_wins():
    now = 70_000_000_000
    construction = observed(SpeedSignLimit('construction'), {
        'schema': 1, 'source': 'construction', 'published_stamp_ns': now,
        'active': True, 'cap_kmh': 30., 'state': 'INSIDE'}, now)
    school = SchoolZoneLimit(30.)
    school.observe('SCHOOL_ZONE_RED_CONFIRMED', now)
    pedestrian = observed(PedestrianSpeedLimit(), {
        'schema': 1, 'source': 'pedestrian', 'published_stamp_ns': now,
        'active': True, 'cap_kmh': 15., 'state': 'DECELERATING'}, now)
    traffic = observed(TrafficLightSpeedLimit(), {
        'schema': 1, 'source': 'traffic_light', 'published_stamp_ns': now,
        'active': True, 'cap_kmh': 12., 'state': 'CLEAR'}, now)
    publisher = Publisher()
    node = SimpleNamespace(
        speed_sign_limit=construction, school_zone_limit=school,
        pedestrian_speed_limit=pedestrian,
        traffic_light_speed_limit=traffic, plan_pub=publisher,
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=now)))
    plan = BehaviorPlan()
    plan.module_id = 'phase_d_dynamic'
    plan.target_speed_kmh = 40.
    BehaviorManagerNode._publish_plan(node, plan)
    assert plan.target_speed_kmh == 40.
    assert publisher.message.module_id == 'phase_d_dynamic'
    assert publisher.message.target_speed_kmh == 12.
    traffic.active_cap_kmh = 0.
    BehaviorManagerNode._publish_plan(node, plan)
    assert publisher.message.target_speed_kmh == 0.


def test_all_new_modules_are_opt_in_and_control_publisher_stays_single():
    root = Path('/workspace/ros2_ws/src')
    abc = (root / 'edgenode_dynamic_tracking/launch/'
           's4_modular_abc.launch.py').read_text()
    ab = (root / 'edgenode_behavior_manager/launch/'
          's4_modular_ab.launch.py').read_text()
    for flag in ('enable_overtaking', 'enable_traffic_light'):
        assert f"DeclareLaunchArgument('{flag}', default_value='false')" in abc
    assert "enable_traffic_light_visualization', default_value='false'" in abc
    assert abc.count("executable='shared_camera_perception'") == 1
    assert "executable='traffic_light_detector'" not in abc
    assert ab.count("executable='control_node'") == 1
