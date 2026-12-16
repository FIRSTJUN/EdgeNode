import json
from pathlib import Path
from types import SimpleNamespace

from edgenode_behavior_manager.crosswalk_lidar_speed_limit import (
    CrosswalkLidarSpeedLimit)
from edgenode_behavior_manager.node import BehaviorManagerNode
from edgenode_behavior_msgs.msg import BehaviorPlan


class Publisher:
    def __init__(self):
        self.message = None

    def publish(self, message):
        self.message = message


def payload(stamp, active, cap, state):
    return json.dumps({
        'schema': 1, 'source': 'crosswalk_lidar',
        'published_stamp_ns': stamp, 'active': active,
        'cap_kmh': cap, 'state': state, 'reason': 'test'})


def test_crosswalk_cap_is_minimum_and_release_does_not_need_positive_plan():
    now = 5_000_000_000
    limit = CrosswalkLidarSpeedLimit()
    assert limit.limit(40., now) == 0.
    assert limit.observe(payload(now, True, 12., 'DECELERATING'), now)
    publisher = Publisher()
    node = SimpleNamespace(
        speed_sign_limit=None, school_zone_limit=None,
        pedestrian_speed_limit=None, traffic_light_speed_limit=None,
        crosswalk_lidar_speed_limit=limit, plan_pub=publisher,
        diagnostics_pub=None,
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=now)))
    plan = BehaviorPlan()
    plan.target_speed_kmh = 40.
    BehaviorManagerNode._publish_plan(node, plan)
    assert plan.target_speed_kmh == 40.
    assert publisher.message.target_speed_kmh == 12.

    # CLEAR is based on the gate's LiDAR/path evidence, not on the already
    # capped selected plan becoming positive; this breaks the stop-cycle.
    assert limit.observe(payload(now + 1, False, None, 'CLEAR'), now + 1)
    BehaviorManagerNode._publish_plan(node, plan)
    assert publisher.message is plan
    assert publisher.message.target_speed_kmh == 40.

    # Releasing the crosswalk ceiling never releases another module's stop.
    other_stop = BehaviorPlan()
    other_stop.target_speed_kmh = 0.
    BehaviorManagerNode._publish_plan(node, other_stop)
    assert publisher.message is other_stop
    assert publisher.message.target_speed_kmh == 0.


def test_crosswalk_module_is_launch_opt_in_and_has_no_camera_input():
    root = Path('/workspace/ros2_ws/src')
    abc = (root / 'edgenode_dynamic_tracking/launch/'
           's4_modular_abc.launch.py').read_text()
    ab = (root / 'edgenode_behavior_manager/launch/'
          's4_modular_ab.launch.py').read_text()
    source = (root / 'edgenode_planning/edgenode_planning/'
              'crosswalk_lidar_node.py').read_text()
    assert "DeclareLaunchArgument('enable_crosswalk_lidar', default_value='false')" in abc
    assert "DeclareLaunchArgument('enable_crosswalk_lidar', default_value='false')" in ab
    assert "'/perception/lidar_frame'" in source
    assert 'CompressedImage' not in source
    assert 'PointCloud2' not in source
