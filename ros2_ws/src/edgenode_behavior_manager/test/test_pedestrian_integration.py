import json
from pathlib import Path
import re
from types import SimpleNamespace

from edgenode_behavior_manager.node import BehaviorManagerNode
from edgenode_behavior_manager.pedestrian_speed_limit import PedestrianSpeedLimit
from edgenode_behavior_msgs.msg import BehaviorPlan
from geometry_msgs.msg import PoseStamped
from edgenode_planning.school_zone_limit import SchoolZoneLimit
from edgenode_planning.speed_sign_limit import SpeedSignLimit
from edgenode_recognition.person_path_risk import PersonPathRiskTracker
from edgenode_recognition.person_safety_manager import PersonSafetyManager
from edgenode_recognition.person_stop_decision import evaluate_stop
from edgenode_recognition.person_stopping_distance import calculate_stopping_distance


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def pedestrian_gate(now, active, cap, state):
    gate = PedestrianSpeedLimit()
    assert gate.observe(json.dumps({
        'schema': 1, 'source': 'pedestrian',
        'published_stamp_ns': now, 'active': active,
        'cap_kmh': cap, 'state': state,
    }), now)
    return gate


def construction_gate(now, cap=30.0):
    gate = SpeedSignLimit('construction')
    assert gate.observe(json.dumps({
        'schema': 1, 'source': 'construction',
        'published_stamp_ns': now, 'active': True,
        'cap_kmh': cap, 'state': 'INSIDE',
    }), now)
    return gate


def publish(speed, pedestrian=None, construction=None, school=None,
            now=2_000_000_000):
    node = SimpleNamespace(
        pedestrian_speed_limit=pedestrian,
        speed_sign_limit=construction,
        school_zone_limit=school,
        plan_pub=Publisher(),
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=now)),
    )
    message = BehaviorPlan()
    message.module_id = 'phase_b_static'
    message.target_speed_kmh = float(speed)
    BehaviorManagerNode._publish_plan(node, message)
    return message, node.plan_pub.messages[0]


def risk_observation(distance, speed, collision=True):
    stop = calculate_stopping_distance(max(speed, 3.0))
    decision = evaluate_stop({
        'analysis_status': 'CALCULATED',
        'test_stopping_distance_m': stop['stopping_distance_m'],
        'risk_zone': 'IN_PATH',
        'filtered_distance_m': distance,
        'decision_candidate_m': distance,
    })
    return {
        'valid': True, 'collision_risk': collision,
        'clear_candidate': not collision, 'uncertain': False,
        'evaluation_distance_m': distance,
        'vehicle_speed_kmh': speed,
        'stop_threshold_m': decision['stop_threshold_m'],
        'decision': decision['decision'], 'reason': decision['reason'],
    }


def clear_observation():
    return {
        'valid': True, 'collision_risk': False,
        'clear_candidate': True, 'uncertain': False,
        'reason': 'NO_PERSON_OBSERVED',
    }


def test_crossing_decelerates_holds_clears_and_reenters():
    manager = PersonSafetyManager()
    start = 10_000_000_000
    approach = manager.update(
        risk_observation(40.0, 40.0), start, start, True)
    assert approach['state'] in ('APPROACH', 'DECELERATING')
    assert 0 < approach['cap_kmh'] < 40.0

    hold = manager.update(
        risk_observation(15.0, 35.0), start+200_000_000,
        start+200_000_000, True)
    assert hold['state'] == 'HOLD' and hold['cap_kmh'] == 0.0

    # One-frame misses and fewer than one second/five unique frames cannot go.
    for index in range(1, 5):
        state = manager.update(clear_observation(),
            start+200_000_000+index*200_000_000,
            start+200_000_000+index*200_000_000, True)
        assert state['state'] == 'CLEAR_CONFIRMING'
        assert state['cap_kmh'] == 0.0
    for index in (5, 6):
        stamp = start+200_000_000+index*200_000_000
        state = manager.update(clear_observation(), stamp, stamp, True)
    assert state['state'] == 'CLEAR' and state['cap_kmh'] is None

    reentry_stamp = start + 1_800_000_000
    reentry = manager.update(
        risk_observation(8.0, 20.0), reentry_stamp, reentry_stamp, True)
    assert reentry['state'] == 'HOLD' and reentry['cap_kmh'] == 0.0


def test_invalid_stale_and_underlying_stop_never_clear_person_hold():
    manager = PersonSafetyManager()
    start = 20_000_000_000
    manager.update(risk_observation(8.0, 20.0), start, start, True)
    for index in range(1, 8):
        stamp = start + index*200_000_000
        state = manager.update(clear_observation(), stamp, stamp, False)
    assert state['state'] == 'HOLD'
    assert state['reason'] == 'UNDERLYING_PATH_UNSAFE'
    assert manager.watchdog(stamp+600_000_000)['state'] == 'HOLD'


def test_empty_camera_does_not_duplicate_d_stop_or_release_person_hold():
    manager = PersonSafetyManager()
    for i in range(6):
        stamp = 1_000_000_000 + 200_000_000*i
        manager.update(clear_observation(), stamp, stamp, True)
    assert manager.state == 'CLEAR'
    empty = dict(clear_observation(), person_count=0, traffic_stop=True)
    stamp += 200_000_000
    assert not manager.update(empty, stamp, stamp, False)['active']
    stamp += 200_000_000
    manager.update(risk_observation(8., 20.), stamp, stamp, True)
    stamp += 200_000_000
    assert manager.update(empty, stamp, stamp, False)['cap_kmh'] == 0.


def test_unsupported_foot_projection_needs_same_frame_check():
    from edgenode_recognition.person_postprocess import needs_ground_check
    box = (611., 359.75, 619., 389.75)
    assert needs_ground_check(box, .48046875, 1280, 960)
    assert not needs_ground_check((611., 372., 619., 402.), .48, 1280, 960)
    assert not needs_ground_check(box, .91, 1280, 960)
    assert not needs_ground_check((610., 310., 645., 400.), .4, 1280, 960)


def test_path_projection_uses_direction_not_screen_presence_only():
    tracker = PersonPathRiskTracker()
    path = [(0.0, 0.0), (100.0, 0.0)]
    pose = (0.0, 0.0, 0.0)
    first = tracker.evaluate([
        {'distance_m': 30.0, 'image_lateral_m': -3.2,
         'confidence': .9, 'box_xyxy': [1, 1, 2, 2]}],
        path, pose, 40.0, 1_000_000_000)
    assert not first['collision_risk']
    second = tracker.evaluate([
        {'distance_m': 29.0, 'image_lateral_m': -2.0,
         'confidence': .9, 'box_xyxy': [1, 1, 2, 2]}],
        path, pose, 40.0, 1_200_000_000)
    assert second['direction'] == 'TOWARD_PATH'
    assert second['collision_risk']


def test_all_speed_caps_are_monotonic_and_existing_zero_wins():
    now = 30_000_000_000
    school = SchoolZoneLimit(30.0)
    school.observe('SCHOOL_ZONE_RED_CONFIRMED', now)
    pedestrian = pedestrian_gate(now, True, 15.0, 'DECELERATING')
    original, output = publish(
        60.0, pedestrian, construction_gate(now), school, now)
    assert original.target_speed_kmh == 60.0
    assert output.target_speed_kmh == 15.0
    assert output.module_id == 'phase_b_static'
    assert publish(10.0, pedestrian, construction_gate(now), school, now)[1].target_speed_kmh == 10.0
    assert publish(0.0, pedestrian, construction_gate(now), school, now)[1].target_speed_kmh == 0.0
    assert publish(40.0, None, None, None, now)[1].target_speed_kmh == 40.0
    stale = PedestrianSpeedLimit()
    assert publish(40.0, stale, None, None, now)[1].target_speed_kmh == 0.0


def test_launch_default_off_and_one_shared_camera_process():
    source = Path(__file__).resolve().parents[2]
    launch = (source / 'edgenode_dynamic_tracking' / 'launch'
              / 's4_modular_abc.launch.py').read_text()
    ab_launch = (source / 'edgenode_behavior_manager' / 'launch'
                 / 's4_modular_ab.launch.py').read_text()
    shared = (source / 'edgenode_recognition' / 'edgenode_recognition'
              / 'shared_camera_perception.py').read_text()
    compile(launch, 's4_modular_abc.launch.py', 'exec')
    compile(ab_launch, 's4_modular_ab.launch.py', 'exec')
    assert launch.count("executable='shared_camera_perception'") == 1
    assert "executable='person_detector_node'" not in launch
    for flag in ('enable_pedestrian', 'enable_pedestrian_visualization'):
        assert re.search(
            rf"DeclareLaunchArgument\(\s*'{flag}',\s*default_value='false'\)",
            launch)
    assert "('enable_person_model', False)" in shared
    assert shared.count("'actual_model_period_ms': actual_period_ms") == 4
    assert shared.index('self.publish_road(frame, message, stamp_ns)') < shared.index(
        'selected = self._scheduled_model(started)')


def test_pedestrian_release_can_follow_raw_dynamic_plan():
    from edgenode_recognition.person_safety_node import PersonSafetyNode

    plan = BehaviorPlan()
    plan.module_id = 'phase_d_dynamic'
    plan.active = True
    plan.valid = True
    plan.target_speed_kmh = 25.0
    first = PoseStamped()
    second = PoseStamped()
    first.pose.position.x = 0.0
    first.pose.position.y = 0.0
    second.pose.position.x = 10.0
    second.pose.position.y = 0.0
    plan.path.poses = [first, second]
    now = 50_000_000_000
    harness = SimpleNamespace(
        selected='phase_d_dynamic',
        plans={'phase_d_dynamic': (plan, now)},
        get_parameter=lambda name: SimpleNamespace(value=0.5),
    )
    path, safe = PersonSafetyNode.active_plan(harness, now)
    assert path == [(0.0, 0.0), (10.0, 0.0)]
    assert safe
