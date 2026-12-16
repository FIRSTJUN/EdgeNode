import hashlib
import json
from pathlib import Path
import re
from types import SimpleNamespace

import numpy as np
import yaml

from edgenode_behavior_manager.node import BehaviorManagerNode
from edgenode_behavior_msgs.msg import BehaviorPlan
from edgenode_planning.school_zone_exit import SchoolZoneExit
from edgenode_planning.school_zone_limit import SchoolZoneLimit
from edgenode_planning.speed_sign_limit import SpeedSignLimit
from edgenode_recognition.school_zone_manager import SchoolZoneState
from edgenode_recognition.school_zone_road_node import SchoolZoneRoadDetector
from edgenode_recognition.school_zone_yolo_node import SchoolZoneYoloDetector


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def construction_gate(now_ns, active):
    gate = SpeedSignLimit('construction')
    assert gate.observe(json.dumps({
        'schema': 1,
        'source': 'construction',
        'published_stamp_ns': now_ns,
        'active': active,
        'cap_kmh': 30.0 if active else None,
        'state': 'INSIDE' if active else 'CLEAR',
    }), now_ns)
    return gate


def publish_speed(speed, construction=None, school=None, now_ns=1_000_000_000):
    node = SimpleNamespace(
        speed_sign_limit=construction,
        school_zone_limit=school,
        plan_pub=Publisher(),
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=now_ns)),
    )
    plan = BehaviorPlan()
    plan.module_id = 'phase_b_static'
    plan.target_speed_kmh = float(speed)
    BehaviorManagerNode._publish_plan(node, plan)
    return plan, node.plan_pub.messages[0]


def test_four_flag_combinations_and_independent_minimum_caps():
    now = 1_000_000_000
    startup = SchoolZoneLimit(30.0)
    assert startup.limit(60.0, now) == 30.0
    startup.observe('NORMAL', now)
    assert startup.limit(60.0, now) == 60.0
    school = SchoolZoneLimit(30.0)
    school.observe('SCHOOL_ZONE_RED_CONFIRMED', now)
    construction = construction_gate(now, True)

    assert publish_speed(60.0, now_ns=now)[1].target_speed_kmh == 60.0
    assert publish_speed(60.0, construction, None, now)[1].target_speed_kmh == 30.0
    assert publish_speed(60.0, None, school, now)[1].target_speed_kmh == 30.0
    original, output = publish_speed(60.0, construction, school, now)
    assert original.target_speed_kmh == 60.0
    assert output.target_speed_kmh == 30.0
    assert output.module_id == 'phase_b_static'
    assert publish_speed(20.0, construction, school, now)[1].target_speed_kmh == 20.0
    assert publish_speed(0.0, construction, school, now)[1].target_speed_kmh == 0.0

    construction = construction_gate(now + 1, False)
    assert publish_speed(60.0, construction, school, now + 1)[1].target_speed_kmh == 30.0
    school.observe('EXIT_CONFIRMED', now + 2)
    construction = construction_gate(now + 2, True)
    assert publish_speed(60.0, construction, school, now + 2)[1].target_speed_kmh == 30.0
    construction = construction_gate(now + 3, False)
    assert publish_speed(60.0, construction, school, now + 3)[1].target_speed_kmh == 60.0


class FakeBoxes:
    def __init__(self, score):
        self.conf = np.asarray([score], dtype=np.float32)

    def __len__(self):
        return 1


class FakeModel:
    def __init__(self, scores):
        self.scores = iter(scores)

    def predict(self, *args, **kwargs):
        return [SimpleNamespace(boxes=FakeBoxes(next(self.scores)))]


def test_original_school_sign_and_road_continuity_conditions():
    detector = SchoolZoneYoloDetector(
        FakeModel([.85, .60, .0, .70, .0]), device='cpu',
        half=False, pavement_exit=False)
    frame = np.full((480, 640, 3), 110, dtype=np.uint8)
    observations = [detector.process(frame, index * 200_000_000)
                    for index in range(1, 6)]
    assert not any(row['sign_event'] for row in observations[:4])
    assert observations[4]['sign_event']
    assert detector.process(frame, 1_000_000_000) is None

    road = SchoolZoneRoadDetector(pavement_exit=True)
    states = [road.process(frame, index * 100_000_000,
                           index * 100_000_000 + 10_000_000)['state']
              for index in range(1, 8)]
    assert states[:6] == ['UNKNOWN'] * 6
    assert states[6] == 'GRAY'


def test_school_state_and_reviewed_exit_logic(tmp_path):
    zone = SchoolZoneState(pavement_exit=True)
    zone.sign(True)
    zone.color('RED', 1)
    for index in range(5):
        zone.color('GRAY', 2_000_000_000 + index * 150_000_000)
    assert zone.state == zone.EXIT_CONFIRMED

    rows = [
        {'idx': 'AB', 'points': [[0, 0], [10, 0]]},
        {'idx': 'BC', 'points': [[10, 0], [40, 0]]},
    ]
    link_set = tmp_path / 'link_set.json'
    link_set.write_text(json.dumps(rows), encoding='utf-8')
    config = tmp_path / 'exit.yaml'
    config.write_text(yaml.safe_dump({
        'link_set_sha256': hashlib.sha256(link_set.read_bytes()).hexdigest(),
        'predecessor': 'AB', 'link': 'BC', 'station_m': 10.0,
    }), encoding='utf-8')
    tracker = SchoolZoneExit(config, tmp_path)
    route = {'link_ids': ['AB', 'BC']}

    def update(progress, tick, state):
        now = tick * 400_000_000
        return tracker.update(
            route=route,
            local={'points': [[progress, 0], [progress + 1, 0]],
                   'progress_arc_m': progress},
            pose=(progress, 0, 0), stamp=now, now=now,
            speed=20.0, link='BC', state=state, active=True)

    red = 'SCHOOL_ZONE_RED_CONFIRMED'
    for tick, progress in enumerate((10, 12, 14, 16, 18), start=1):
        assert not update(progress, tick, red)
    assert update(20, 6, 'EXIT_CANDIDATE')


def test_launch_keeps_one_camera_process_and_all_features_default_off():
    source_root = Path(__file__).resolve().parents[2]
    launch = (source_root / 'edgenode_dynamic_tracking' / 'launch'
              / 's4_modular_abc.launch.py').read_text(encoding='utf-8')
    shared = (source_root / 'edgenode_recognition' / 'edgenode_recognition'
              / 'shared_camera_perception.py').read_text(encoding='utf-8')
    assert launch.count("executable='shared_camera_perception'") == 1
    assert "executable='sign_cone_yolo_live'" not in launch
    for flag in ('enable_construction', 'enable_construction_visualization',
                 'enable_school_zone', 'enable_school_zone_visualization'):
        assert re.search(
            rf"DeclareLaunchArgument\(\s*'{flag}',\s*default_value='false'\)",
            launch)
    assert shared.index('self.publish_road(frame, message, stamp_ns)') < shared.index(
        'selected = self._scheduled_model(started)')
    assert shared.count("'actual_model_period_ms': actual_period_ms") == 2
