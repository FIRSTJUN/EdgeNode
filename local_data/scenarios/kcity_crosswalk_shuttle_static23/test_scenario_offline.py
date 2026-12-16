#!/usr/bin/env python3
"""Offline contract checks.  This module never connects to MORAI."""
import importlib.util
import json
import math
from pathlib import Path
import sys
import time
import types
import unittest


ROOT = Path(__file__).resolve().parent
FAKE_CLIENT = types.ModuleType('edgenode_morai_grpc_client')
FAKE_CLIENT.call = lambda *args, **kwargs: {
    'status': 'STATUS_CODE_SUCCESS'}
sys.modules['edgenode_morai_grpc_client'] = FAKE_CLIENT


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


apply_scenario = load('apply_scenario', ROOT / 'apply_scenario.py')
run_scenario = load('run_scenario', ROOT / 'run_scenario.py')
CONFIG = json.loads((ROOT / 'scenario.json').read_text())


def state(actor_id, object_type, point, yaw=0.0):
    return {
        'actor_info': {
            'id': {'value': actor_id},
            'object_type': object_type,
        },
        'transform': {
            'location': dict(point),
            'rotation': {'z': yaw},
        },
        'velocity': {'x': 0.0, 'y': 0.0, 'z': 0.0},
    }


class MovingVehicleContractTest(unittest.TestCase):
    def setUp(self):
        self.calls = []

        def call(service, method, payload):
            self.calls.append((method, payload))
            return {'status': 'STATUS_CODE_SUCCESS'}

        run_scenario.call = call
        run_scenario.moving_phase = 'WAITING'
        run_scenario.moving_poll_last = 0.0
        self.spec = CONFIG['moving_overtake_vehicle']
        self.start = self.spec['start']
        self.end = self.spec['end']

    def ego_at(self, along):
        dx = self.end['x'] - self.start['x']
        dy = self.end['y'] - self.start['y']
        length = math.hypot(dx, dy)
        point = {
            'x': self.start['x'] + along * dx / length,
            'y': self.start['y'] + along * dy / length,
            'z': self.start['z'],
        }
        return state('Ego', 'OBJECT_TYPE_VEHICLE', point,
                     self.start['yaw_deg'])

    def advance(self, ego_along, vehicle_point):
        run_scenario.moving_poll_last = time.monotonic() - 1.0
        states = {
            'Ego': self.ego_at(ego_along),
            self.spec['actor_id']: state(
                self.spec['actor_id'], 'OBJECT_TYPE_VEHICLE', vehicle_point,
                self.start['yaw_deg']),
        }
        run_scenario.update_moving_vehicle(states)

    def test_native_ai_cycle_uses_one_safe_reset_transform(self):
        self.advance(-80.0, self.start)
        self.assertEqual(run_scenario.moving_phase, 'MOVING')
        movement_methods = [method for method, _ in self.calls]
        self.assertIn('SetAI', movement_methods)
        self.assertIn('SetVehicleDynamicsSpeedLimit', movement_methods)
        self.assertNotIn('SetTransform', movement_methods)

        self.advance(10.0, self.end)
        self.assertEqual(run_scenario.moving_phase, 'SEGMENT_END')
        self.advance(20.0, self.end)
        self.assertEqual(run_scenario.moving_phase, 'RESET_WAIT')
        self.advance(self.spec['segment_length_m'] + 110.0, self.end)
        self.assertEqual(run_scenario.moving_phase, 'WAITING')
        self.assertEqual(
            [method for method, _ in self.calls].count('SetTransform'), 1)

    def test_saved_ids_and_segment_contract_are_unique(self):
        ids = [item['actor_id'] for item in CONFIG['static_obstacles']]
        ids += [item['actor_id'] for item in CONFIG['static_vehicles']]
        ids += [CONFIG['pedestrian']['actor_id'], self.spec['actor_id']]
        self.assertEqual(len(ids), len(set(ids)))
        self.assertEqual(self.spec['control_mode'], 'morai_native_ai')
        self.assertGreaterEqual(self.spec['segment_length_m'], 120.0)
        self.assertEqual(self.spec['velocity_kmh'], 10.0)


if __name__ == '__main__':
    unittest.main()
