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
vehicle_controller = load('run_vehicle_controller', ROOT / 'run_vehicle_controller.py')
pedestrian_controller = load('run_pedestrian', ROOT / 'run_pedestrian.py')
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


def test_pedestrian_crossing_requires_actual_braked_ego_stop_in_approach_lane():
    waiting = CONFIG['pedestrian']['wait_for_ego_stop']
    ego = state('Ego', 'OBJECT_TYPE_VEHICLE', dict(waiting, y=waiting['y'] - 12.), 90.)
    ego['vehicle_state'] = {'brake': .65}
    assert pedestrian_controller.ego_stopped_before_crossing(ego, waiting)
    ego['velocity']['y'] = 1.
    assert not pedestrian_controller.ego_stopped_before_crossing(ego, waiting)
    ego['velocity']['y'] = 0.
    ego['vehicle_state']['brake'] = 0.
    assert not pedestrian_controller.ego_stopped_before_crossing(ego, waiting)
    ego['vehicle_state']['brake'] = .65
    ego['transform']['location']['y'] = waiting['y'] + 12.
    assert not pedestrian_controller.ego_stopped_before_crossing(ego, waiting)


class MovingVehicleContractTest(unittest.TestCase):
    def setUp(self):
        self.calls = []

        def call(service, method, payload):
            self.calls.append((method, payload))
            return {'status': 'STATUS_CODE_SUCCESS'}

        vehicle_controller.call = call
        vehicle_controller.configure_moving_vehicle_route = lambda _: None
        vehicle_controller.configure_moving_vehicle_waiting = lambda _: None
        vehicle_controller.moving_phase = 'WAITING'
        vehicle_controller.drive_active_at = None
        vehicle_controller.moving_poll_last = 0.0
        self.spec = CONFIG['moving_overtake_vehicle']
        self.start = self.spec['start']
        self.end = self.spec['end']

    def ego_at(self, along, lateral, speed_kmh):
        dx = self.end['x'] - self.start['x']
        dy = self.end['y'] - self.start['y']
        length = math.hypot(dx, dy)
        point = {
            'x': self.start['x'] + (along * dx - lateral * dy) / length,
            'y': self.start['y'] + (along * dy + lateral * dx) / length,
            'z': self.start['z'],
        }
        ego = state('Ego', 'OBJECT_TYPE_VEHICLE', point, self.start['yaw_deg'])
        ego['vehicle_state'] = {'current_link_info': {'id': {'value': 'LN000006'}}}
        ego['velocity']['y'] = -speed_kmh
        return ego

    def advance(self, ego_along, vehicle_point, lateral=0., speed_kmh=25.):
        vehicle_controller.moving_poll_last = time.monotonic() - 1.0
        states = {
            'Ego': self.ego_at(ego_along, lateral, speed_kmh),
            self.spec['actor_id']: state(
                self.spec['actor_id'], 'OBJECT_TYPE_VEHICLE', vehicle_point,
                self.start['yaw_deg']),
        }
        vehicle_controller.inventory = lambda: states
        vehicle_controller.update_moving_vehicle()

    def test_native_ai_cycle_resets_only_after_ego_is_clear(self):
        resets = []
        original = vehicle_controller.ensure_moving_vehicle
        self.addCleanup(setattr, vehicle_controller, 'ensure_moving_vehicle', original)
        vehicle_controller.ensure_moving_vehicle = resets.append
        self.advance(-90.0, self.start)
        self.assertEqual(vehicle_controller.moving_phase, 'WAITING')
        vehicle_controller.observe_drive(types.SimpleNamespace(data='ACTIVE'))
        self.advance(-80.0, self.start, lateral=6.)
        self.assertEqual(vehicle_controller.moving_phase, 'WAITING')
        self.advance(-80.0, self.start, speed_kmh=0.)
        self.assertEqual(vehicle_controller.moving_phase, 'WAITING')
        self.advance(-80.0, self.start, lateral=-3.5)
        self.assertEqual(vehicle_controller.moving_phase, 'MOVING')
        movement_methods = [method for method, _ in self.calls]
        self.assertNotIn('SetAI', movement_methods)
        self.assertIn('SetVehicleDynamicsSpeedLimit', movement_methods)
        self.assertLess(movement_methods.index('SetPause'), movement_methods.index('SetVelocity'))
        self.assertNotIn('SetTransform', movement_methods)

        self.advance(10.0, self.end)
        self.assertEqual(vehicle_controller.moving_phase, 'DECELERATING')
        self.advance(20.0, self.end)
        self.assertEqual(vehicle_controller.moving_phase, 'RESET_WAIT')
        self.advance(self.spec['segment_length_m'] + 110.0, self.end)
        self.assertEqual(vehicle_controller.moving_phase, 'RESET_WAIT')
        self.assertFalse(resets)
        self.advance(self.spec['segment_length_m'] + 125.0, self.end)
        self.assertEqual(vehicle_controller.moving_phase, 'WAITING')
        self.assertEqual(len(resets), 1)
        self.assertNotIn('SetTransform', [method for method, _ in self.calls])

    def test_saved_ids_and_segment_contract_are_unique(self):
        ids = [item['actor_id'] for item in CONFIG['static_obstacles']]
        ids += [item['actor_id'] for item in CONFIG['static_vehicles']]
        ids += [CONFIG['pedestrian']['actor_id'], self.spec['actor_id']]
        self.assertEqual(len(ids), len(set(ids)))
        self.assertEqual(self.spec['control_mode'], 'morai_native_ai')
        self.assertGreaterEqual(self.spec['segment_length_m'], 120.0)
        self.assertEqual(self.spec['velocity_kmh'], 7.5)
        self.assertAlmostEqual(vehicle_controller.vector_speed(
            {'velocity': {'y': -10.}}), 10. / 3.6)


if __name__ == '__main__':
    unittest.main()
