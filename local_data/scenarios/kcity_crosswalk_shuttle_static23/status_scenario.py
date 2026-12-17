#!/usr/bin/env python3
"""Read-only inventory for actors owned by the saved K-City scenario."""

import collections
import json
import math
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parent
CONFIG = json.loads((ROOT / 'scenario.json').read_text())
sys.path.extend(['/tmp/edgenode_morai_grpc', '/tmp'])
from edgenode_morai_grpc_client import call


def main():
    response = call('actor.Actor', 'GetAllActorsState', {
        'vehicle': True, 'pedestrian': True, 'obstacle': True})
    rows = response.get('states', [])
    counts = collections.Counter(
        row['actor_info']['id']['value'] for row in rows)
    states = {row['actor_info']['id']['value']: row for row in rows}
    managed = [row['actor_id'] for row in CONFIG['static_obstacles']]
    managed += [row['actor_id'] for row in CONFIG['static_vehicles']]
    managed += [CONFIG['moving_overtake_vehicle']['actor_id'],
                CONFIG['pedestrian']['actor_id']]
    report = {}
    for actor_id in managed:
        state = states.get(actor_id)
        if state is None:
            report[actor_id] = {'count': counts[actor_id], 'present': False}
            continue
        velocity = state.get('velocity', {})
        report[actor_id] = {
            'count': counts[actor_id],
            'present': True,
            'type': state['actor_info']['object_type'],
            'model': call('actor.Actor', 'GetOptionName',
                          state['actor_info']).get('value'),
            'location': state['transform']['location'],
            'rotation': state['transform'].get('rotation', {}),
            'speed_mps': math.sqrt(sum(
                float(velocity.get(key, 0.0)) ** 2
                for key in ('x', 'y', 'z'))) / 3.6,
        }
    print(json.dumps({
        'scenario': CONFIG['name'],
        'duplicates': {key: value for key, value in counts.items()
                       if value > 1},
        'managed': report,
    }, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
