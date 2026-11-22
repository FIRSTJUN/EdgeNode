#!/usr/bin/env python3
"""Prepare a disarmed restart from the live snapshot, never from old launch YAML.

No ROS imports, parameter writes, process control, or drive enabling.
"""
import argparse
import hashlib
from pathlib import Path
import shlex
import yaml


def prepare(snapshot, install_prefix):
    if not isinstance(snapshot, dict) or '/planning_node' not in snapshot:
        raise ValueError('PLANNING_SNAPSHOT_REQUIRED')
    params = snapshot['/planning_node']['ros__parameters']
    if not isinstance(params, dict):
        raise ValueError('PLANNING_PARAMETERS_INVALID')
    for key in ('cruise_speed_kmh', 'max_drive_speed_kmh'):
        if type(params.get(key)) not in (int, float) or params[key] != 20.:
            raise ValueError('LIVE_20_KMH_REQUIRED:'+key)
    result = {key: value for key, value in params.items() if value is not None}
    result['enable_drive'] = False
    config = Path(install_prefix)/'edgenode_planning/share/edgenode_planning/config'
    result['right_turn_signal_inventory_file'] = str(config/'right_turn_signal_inventory.kcity.json')
    result['traffic_stopline_geometry_file'] = str(config/'traffic_light_associations.kcity.json')
    return {'/planning_node': {'ros__parameters': result}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--snapshot', type=Path, required=True)
    parser.add_argument('--install-prefix', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    data = prepare(yaml.safe_load(args.snapshot.read_text()), args.install_prefix)
    # Refuse to overwrite a previously reviewed restart file.
    with args.output.open('x') as stream:
        yaml.safe_dump(data, stream, sort_keys=True)
    print('Prepared disarmed restart; live ROS unchanged')
    print('snapshot_sha256='+hashlib.sha256(args.snapshot.read_bytes()).hexdigest())
    print('ros2 run edgenode_planning planning_node --ros-args --params-file '+shlex.quote(str(args.output)))


if __name__ == '__main__':
    main()
