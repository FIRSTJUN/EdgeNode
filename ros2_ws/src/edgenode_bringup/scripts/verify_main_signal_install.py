#!/usr/bin/env python3
"""Read-only overlay verification. Import definitions only; never creates nodes."""
import argparse
import hashlib
import importlib
import json
import math
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verify(prefix, source):
    prefix, source = Path(prefix).resolve(), Path(source).resolve()
    report=dict(expected_install_prefix=str(prefix),modules={},configs={})
    for name in ('edgenode_planning.main_baseline.planning_node','edgenode_planning.corner_speed_planner',
                 'edgenode_control.main_baseline.control_node','edgenode_control.extension_control_node',
                 'edgenode_control.tracking_speed_guard',
                 'edgenode_planning.speed_planner','edgenode_planning.global_path_signal',
                 'edgenode_planning.traffic_light_behavior_node','edgenode_planning.driving_selector_node',
                 'edgenode_perception.traffic_light_detector'):
        module=importlib.import_module(name)
        file=Path(module.__file__).resolve();package=name.split('.')[0]
        expected=source/package/Path(*name.split('.')).with_suffix('.py')
        if not file.is_relative_to(prefix):
            raise RuntimeError(f'WRONG_OVERLAY: {name} resolved to {file}')
        if sha(file)!=sha(expected):
            raise RuntimeError(f'STALE_BUILD: {file} differs from {expected}')
        report['modules'][name]=dict(file=str(file),sha256=sha(file))
    planning=importlib.import_module('edgenode_planning.main_baseline.planning_node')
    if planning.SPEED_POLICY_ID!='MAIN_CLASSIFIER_WITH_PHYSICAL_GUARD_V1':
        raise RuntimeError('WRONG_SPEED_POLICY')
    for package in ('edgenode_planning','edgenode_control','edgenode_bringup','edgenode_perception'):
        if not Path(get_package_prefix(package)).resolve().is_relative_to(prefix):
            raise RuntimeError('WRONG_PACKAGE_PREFIX: '+package)
    for package in ('edgenode_planning','edgenode_control'):
        installed=Path(get_package_share_directory(package))/'config/main_baseline.yaml'
        original=source/package/'config/main_baseline.yaml'
        if sha(installed)!=sha(original):raise RuntimeError('STALE_YAML: '+str(installed))
        report['configs'][package]=dict(file=str(installed),sha256=sha(installed))
    cfg=yaml.safe_load((Path(get_package_share_directory('edgenode_planning'))/'config/main_baseline.yaml').read_text())['planning_node']['ros__parameters']
    if cfg['enable_drive'] is not False or not math.isfinite(cfg['drive_duration_sec']) or cfg['drive_duration_sec']<=0:
        raise RuntimeError('INVALID_DRIVE_LEASE_DEFAULTS')
    if cfg['drive_duration_sec'] != 3600.:raise RuntimeError('WRONG_DRIVE_DURATION')
    report['launches']={}
    for name in ('autonomy.launch.py','autonomy_experimental.launch.py','autonomy_signal.launch.py',
                 'intersection_traffic.launch.py','perception_extensions.launch.py'):
        installed=Path(get_package_share_directory('edgenode_bringup'))/'launch'/name
        original=source/'edgenode_bringup'/'launch'/name
        if sha(installed)!=sha(original):raise RuntimeError('STALE_LAUNCH: '+name)
        report['launches'][name]=dict(file=str(installed),sha256=sha(installed))
    report.update(curve_ceiling_active=False,policy=planning.SPEED_POLICY_ID,curve_ceiling_kmh=cfg['corner_max_speed_kmh'],
                  drive_duration_sec=cfg['drive_duration_sec'],enable_drive=False,status='VERIFIED_INSTALLED_NOT_RUNNING')
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--install-prefix',required=True)
    p.add_argument('--source-root',default='/workspace/ros2_ws/src')
    p.add_argument('--report')
    args=p.parse_args();report=verify(args.install_prefix,args.source_root)
    if args.report:Path(args.report).write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
