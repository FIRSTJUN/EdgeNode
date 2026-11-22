#!/usr/bin/env python3
"""Immutable-record counterfactual only. Never changes safety/control inputs.

Exclusion requires an exact manifest for one timestamp, raw scan hash, full
occupancy contents, pose and path. No live per-position exclusion rule exists.
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path

from edgenode_planning.driving_path_safety import evaluate_driving_path

TARGETS = [[8, -2, 1], [8, -1, 1], [8, 0, 1], [8, 1, 1]]
SCOPE = 'IMMUTABLE_RECORD_COUNTERFACTUAL_NOT_SAFETY_EVIDENCE'


def trial_vehicle(design):
    """Accept the same model wrapper as the existing MORAI diagnostics."""
    if not isinstance(design,dict):raise ValueError('TRIAL_DESIGN_OBJECT_REQUIRED')
    model=design.get('model',design)
    if not isinstance(model,dict) or model.get('scope')!='OFFLINE_TEST_MODEL_NOT_ACTIVE_VEHICLE_APPROVAL':
        raise ValueError('EXPLICIT_EXISTING_TRIAL_MODEL_REQUIRED')
    return model['vehicle']


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def identity(source):
    spatial = source['spatial_occupancy']
    if (spatial.get('frame_id') != 'base_link' or spatial.get('voxel_size_m') != .35
            or not isinstance(spatial.get('raw_payload_sha256'), str)
            or len(spatial['raw_payload_sha256']) != 64):
        raise ValueError('SOURCE_FRAME_GRID_OR_RAW_IDENTITY_INVALID')
    cells = source['spatial_occupied_voxels']
    if (not isinstance(cells, list) or len(cells) > 120000
            or any(not isinstance(c, list) or len(c) != 3
                or any(type(v) is not int for v in c) for c in cells)):
        raise ValueError('INVALID_OCCUPIED_CELLS')
    return dict(stamp_s=spatial['stamp_s'], frame_id=spatial['frame_id'], voxel_size_m=.35,
        raw_sha256=spatial['raw_payload_sha256'], occupied_sha256=digest(cells),
        path_sha256=digest(source['local_points_xyz']), pose_sha256=digest(source['ego_map']),
        inputs_sha256=digest(source['inputs']))


def make_manifest(source):
    key = identity(source)
    cells = source['spatial_occupied_voxels']
    if any(cells.count(cell) != 1 for cell in TARGETS):
        raise ValueError('EXACT_FOUR_UNIQUE_TARGETS_REQUIRED')
    return dict(scope=SCOPE, simulation_diagnostic_only=True, apply_to_operational_inputs=False,
        targets=copy.deepcopy(TARGETS), source_identity=key,
        case_id=digest([key, TARGETS]), identity_of_objects='UNKNOWN')


def _compare(source, manifest, body, *, now_s, monotonic_s):
    """Always use the captured evaluation time, not a fresh stamp for old data."""
    result = dict(scope=SCOPE, safety_producer=False, execution_status='EXECUTION_NOT_AUTHORIZED',
        execution_authorized=False, exclusion_applied=False, excluded_voxels=[],
        operational_path_status=source.get('driving_path_safety', {}).get('status', 'PATH_UNKNOWN'),
        reason=[], original=None, trial=None)
    packet = dict(source['spatial_occupancy'], occupied_voxels=source['spatial_occupied_voxels'])
    aligned = source.get('spatial_context_aligned') is True
    receipt_age = monotonic_s-source['inputs']['lidar']['receipt_monotonic_s']
    stamp = packet['stamp_s']
    # TF and source freshness are required even for experimental suppression.
    exact_tf = (packet.get('tf_status') == 'EXACT_STAMP'
        and len(source.get('tf', [])) == 2
        and all(t.get('requested_stamp_s') == stamp for t in source['tf']))
    for key in ('lidar', 'global', 'local'):
        item = source['inputs'][key]
        if (not 0 <= now_s-item['stamp_s'] <= .5
                or not 0 <= monotonic_s-item['receipt_monotonic_s'] <= .5
                or abs(item['stamp_s']-stamp) > .1):
            aligned = False
    aligned = bool(aligned and exact_tf)
    args = dict(body=body, aligned=aligned, receive_age_s=receipt_age,
        speed_mps=source['ego_speed_kmh']/3.6)
    result['original'] = evaluate_driving_path(packet, source['local_points_xyz'], source['ego_map'], now_s, **args)
    filtered = packet
    try:
        key = identity(source)
        if (manifest.get('scope') != SCOPE or manifest.get('targets') != TARGETS
                or manifest.get('simulation_diagnostic_only',True) is not True
                or manifest.get('apply_to_operational_inputs',False) is not False
                or manifest.get('source_identity') != key
                or manifest.get('case_id') != digest([key, TARGETS])):
            raise ValueError('MANIFEST_DOES_NOT_MATCH_IMMUTABLE_RECORD')
        if not aligned or not 0 < stamp <= now_s <= stamp+.5 or not 0 <= receipt_age <= .5:
            raise ValueError('INPUT_OR_TF_UNQUALIFIED_NO_EXCLUSION')
        cells = packet['occupied_voxels']
        if any(cells.count(cell) != 1 for cell in TARGETS):
            raise ValueError('EXACT_FOUR_UNIQUE_TARGETS_REQUIRED')
        selected = set(map(tuple, TARGETS))
        filtered = dict(packet, occupied_voxels=[c for c in cells if tuple(c) not in selected])
        result.update(exclusion_applied=True, excluded_voxels=copy.deepcopy(TARGETS),
            retained_occupied_voxels=copy.deepcopy(filtered['occupied_voxels']),
            operational_inputs_modified=False)
    except (KeyError, TypeError, ValueError) as exc:
        result['reason'].append(str(exc))
    result['trial'] = evaluate_driving_path(filtered, source['local_points_xyz'], source['ego_map'], now_s, **args)
    result.update(stamp_s=stamp, raw_payload_sha256=packet.get('raw_payload_sha256'),
        original_voxel_count=len(packet['occupied_voxels']), trial_voxel_count=len(filtered['occupied_voxels']),
        original_intersection_count=len(result['original']['intersecting_voxels']),
        trial_intersection_count=len(result['trial']['intersecting_voxels']),
        evaluation_time_basis='RECORDED_CAPTURE_TIME_NOT_CURRENT_LIVE_SAFETY', evaluation_ros_s=now_s)
    return result



def compare(source, manifest, body, *, now_s, monotonic_s):
    try:
        return _compare(source, manifest, body, now_s=now_s, monotonic_s=monotonic_s)
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        unknown = dict(status='PATH_UNKNOWN', clearance_qualified=False,
            intersecting_voxels=[], reason=['INVALID_OR_MISSING_INPUT:'+str(exc)])
        return dict(scope=SCOPE, safety_producer=False, exclusion_applied=False,
            execution_status='EXECUTION_NOT_AUTHORIZED', execution_authorized=False,
            excluded_voxels=[], original=copy.deepcopy(unknown), trial=copy.deepcopy(unknown),
            reason=unknown['reason'], original_intersection_count=None, trial_intersection_count=None)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--record', required=True);p.add_argument('--design', required=True)
    p.add_argument('--manifest', required=True);p.add_argument('--output', required=True)
    p.add_argument('--create-manifest', action='store_true')
    args = p.parse_args()
    record = json.loads(Path(args.record).read_text());source = record['source']
    design = json.loads(Path(args.design).read_text())
    body=trial_vehicle(design)
    if args.create_manifest:
        target = Path(args.manifest)
        if target.exists():raise ValueError('REFUSING_TO_REARM_EXISTING_MANIFEST')
        target.write_text(json.dumps(make_manifest(source), indent=2))
    manifest = json.loads(Path(args.manifest).read_text())
    result = compare(source, manifest, body, now_s=record['captured_ros_s'],
        monotonic_s=record['captured_monotonic_s'])
    result.update(design_sha256=digest(design), original_source_sha256=digest(source))
    Path(args.output).write_text(json.dumps(result, indent=2, allow_nan=False))
    print(json.dumps({k:v for k,v in result.items() if k not in ('original', 'trial')}, indent=2))
    print('original',result['original']['status'],'trial',result['trial']['status'],result['trial']['reason'])


if __name__ == '__main__':main()
