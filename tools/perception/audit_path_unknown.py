#!/usr/bin/env python3
"""Independent evidence inventory only: never qualifies a path or publishes ROS."""
import argparse,json,math
from pathlib import Path
from edgenode_planning.apf_path_selection import path_hash


def audit(capture, body_review, support, *, now_s, monotonic_s, expected_route=None, latch=None):
    s=capture.get('source',{});p=capture.get('packet',{});checks={}
    def add(name,status,measured,required,missing=None):
        checks[name]=dict(status=status,measured=measured,required=required,missing_evidence=missing)
    metadata=s.get('inputs',{});scan=metadata.get('lidar',{}).get('stamp_s')
    finite=lambda x:type(x) in (int,float) and math.isfinite(x)
    source_age=now_s-scan if finite(scan) else None
    received=metadata.get('lidar',{}).get('receipt_monotonic_s')
    receive_age=monotonic_s-received if finite(received) else None
    current=(finite(source_age) and finite(receive_age) and 0<=source_age<=.5 and 0<=receive_age<=.5)
    add('occupancy_freshness','OBSERVED' if current else 'FAILED',
        dict(scan_stamp_s=scan,source_age_s=source_age,receipt_age_s=receive_age),
        'Source and receipt ages both in [0,0.5]s; never replay as current')
    add('vehicle_outline','UNVERIFIED',body_review,
        'Runtime active collider, scale, base_link extents and independent provenance',
        'Runtime collider activation/geometry and root-to-base_link not available')
    pose=s.get('ego_map');pose_ok=isinstance(pose,list) and len(pose)==3 and all(finite(v) for v in pose)
    add('ego_reference','OBSERVED_POSE_BODY_REFERENCE_UNVERIFIED' if pose_ok else 'FAILED',
        dict(ego_map=pose,odometry_bracket=s.get('localization')),
        'Scan-time Localization pose AND independently known vehicle body reference',
        'Vehicle root to base_link remains unverified')
    points=s.get('global_points_xyz',[]);local=s.get('local_points_xyz',[])
    aligned=s.get('spatial_context_aligned') is True and len(points)>1 and len(local)>1
    add('global_local_paths','OBSERVED' if aligned else 'FAILED',
        dict(global_points=len(points),local_points=len(local),alignment=s.get('spatial_context_aligned'),
             reconstruction=s.get('route_reconstruction',{}).get('status'),
             path_start_offset_m=s.get('current_path_occupancy',{}).get('path_start_offset_m')),
        'Current map-frame global/local path, source-stamped alignment and valid direction')
    route=path_hash(points) if len(points)>1 else None
    match=bool(route) and (expected_route is None or route==expected_route)
    add('route_identity',('OBSERVED_MATCH' if expected_route is not None else 'OBSERVED_HASH_NO_OPERATING_COMPARISON') if match else 'FAILED',dict(reconstructed_hash=route,expected_hash=expected_route),
        'Current exact path identity; missing identity is not proof of a different route')
    transforms=s.get('tf',[])
    tf_ok=(finite(scan) and len(transforms)==2 and all(t.get('requested_stamp_s')==scan for t in transforms)
        and p.get('tf_status')=='EXACT_STAMP')
    add('tf','OBSERVED_EXACT_REQUEST' if tf_ok else 'FAILED',dict(transforms=transforms,
        lidar_frame=p.get('lidar_frame'),base_from_lidar=p.get('matrix_base_from_lidar')),
        'Exact original scan time, correct frames/axes; transform uncertainty separately qualified',
        'No independent transform error bound' if tf_ok else 'Exact source-time transform missing')
    add('lidar_input','OBSERVED_RETURNS_UNQUALIFIED',dict(raw_metadata=capture.get('raw_metadata'),
        simple_verified=p.get('simple_verified'),simple_rejection_reasons=p.get('simple_rejection_reasons'),
        observed_return_range_m=support.get('observed_range_m'),
        observed_azimuth_deg_NOT_CERTIFIED_FOV=support.get('observed_azimuth_deg'),
        observed_scan_period_s=p.get('observed_scan_period_s')),
        'Valid raw layout/hash/timing AND measured sensor/visibility qualification',
        'Effective range, ray-hit validity and acquisition timing not independently qualified')
    required=support.get('required_trial_swept_cells');missing=support.get('missing_required_after_occlusion')
    coverage_status=('NOT_EVALUATED' if type(required) is not int or type(missing) is not int or required<=0
        else 'INCOMPLETE_UNQUALIFIED' if missing else 'OBSERVED_SUPPORT_ONLY_UNQUALIFIED')
    add('forward_coverage',coverage_status,dict(
        required_cells=support.get('required_trial_swept_cells'),
        any_ground_supported=support.get('required_with_any_ground_support'),
        min4_supported=support.get('required_with_min4_support'),
        retained_after_occlusion=support.get('required_after_existing_occlusion'),
        missing=support.get('missing_required_after_occlusion')),
        'All conservatively swept cells observed, not only centerline or no positive hits',
        'Swept-space support has gaps; sensor FOV/range/blind zones unqualified')
    add('occlusion','UNVERIFIED_MODEL_WITH_MISSING_SUPPORT',dict(
        before_occlusion=support.get('required_with_min4_support'),
        after_occlusion=support.get('required_after_existing_occlusion'),
        wedge_removed_required=support.get('occlusion_removed_supported_required'),
        ground_plane=p.get('ground_plane')),
        'Qualified visibility and ground-support model; never fill hidden cells',
        'Existing obstacle shadow wedges are diagnostic; object identities/extent errors unverified')
    add('stop_latch','NOT_A_PATH_INPUT',latch,
        'Release only after advancing valid CLEAR stream for 1s and all other safety conditions',
        'Latch is downstream; clearing latch cannot make a sensor/path observation valid')
    return dict(scope='READ_ONLY_EVIDENCE_INVENTORY_NOT_CONTROL_EVIDENCE',safety_producer=False,
        execution_status='EXECUTION_NOT_AUTHORIZED',clearance_qualified=False,checks=checks)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--capture',type=Path,required=True);p.add_argument('--support',type=Path,required=True)
    p.add_argument('--body-review',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--expected-route')
    args=p.parse_args();capture=json.loads(args.capture.read_text())
    result=audit(capture,json.loads(args.body_review.read_text()),json.loads(args.support.read_text()),
        now_s=capture['captured_ros_s'],monotonic_s=capture['captured_monotonic_s'],expected_route=args.expected_route)
    args.output.write_text(json.dumps(result,indent=2,allow_nan=False))


if __name__=='__main__':main()
