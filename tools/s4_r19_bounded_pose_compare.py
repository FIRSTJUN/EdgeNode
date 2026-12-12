#!/usr/bin/env python3
"""Compare sealed R19 pose admission with the opt-in 1 ms D support."""
import argparse
import hashlib
import json
import math
from pathlib import Path

from edgenode_dynamic_overtake import bounded_past_pose as bounded_pose_module
from edgenode_dynamic_overtake.bounded_past_pose import (
    MAX_ERROR_BOUND_M, MAX_PAST_DELTA_NS, REQUIRED_OBSERVATION_PADDING_M,
    BoundedPastPoseHistory, vehicle_observation_radius,
)
from edgenode_perception.pose_history import PoseHistory
from s4_failure_forensics import messages


TOPICS=('/localization/odometry','/dynamic_overtake/paired_main_raw_cloud')


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def pose(message):
    p=message.pose.pose.position;q=message.pose.pose.orientation
    norm=math.hypot(q.x,q.y,q.z,q.w)
    if message.header.frame_id.lstrip('/')!='map' or not math.isfinite(norm) or norm<1e-12:
        return None
    x,y,z,w=(value/norm for value in (q.x,q.y,q.z,q.w))
    yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
    return (p.x,p.y,yaw)


def source(message):
    return message.header.stamp.sec*10**9+message.header.stamp.nanosec


def histories(rows,deadline_ns):
    strict=PoseHistory(max_gap_sec=.25)
    wrapped=BoundedPastPoseHistory(PoseHistory(max_gap_sec=.25),
        vehicle_observation_radius(-60.,100.,-40.,40.,1.19,0.))
    for row in rows:
        if row['receipt_ns']>deadline_ns:break
        strict.add(row['source_ns'],row['pose'])
        if wrapped.add(row['source_ns'],row['pose']):
            wrapped.record_motion(row['source_ns'],row['speed_mps'],row['yaw_rate_radps'],
                                  row['twist_covariance'],row['pose_covariance'])
    return strict,wrapped


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial',type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args();trial=args.trial.resolve();output=args.output.resolve()
    if output.exists():raise FileExistsError(output)
    if not (trial/'summary.json').exists():raise ValueError('closed R19 trial required')
    summary=json.loads((trial/'summary.json').read_text())
    drive_start=summary['drive_started_ros_ns']
    stop_request=summary['supervisor_stop_requested_ros_ns']
    odometry=[];clouds=[]
    for topic,receipt_ns,message in messages(trial,TOPICS,0,2**63-1):
        if topic=='/localization/odometry':
            value=pose(message)
            if value is None:continue
            linear=message.twist.twist.linear
            odometry.append(dict(receipt_ns=receipt_ns,source_ns=source(message),pose=value,
                speed_mps=math.sqrt(linear.x**2+linear.y**2+linear.z**2),
                yaw_rate_radps=message.twist.twist.angular.z,
                twist_covariance=list(message.twist.covariance),
                pose_covariance=list(message.pose.covariance)))
        else:
            reference=json.loads(message.data)
            clouds.append(dict(receipt_ns=receipt_ns,source_ns=reference['source_ns']))
    odometry.sort(key=lambda row:row['receipt_ns']);clouds.sort(key=lambda row:row['receipt_ns'])
    rows=[];new=[];unchanged=0
    for cloud in clouds:
        deadline=cloud['receipt_ns']+250_000_000
        strict,wrapped=histories(odometry,deadline)
        before=strict.sample(cloud['source_ns'])
        after=wrapped.sample(cloud['source_ns'])
        if before is not None and after==before:unchanged+=1
        context=('pre_drive' if cloud['receipt_ns']<drive_start else
                 'driving' if cloud['receipt_ns']<=stop_request else 'post_stop')
        record=dict(source_ns=cloud['source_ns'],receipt_ns=cloud['receipt_ns'],context=context,
                    strict_ready=before is not None,bounded_ready=after is not None)
        if before is None and after is not None:
            record['evidence']=after['d_bounded_past_pose'];new.append(record)
        rows.append(record)
    expected_driving_source=1_795_579_083_481_000_000
    newly_driving=[row for row in new if row['context']=='driving']
    newly_post_stop=[row for row in new if row['context']=='post_stop']
    success=bool(len(clouds)>300 and len(new)==2 and len(newly_driving)==1
        and newly_driving[0]['source_ns']==expected_driving_source
        and len(newly_post_stop)==1
        and all(row['evidence']['delta_ns']<=MAX_PAST_DELTA_NS for row in new)
        and all(row['evidence']['total_error_bound_m']<=MAX_ERROR_BOUND_M for row in new)
        and all(row['evidence']['required_total_observation_padding_m']==REQUIRED_OBSERVATION_PADDING_M for row in new)
        and all(not row['strict_ready'] or row['bounded_ready'] for row in rows))
    result=dict(scope='SEALED_R19_CLOSED_BAG_CAUSAL_RECEIPT_ORDER_OFFLINE_COMPARISON_NO_ACTOR_INPUT',
        trial=str(trial),topics=list(TOPICS),source_pair_wait_ns=250_000_000,
        original_pose_interpolation_max_gap_ns=250_000_000,
        sensor_freshness_threshold_ns=600_000_000,
        main_raw_rows=len(clouds),odometry_rows=len(odometry),
        original_strict_ready=sum(row['strict_ready'] for row in rows),
        bounded_ready=sum(row['bounded_ready'] for row in rows),
        strict_results_byte_value_unchanged=unchanged,
        newly_allowed_count=len(new),newly_allowed=new,
        newly_allowed_driving_count=len(newly_driving),
        newly_allowed_post_stop_count=len(newly_post_stop),
        maximum_past_delta_ns=MAX_PAST_DELTA_NS,
        maximum_incremental_error_bound_m=MAX_ERROR_BOUND_M,
        required_total_observation_padding_m=REQUIRED_OBSERVATION_PADDING_M,
        r31_applied=False,source_stamps_unchanged=True,
        actor_sdk_used=False,actual_morai_success_proven=False,
        bounded_pose_module_sha256=sha(Path(bounded_pose_module.__file__)),
        summary_sha256=sha(trial/'summary.json'),
        native_bag_verification_sha256=sha(trial/'native-bag-byte-verification.json'),
        script_sha256=sha(__file__),success=success)
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(result,indent=2,allow_nan=False))
    return 0 if success else 1


if __name__=='__main__':raise SystemExit(main())
