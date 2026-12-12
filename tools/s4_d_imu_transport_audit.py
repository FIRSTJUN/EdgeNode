#!/usr/bin/env python3
"""Independently audit original IMU CDR and raw bag fields in a closed D trial."""
import argparse,base64,hashlib,json
from pathlib import Path
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from s4_failure_forensics import messages

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('trial',type=Path);p.add_argument('--tag',required=True);a=p.parse_args()
    target=a.trial/('original-imu-transport-audit-'+a.tag+'.json');assert not target.exists()
    summary=json.loads((a.trial/'summary.json').read_text());assert summary['rosbag_exit_code']==0 and summary['rosbag_metadata_present']
    raw={};relayed={};errors=[];ages=[]
    for topic,ns,msg in messages(a.trial,('/Imu','/dynamic_overtake/imu_source_frame'),0,2**63-1):
        if topic=='/Imu':
            stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            if stamp in raw and raw[stamp]!=msg:errors.append(dict(source_ns=stamp,reason='ORIGINAL_SOURCE_MUTATED'))
            raw[stamp]=msg
        else:
            value=json.loads(msg.data);data=base64.b64decode(value['original_cdr'],validate=True)
            if len(data)!=value['bytes'] or hashlib.sha256(data).hexdigest()!=value['sha256']:
                errors.append(dict(source_ns=value['source_ns'],reason='CDR_INTEGRITY'));continue
            original=deserialize_message(data,Imu);stamp=original.header.stamp.sec*10**9+original.header.stamp.nanosec
            if stamp!=value['source_ns']:errors.append(dict(source_ns=stamp,reason='SOURCE_CLOCK_CHANGED'))
            if stamp in relayed and relayed[stamp]!=original:errors.append(dict(source_ns=stamp,reason='RELAY_SOURCE_MUTATED'))
            relayed[stamp]=original;ages.append((ns-stamp)/1e9)
    matches=set(raw)&set(relayed)
    for stamp in matches:
        if raw[stamp]!=relayed[stamp]:errors.append(dict(source_ns=stamp,reason='ORIGINAL_IMU_FIELDS_DIFFER'))
    result=dict(scope='INDEPENDENT_ORIGINAL_IMU_CDR_CLOCK_ORIENTATION_ALL_COVARIANCE_GYRO_ACCELERATION_FIELDS_NO_INFERRED_ATTITUDE',original_bag_sources=len(raw),relayed_original_cdr_sources=len(relayed),exact_all_field_matches=len(matches),relay_sources_without_raw_bag_message=len(set(relayed)-set(raw)),maximum_relay_receipt_source_age_s=max(ages,default=None),errors=errors,success=bool(len(relayed)>=30 and len(matches)>=30 and not errors))
    target.write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2));return 0 if result['success'] else 1
if __name__=='__main__':raise SystemExit(main())
