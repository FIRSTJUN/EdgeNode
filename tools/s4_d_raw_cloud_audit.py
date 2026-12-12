#!/usr/bin/env python3
"""Audit CLOSED D original rear CDR, bag messages and decision-source coverage."""
import argparse,hashlib,json,struct
from pathlib import Path
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from s4_failure_forensics import messages
from edgenode_dynamic_overtake.raw_cloud_transport import source_stamp
from s4_d_cas_evidence import read_source

def digest_message(message):
    fields=[(f.name,f.offset,f.datatype,f.count) for f in message.fields]
    metadata=[message.header.stamp.sec,message.header.stamp.nanosec,message.header.frame_id,message.height,message.width,fields,message.is_bigendian,message.point_step,message.row_step,message.is_dense]
    return hashlib.sha256(json.dumps(metadata,separators=(',',':')).encode()+bytes(message.data)).hexdigest()

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('trial',type=Path);p.add_argument('--tag',required=True);a=p.parse_args();directory=a.trial.resolve();out=directory/('raw-cdr-source-audit-'+a.tag+'.json');assert not out.exists()
    summary=json.loads((directory/'summary.json').read_text());assert summary['rosbag_exit_code']==0 and summary['rosbag_metadata_present']
    archive=directory/'ray-source-archive';manifest=json.loads((archive/'manifest.json').read_text());sources={};errors=[]
    for record in manifest['raw_cloud_cdr_files']:
        data=read_source(archive,manifest,record);ns=record['source_ns']
        if len(data)!=record['bytes'] or hashlib.sha256(data).hexdigest()!=record['sha256'] or source_stamp(data)!=ns:errors.append(dict(source_ns=ns,reason='ORIGINAL_CDR_INTEGRITY'));continue
        cloud=deserialize_message(data,PointCloud2)
        if cloud.header.frame_id!='d_roof_lidar':errors.append(dict(source_ns=ns,reason='FIXED_FRAME_CHANGED'))
        sources[ns]=dict(sha256=record['sha256'],message_digest=digest_message(cloud))
    pointers=set();matched_bag_sources=set();bag_only=set()
    for topic,ns,message in messages(directory,['/dynamic_overtake/rear_raw_cloud','/lidar_rear/points'],0,2**63-1):
        if topic.endswith('rear_raw_cloud'):
            ref=json.loads(message.data);pointers.add(ref['source_ns']);saved=sources.get(ref['source_ns'])
            if saved is None or saved['sha256']!=ref['sha256']:errors.append(dict(source_ns=ref['source_ns'],reason='POINTER_ORIGINAL_CDR_NOT_PRESERVED'))
        else:
            source=message.header.stamp.sec*10**9+message.header.stamp.nanosec;saved=sources.get(source)
            if saved is None:bag_only.add(source)
            elif saved['message_digest']!=digest_message(message):errors.append(dict(source_ns=source,reason='BAG_AND_ORIGINAL_CDR_FIELDS_DIFFER'))
            else:matched_bag_sources.add(source)
    first=summary['drive_started_ros_ns']-600_000_000;last=summary['supervisor_stop_requested_ros_ns']+600_000_000;decision_sources=set()
    main_sources={};main_pointers=set();main_matches=set()
    for record in manifest.get('main_raw_cloud_cdr_files',[]):
        data=read_source(archive,manifest,record);source=record['source_ns']
        if len(data)!=record['bytes'] or hashlib.sha256(data).hexdigest()!=record['sha256'] or source_stamp(data)!=source:
            errors.append(dict(source_ns=source,reason='MAIN_ORIGINAL_CDR_INTEGRITY'));continue
        cloud=deserialize_message(data,PointCloud2)
        if cloud.header.frame_id!='/map':errors.append(dict(source_ns=source,reason='FIXED_MAIN_FRAME_CHANGED'))
        main_sources[source]=dict(sha256=record['sha256'],message_digest=digest_message(cloud))
    for topic,ns,message in messages(directory,['/dynamic_overtake/paired_main_raw_cloud','/lidar/points'],0,2**63-1):
        if topic.endswith('paired_main_raw_cloud'):
            ref=json.loads(message.data);source=ref['source_ns'];main_pointers.add(source);saved=main_sources.get(source)
            if saved is None or saved['sha256']!=ref['sha256']:errors.append(dict(source_ns=source,reason='MAIN_POINTER_ORIGINAL_CDR_NOT_PRESERVED'))
        else:
            source=message.header.stamp.sec*10**9+message.header.stamp.nanosec;saved=main_sources.get(source)
            if saved is not None:
                if saved['message_digest']!=digest_message(message):errors.append(dict(source_ns=source,reason='MAIN_BAG_AND_ORIGINAL_CDR_FIELDS_DIFFER'))
                else:main_matches.add(source)
    for record in manifest['files']:
        if not Path(record['path']).name.startswith('roof-'):continue
        ns=record['source_ns']
        if first<=ns<=last:
            decision_sources.add(ns)
            if ns not in sources:errors.append(dict(source_ns=ns,reason='DECISION_RAY_ORIGINAL_CDR_NOT_PRESERVED'))
    result=dict(scope='CLOSED_BAG_ORIGINAL_CDR_BYTES_SOURCE_CLOCKS_AND_ALL_POTENTIAL_DECISION_RAYS_NO_TRUTH',original_cdr_sources_verified=len(sources),bag_pointer_sources=len(pointers),bag_and_cdr_exact_message_field_matches=len(matched_bag_sources),bag_only_original_sources=len(bag_only),potential_decision_roof_ray_sources=len(decision_sources),errors=errors,success=bool(len(sources)>=30 and len(decision_sources)>=10 and not errors))
    result.update(original_main_cdr_sources_verified=len(main_sources),coordinated_main_pointer_sources=len(main_pointers),main_bag_exact_field_matches=len(main_matches))
    out.write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2));return 0 if result['success'] else 1
if __name__=='__main__':raise SystemExit(main())
