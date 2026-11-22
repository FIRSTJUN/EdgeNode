#!/usr/bin/env python3
"""Recover an exact-time reference image/TF and real path from archived captures.

Recorded TF is loaded into an offline buffer; nothing is replayed into ROS.
"""
import argparse
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np


def recorded_path(rows,stamp_ns,max_delta_ns=100000000):
    def consistent(row):
        header=row['data'].get('header',{});stamp=header.get('stamp',{})
        ns=stamp.get('sec',0)*10**9+stamp.get('nanosec',0)
        poses=row['data'].get('poses',[])
        return type(row.get('source_stamp_ns')) is int and ns==row['source_stamp_ns'] and len(poses)>=2 and all(
            p.get('header',{}).get('frame_id','').lstrip('/') in ('','map') for p in poses)
    candidates=[r for r in rows if r['topic']=='/planning/local_path' and r.get('source_stamp_ns',0)>0
        and r['data'].get('header',{}).get('frame_id','').lstrip('/')=='map'
        and consistent(r)
        and abs(r['source_stamp_ns']-stamp_ns)<=max_delta_ns]
    if not candidates:return None
    chosen=min(candidates,key=lambda r:abs(r['source_stamp_ns']-stamp_ns))
    return dict(source_topic=chosen['topic'],source_stamp_ns=chosen['source_stamp_ns'],
        image_delta_ns=chosen['source_stamp_ns']-stamp_ns,data=chosen['data'],historical_record=True)


def main():
    p=argparse.ArgumentParser();p.add_argument('--capture-dir',required=True);p.add_argument('--output',required=True);a=p.parse_args()
    root=Path(a.capture_dir);out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
    source=root/'events.jsonl';rows=[json.loads(x) for x in source.read_text().splitlines()]
    import rclpy
    from rclpy.time import Time
    from rclpy.duration import Duration
    from tf2_ros import Buffer
    from geometry_msgs.msg import TransformStamped
    from rosidl_runtime_py.set_message import set_message_fields
    from edgenode_perception.lidar_transform import canonical_frame,transform_matrix
    rclpy.init(args=[]);buffer=Buffer(cache_time=Duration(seconds=60.))
    attempts=[];selected=None
    try:
        for row in rows:
            if row['topic'] not in ('/tf','/tf_static'):continue
            for raw in row['data']['transforms']:
                t=TransformStamped();set_message_fields(t,raw)
                t.header.frame_id=canonical_frame(t.header.frame_id);t.child_frame_id=canonical_frame(t.child_frame_id)
                transform_matrix(t,t.header.frame_id,t.child_frame_id)
                if row['topic']=='/tf_static':buffer.set_transform_static(t,'archived_capture')
                else:buffer.set_transform(t,'archived_capture')
        for row in rows:
            if row['topic']!='/camera/image/compressed' or not row['data'].get('capture_file'):continue
            stamp=row['source_stamp_ns']
            try:
                if type(stamp) is not int or stamp<=0:raise ValueError('INVALID_IMAGE_STAMP')
                query=Time(nanoseconds=stamp)
                mb=buffer.lookup_transform('map','base_link',query)
                bc=buffer.lookup_transform('base_link',canonical_frame(row['frame_id']),query)
                raw=(root/row['data']['capture_file']).read_bytes();image=cv2.imdecode(np.frombuffer(raw,np.uint8),1)
                if image is None:raise ValueError('INVALID_IMAGE_BYTES')
                selected=dict(row=row,raw=raw,image=image,
                    T_map_base_at_image=transform_matrix(mb,'map','base_link').tolist(),
                    T_base_camera_body_at_image=transform_matrix(bc,'base_link',canonical_frame(row['frame_id'])).tolist())
                attempts.append(dict(stamp_ns=stamp,status='SELECTED'));break
            except Exception as exc:attempts.append(dict(stamp_ns=stamp,status='UNKNOWN',reason=str(exc)))
    finally:rclpy.shutdown()
    (out/'selection_attempts.json').write_text(json.dumps(attempts,indent=2))
    if selected is None:raise SystemExit('NO_RECORDED_IMAGE_WITH_EXACT_TIME_TF')
    row=selected['row'];sha=hashlib.sha256(selected['raw']).hexdigest();h,w=selected['image'].shape[:2]
    (out/'reference_camera.jpg').write_bytes(selected['raw'])
    path=recorded_path(rows,row['source_stamp_ns'])
    if path is not None:(out/'recorded_local_path.json').write_text(json.dumps(path,indent=2))
    bundle=dict(schema=1,status='RECORDED_IMAGE_AND_TF_NOT_CALIBRATION',historical_record=True,
        reference_image='reference_camera.jpg',reference_image_sha256=sha,reference_stamp_ns=row['source_stamp_ns'],
        image_size=[w,h],image_frame=row['frame_id'],base_frame='base_link',map_frame='map',
        T_map_base_at_image=selected['T_map_base_at_image'],T_base_camera_body_at_image=selected['T_base_camera_body_at_image'],
        optical_transform_verified=False,morai_map_registration_verified=False,calibration_verified=False,
        recorded_local_path_available=path is not None,
        path_stamp_ns=None if path is None else path['source_stamp_ns'],
        path_image_delta_ns=None if path is None else path['image_delta_ns'],
        source_events_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),source_capture_file=row['data']['capture_file'])
    (out/'bundle.json').write_text(json.dumps(bundle,indent=2,allow_nan=False))
    labels=dict(reference_image_sha256=sha,reference_stamp_ns=row['source_stamp_ns'],points=[])
    (out/'correspondences.json').write_text(json.dumps(labels,indent=2))
    (out/'registration.json').write_text(json.dumps(dict(verified=False,vertical_alignment_verified=False,
        independent_of_camera_model=False,source_crs='EPSG:32652',target_frame='map',
        reference_image_sha256=sha,reference_stamp_ns=row['source_stamp_ns'],catalogue_sha256=None,
        evidence_id=None,T_map_source=None,registration_uncertainty_m=None),indent=2))
    print(json.dumps(bundle,indent=2))


if __name__=='__main__':main()
