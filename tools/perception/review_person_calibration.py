#!/usr/bin/env python3
"""Offline review of original sensor captures and cached person boxes. No publishers.

Projection uses the saved calibration candidate, never marks it verified. Metrics
without validated 2D/3D labels describe consistency, not accuracy or recall.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics
from types import SimpleNamespace
import cv2
import numpy as np
from edgenode_perception.person_fusion import box_iou, ground_clusters, validate_calibration, associate_clusters
from edgenode_perception.person_postprocess import suppress_duplicates
from edgenode_perception.lidar_transform import canonical_frame, validate_cloud, rigid_points, transform_matrix


def stats(values):
    return dict(count=len(values), minimum=min(values), median=statistics.median(values), maximum=max(values)) if values else None


def cloud_capture(path):
    with np.load(path, allow_pickle=False) as archive:
        raw = archive['data'].copy()
        metadata = json.loads(str(archive['metadata']))
    fields = [SimpleNamespace(**field) for field in metadata['fields']]
    cloud = SimpleNamespace(width=metadata['width'],height=metadata['height'],point_step=metadata['point_step'],
                            row_step=metadata['row_step'],fields=fields,data=raw)
    validate_cloud(cloud)
    xyz = {f.name: f for f in fields}
    endian = '>' if metadata['bigendian'] else '<'
    dtype = np.dtype(dict(names=['x','y','z'], formats=[endian+('f4' if xyz[n].datatype == 7 else 'f8') for n in ('x','y','z')],
                          offsets=[xyz[n].offset for n in ('x','y','z')],itemsize=cloud.point_step))
    points = np.ndarray((cloud.height,cloud.width),dtype=dtype,buffer=raw,strides=(cloud.row_step,cloud.point_step))
    return np.column_stack([points[n].ravel() for n in ('x','y','z')]), metadata


def comparison(frames, confidences=(.35,.4,.45,.5), thresholds=(0.,.3,.5,.7)):
    table = []
    for confidence in confidences:
        for threshold in thresholds:
            counts, duplicate_frames, removed = [], 0, 0
            for frame in frames:
                raw = [d for d in frame['detections'] if d['confidence'] >= confidence]
                duplicate_frames += any(box_iou(a['box_xyxy'],b['box_xyxy'])>.5 for i,a in enumerate(raw) for b in raw[i+1:])
                kept, suppressed = suppress_duplicates(raw,threshold)
                removed += len(suppressed)
                counts.append(len(kept))
            table.append(dict(confidence=confidence,post_nms_iou=threshold,frames=len(frames),
                              count_distribution={str(k):counts.count(k) for k in sorted(set(counts))},
                              frames_with_raw_iou_over_half=duplicate_frames,suppressed=removed,
                              precision=None,recall=None))
    return table


def temporal_stability(frames, threshold=.5):
    previous, ious, shifts, misses = [], [], [], 0
    for frame in frames:
        boxes,_=suppress_duplicates(frame['detections'],threshold)
        unused=set(range(len(previous)))
        for box in boxes:
            candidates=[(box_iou(box['box_xyxy'],previous[i]['box_xyxy']),i) for i in unused]
            if candidates and max(candidates)[0]>.3:
                overlap,index=max(candidates);unused.remove(index)
                a,b=box['box_xyxy'],previous[index]['box_xyxy']
                ious.append(overlap);shifts.append(math.hypot((a[0]+a[2]-b[0]-b[2])/2,(a[1]+a[3]-b[1]-b[3])/2))
        misses += len(unused)
        previous = boxes
    return dict(consecutive_matched_iou=stats(ious),center_shift_pixels=stats(shifts),
                unmatched_previous_boxes=misses,interpretation='temporal consistency only, not labeled accuracy')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture-dir',type=Path,required=True)
    parser.add_argument('--old-record',type=Path,required=True)
    parser.add_argument('--calibration',type=Path,required=True)
    parser.add_argument('--model',type=Path,default=Path('/workspace/yolo26n.pt'))
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    old=[json.loads(x) for x in args.old_record.read_text().splitlines()]
    old_frames=list({e['data']['source_stamp_ns']:e['data'] for e in old if e['topic'].endswith('/detections')
                     and e['data'].get('status') in ('OK','NO_DETECTIONS')}.values())
    old_frames.sort(key=lambda d:d['source_stamp_ns'])
    report=dict(old_record=str(args.old_record),old_frames=len(old_frames),old_comparison=comparison(old_frames),
                old_temporal=temporal_stability(old_frames),precision=None,recall=None,
                calibration_verified=False,mode='OFFLINE_SHADOW_REVIEW',actuation_enabled=False)
    rows=[json.loads(x) for x in (args.capture_dir/'events.jsonl').read_text().splitlines()]
    infos=[e['data'] for e in rows if e['topic']=='/camera/image/compressed/info']
    report['camera_info']=dict(received=len(infos),zero_intrinsics=sum(d['width']==0 or d['height']==0 or d['k'][0]==0 or d['k'][4]==0 for d in infos))
    images=[e for e in rows if e['topic']=='/camera/image/compressed' and e['data'].get('capture_file')]
    clouds=[e for e in rows if e['topic']=='/lidar/points' and e['data'].get('capture_file')]
    calibration=json.loads(args.calibration.read_text());intrinsic,optical=validate_calibration(calibration)
    import torch
    torch.set_num_threads(1)
    from ultralytics import YOLO
    model=YOLO(str(args.model))
    report.update(model_sha256=hashlib.sha256(args.model.read_bytes()).hexdigest(),model_end2end=bool(model.model.end2end))
    frames=[]
    for item in images:
        raw=(args.capture_dir/item['data']['capture_file']).read_bytes()
        frame=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR)
        result=model.predict(frame,classes=[0],conf=.20,device='cpu',verbose=False,save=False)[0]
        boxes=[dict(class_id=0,class_name='person',box_xyxy=b,confidence=c) for b,c in zip(result.boxes.xyxy.tolist(),result.boxes.conf.tolist())]
        frames.append(dict(source_stamp_s=item['source_stamp_s'],capture_file=item['data']['capture_file'],detections=boxes))
    (args.output/'replayed_detections.jsonl').write_text(''.join(json.dumps(d)+'\n' for d in frames))
    report['new_frames']=len(frames)
    report['new_comparison']=comparison(frames,confidences=(.20,.25,.35,.40,.50))
    report['new_temporal']=temporal_stability([dict(d,detections=[b for b in d['detections'] if b['confidence']>=.35]) for d in frames])
    # Original TF is replayed only in a buffer, never published into ROS.
    import rclpy
    from rclpy.time import Time
    from rclpy.duration import Duration
    from tf2_ros import Buffer
    from geometry_msgs.msg import TransformStamped
    from rosidl_runtime_py.set_message import set_message_fields
    rclpy.init()
    buffer=Buffer(cache_time=Duration(seconds=60.))
    for item in rows:
        if item['topic'] in ('/tf','/tf_static'):
            for raw in item['data']['transforms']:
                t=TransformStamped();set_message_fields(t,raw)
                t.header.frame_id=canonical_frame(t.header.frame_id);t.child_frame_id=canonical_frame(t.child_frame_id)
                transform_matrix(t,t.header.frame_id,t.child_frame_id)
                if item['topic']=='/tf_static':buffer.set_transform_static(t,'recorded_tf')
                else:buffer.set_transform(t,'recorded_tf')
    projections=[]
    rendered=0
    object_events=[e for e in rows if e['topic']=='/object_status']
    for index,(image,detected) in enumerate(zip(images,frames)):
        if not clouds:break
        cloud=min(clouds,key=lambda e:abs(e['source_stamp_s']-image['source_stamp_s']))
        delta=cloud['source_stamp_s']-image['source_stamp_s']
        if abs(delta)>.1:
            projections.append(dict(image_file=image['data']['capture_file'],error='CAMERA_LIDAR_UNSYNCHRONIZED',stamp_delta_s=delta,calibration_verified=False))
            continue
        try:
            points,metadata=cloud_capture(args.capture_dir/cloud['data']['capture_file'])
            source=canonical_frame(metadata['header']['frame_id'])
            cs=metadata['header']['stamp'];ct=Time(seconds=cs['sec'],nanoseconds=cs['nanosec'])
            # Require original integer nanoseconds; never round a float header for TF.
            it=Time(nanoseconds=image['source_stamp_ns'])
            base_tf=buffer.lookup_transform('base_link',source,ct)
            _,base=rigid_points(points,transform_matrix(base_tf,'base_link',source))
            camera_tf=buffer.lookup_transform_full(canonical_frame(calibration['camera_frame']),it,'base_link',ct,'map')
            matrix=transform_matrix(camera_tf,calibration['camera_frame'],'base_link')
            projection=np.eye(4);projection[:3]=optical@matrix[:3]
            optical_points=base@projection[:3,:3].T+projection[:3,3]
            uvw=optical_points@intrinsic.T
            valid=optical_points[:,2]>.1
            uv=np.zeros((len(base),2));uv[valid]=uvw[valid,:2]/uvw[valid,2:3]
            raw=(args.capture_dir/image['data']['capture_file']).read_bytes();frame=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR)
            h,w=frame.shape[:2]
            if [w,h]!=[calibration['image_width'],calibration['image_height']]:raise ValueError('CALIBRATION_IMAGE_SIZE_MISMATCH')
            valid &= (uv[:,0]>=0)&(uv[:,0]<w)&(uv[:,1]>=0)&(uv[:,1]<h)
            objects,ground=ground_clusters(base)
            boxes=[b for b in detected['detections'] if b['confidence']>=.35];kept,suppressed=suppress_duplicates(boxes,.5)
            matches,projected=associate_clusters(objects,kept,projection,intrinsic)
            support=[]
            for box in kept:
                a,b,c,d=box['box_xyxy'];mask=valid&(uv[:,0]>=a)&(uv[:,0]<=c)&(uv[:,1]>=b)&(uv[:,1]<=d)
                support.append(dict(box=box,pixel_support=int(mask.sum()),optical_depth_m=stats(optical_points[mask,2].tolist())))
            reference_proxies=[]
            if object_events and matches:
                event=min(object_events,key=lambda e:abs(e['source_stamp_s']-cloud['source_stamp_s']))
                if abs(event['source_stamp_s']-cloud['source_stamp_s'])<=.1:
                    base_from_map=transform_matrix(buffer.lookup_transform('base_link','map',ct),'base_link','map')
                    anchors=[]
                    for obj in event['data']['pedestrian_list']:
                        pos=obj['position'];q=base_from_map@np.array([pos['x'],pos['y'],pos['z'],1.])
                        anchors.append((obj,q[:3]))
                    for match in matches:
                        center=np.asarray(objects[match['cluster_index']]['center'])
                        if anchors:
                            obj,anchor=min(anchors,key=lambda a:np.linalg.norm(center[:2]-a[1][:2]))
                            reference_proxies.append(dict(object_id=obj['unique_id'],native_frame=event.get('frame_id'),
                                candidate_centroid_body_m=center.tolist(),reference_anchor_body_m=anchor.tolist(),
                                candidate_range_m=float(np.linalg.norm(center[:2])),anchor_range_m=float(np.linalg.norm(anchor[:2])),
                                planar_range_difference_m=float(np.linalg.norm(center[:2])-np.linalg.norm(anchor[:2])),
                                centroid_anchor_difference_m=float(np.linalg.norm(center[:2]-anchor[:2])),
                                valid_accuracy_metric=False,reason='ObjectInfo-as-map and common reference point not independently validated'))
            projections.append(dict(reference_proxies=reference_proxies,image_file=image['data']['capture_file'],cloud_file=cloud['data']['capture_file'],stamp_delta_s=delta,
                                     ground=ground,matches=matches,boxes=kept,point_support=support,
                                     candidate_ranges_m=[math.hypot(*objects[m['cluster_index']]['center'][:2]) for m in matches],
                                     calibration_verified=False))
            if rendered<3:
                rendered+=1
                full=frame.copy();above=frame.copy()
                ground_mask=np.zeros(len(base),dtype=bool)
                if ground['status']=='PLANE_ESTIMATED':ground_mask=base@np.array(ground['normal'])+ground['offset_m']>.14
                for j in np.flatnonzero(valid)[::2]:
                    u,v=map(int,uv[j]);depth=float(optical_points[j,2]);color=(int(min(255,depth*7)),int(max(0,255-depth*5)),255)
                    cv2.circle(full,(u,v),1,color,-1)
                    if ground_mask[j]:cv2.circle(above,(u,v),2,color,-1)
                for box in kept:
                    a,b,c,d=map(int,box['box_xyxy']);cv2.rectangle(above,(a,b),(c,d),(0,255,0),1)
                for rectangle in projected:
                    if rectangle is not None:
                        a,b,c,d=[int(max(-10000,min(10000,x))) for x in rectangle];cv2.rectangle(above,(a,b),(c,d),(0,165,255),1)
                for canvas in (full,above):cv2.putText(canvas,'UNVERIFIED CALIBRATION CANDIDATE',(8,22),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,0,255),1)
                cv2.imwrite(str(args.output/f'projection_full_{rendered:02d}.png'),full)
                cv2.imwrite(str(args.output/f'projection_people_{rendered:02d}.png'),above)
                cv2.imwrite(str(args.output/f'projection_zoom_{rendered:02d}.png'),cv2.resize(above[145:255,255:360],(420,440),interpolation=cv2.INTER_NEAREST))
        except Exception as exc:
            projections.append(dict(image_file=image['data']['capture_file'],error=str(exc),calibration_verified=False))
    rclpy.try_shutdown()
    report['projections']=projections
    report['distance_error_status']='UNVERIFIED_NO_COMMON_REFERENCE_POINT_LABELS'
    (args.output/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:report[k] for k in ('old_frames','camera_info','new_frames','distance_error_status')},indent=2))


if __name__=='__main__':main()
