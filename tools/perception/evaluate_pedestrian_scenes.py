#!/usr/bin/env python3
"""Evaluate hash-bound manual labels. Offline only; never creates ground truth."""
import argparse
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
from edgenode_perception.scene_metrics import detection_metrics
from edgenode_perception.person_postprocess import suppress_duplicates


def evaluate(labels_path,model_path,output):
    manifest=json.loads(labels_path.read_text())
    if manifest.get('schema')!=1 or not manifest.get('annotation_protocol'):
        raise ValueError('LABEL_MANIFEST_INVALID')
    root=(labels_path.parent/manifest['capture_root']).resolve()
    truths=manifest['frames']
    if not truths:raise ValueError('NO_MANUAL_LABELS')
    if not model_path.is_file():raise ValueError('LOCAL_PERSON_MODEL_MISSING')
    import torch
    torch.set_num_threads(1)
    from ultralytics import YOLO
    model=YOLO(str(model_path))
    if model.task!='detect' or model.names.get(0)!='person':raise ValueError('PERSON_MODEL_INVALID')
    predictions={}
    for truth in truths:
        source=root/truth['frame_id'];raw=source.read_bytes()
        if hashlib.sha256(raw).hexdigest()!=truth['image_sha256']:raise ValueError('LABELED_IMAGE_HASH_MISMATCH')
        image=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR)
        if image is None or list(image.shape[1::-1])!=truth['image_size']:raise ValueError('LABEL_IMAGE_SIZE_MISMATCH')
        for box in truth['boxes']:
            a,b,c,d=box['box_xyxy']
            if not 0<=a<c<=image.shape[1] or not 0<=b<d<=image.shape[0]:raise ValueError('LABEL_OUTSIDE_IMAGE')
        result=model.predict(image,classes=[0],conf=.20,device='cpu',verbose=False,save=False)[0]
        predictions[truth['frame_id']]=[dict(class_id=0,class_name='person',box_xyxy=b,confidence=c)
            for b,c in zip(result.boxes.xyxy.tolist(),result.boxes.conf.tolist())]
    grid=[]
    for confidence in (.25,.35,.40,.50):
        for nms in (0.,.3,.5,.7):
            filtered={key:suppress_duplicates([d for d in value if d['confidence']>=confidence],nms)[0] for key,value in predictions.items()}
            metrics=detection_metrics(truths,filtered,.5)
            grid.append(dict(confidence=confidence,post_nms_iou=nms,**metrics))
    output.mkdir(parents=True,exist_ok=False)
    report=dict(schema=1,scope=manifest['scenario'],annotation_protocol=manifest['annotation_protocol'],
                label_uncertainty_px=manifest.get('label_uncertainty_px'),frames=len(truths),
                labels_sha256=hashlib.sha256(labels_path.read_bytes()).hexdigest(),
                model_sha256=hashlib.sha256(model_path.read_bytes()).hexdigest(),grid=grid,
                distance_accuracy_status='UNVERIFIED_NO_COMMON_REFERENCE_POINT',
                velocity_accuracy_status='UNVERIFIED_NO_MEASURED_MOVING_REFERENCE',
                ttc_accuracy_status='UNVERIFIED_NO_MEASURED_COLLISION_REFERENCE',
                calibration_approved=False,actuation_enabled=False)
    (output/'metrics.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    (output/'predictions.json').write_text(json.dumps(predictions,indent=2,allow_nan=False)+'\n')
    print(json.dumps([x for x in grid if x['post_nms_iou'] in (0.,.5)],indent=2))
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--labels',type=Path,required=True)
    parser.add_argument('--model',type=Path,default=Path('/workspace/yolo26n.pt'))
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();evaluate(args.labels,args.model,args.output)


if __name__=='__main__':main()
