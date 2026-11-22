#!/usr/bin/env python3
"""Compare C-Track parameter baseline and K-City candidates on real saved images.

Detection rate/confidence are descriptive outputs, never accuracy without labels.
"""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import time
import cv2
import numpy as np
from edgenode_perception.lane_pipeline import LanePipeline,BASELINE,KCITY


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--images-root',required=True)
    p.add_argument('--output',required=True)
    args=p.parse_args()
    root=Path(args.images_root);out=Path(args.output);out.mkdir(parents=True,exist_ok=False)
    files=sorted(root.rglob('camera_*.bin'))
    if not files:files=sorted(root.glob('*.jpg'))+sorted(root.glob('*.png'))
    if not 0<len(files)<=1000:raise ValueError('EXPECTED_1_TO_1000_IMAGES')
    profiles=dict(ctrack_baseline=BASELINE,kcity_roi_candidate=KCITY,
                  kcity_transverse_experimental=dict(KCITY,suppress_transverse_marks=True))
    pipelines={k:LanePipeline(v) for k,v in profiles.items()}
    rows=[];previous_parent=None;hashes=[]
    for i,file in enumerate(files):
        if file.parent!=previous_parent:
            for pipeline in pipelines.values():pipeline.reset()
            previous_parent=file.parent
        data=file.read_bytes();digest=hashlib.sha256(data).hexdigest();hashes.append(digest)
        image=cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_COLOR)
        results={}
        for name,pipeline in pipelines.items():
            started=time.perf_counter()
            r,debug=pipeline.process(image,True)
            r['processing_ms']=(time.perf_counter()-started)*1000
            results[name]=r
            if i%max(1,len(files)//8)==0:
                cv2.imwrite(str(out/(f'{i:04d}_'+name+'.jpg')),debug)
        rows.append(dict(image_path=str(file.resolve()),image_sha256=digest,results=results))
    (out/'frames.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    summary=dict(source='REAL_SAVED_MORAI_KCITY_IMAGES',frames=len(files),
                 unique_image_hashes=len(set(hashes)),sequence_directories=len({str(f.parent) for f in files}),
                 scene_scope='STATIC_STRAIGHT_ROAD_WITH_PEDESTRIANS_AND_SIDE_HATCH_MARKINGS',
                 ground_truth_labels_available=False,precision=None,recall=None,
                 actual_center_error_m=None,metric_boundary_approved=False,actuation_enabled=False,
                 profiles={})
    for name,params in profiles.items():
        results=[r['results'][name] for r in rows]
        offsets=[r['center_error_px'] for r in results if r['center_error_px'] is not None]
        summary['profiles'][name]=dict(parameters=params,
            detection_modes=dict(Counter(r['detection_mode'] for r in results)),
            left_observed=sum(r['left'] is not None for r in results),
            right_observed=sum(r['right'] is not None for r in results),
            confidence_median=float(np.median([r['confidence'] for r in results])),
            center_offset_from_image_center_px_median=float(np.median(offsets)) if offsets else None,
            processing_ms_median=float(np.median([r['processing_ms'] for r in results])),
            false_positive_count=None,false_negative_count=None)
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
