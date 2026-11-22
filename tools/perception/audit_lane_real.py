#!/usr/bin/env python3
"""Audit immutable replay reports and create a human semantic review queue."""
import argparse
import hashlib
import json
from collections import Counter
from pathlib import Path
import cv2
import numpy as np


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--sequence',required=True); ap.add_argument('--scenes',required=True)
    ap.add_argument('--output',required=True); args=ap.parse_args()
    out=Path(args.output); out.mkdir(parents=True,exist_ok=False)
    blocked=[]; reviews=[]; counts=Counter(); times=[]
    for group,source in [('sequence',args.sequence),('scenes',args.scenes)]:
        for index,line in enumerate(Path(source).read_text().splitlines()):
            row=json.loads(line); r=row['results']['after']; ref=r['lane_reference']
            counts[group+'/'+ref['state']]+=1
            if group=='sequence':times.append(r['processing_ms'])
            path=Path(row['image_path'])
            if not path.exists():path=Path(row['image_path'].replace('/workspace/','/home/han/EdgeNode/'))
            if hashlib.sha256(path.read_bytes()).hexdigest()!=row['sha256']:raise ValueError('IMAGE_HASH_MISMATCH')
            single=sum(r[s] is not None for s in ('left','right'))==1
            if group=='sequence' and single:
                width=ref['width']; chosen=ref.get('reference'); side=None if chosen is None else chosen['side']
                selected=None if chosen is None else chosen['selection_evidence']
                blocked.append(dict(index=index,image=str(path),sha256=row['sha256'],reason=ref['reason'],
                    reference=selected,width=width,
                    checks=dict(reference_confidence_insufficient=chosen is None,
                        valid_width_history_missing=width['status'] not in ('VALID','HELD_CHANGE'),
                        edlines_geometry_mismatch=any('INSUFFICIENT_EDLINES_EVIDENCE' in c['reasons'] for c in ref['reference_candidates']),
                        curb_suspicion=any(c['nonroad_suspected'] for c in ref['reference_candidates']),
                        observation_support_insufficient=any('SHORT_OBSERVATION' in c['reasons'] or 'SHORT_EDLINES_SUPPORT' in c['reasons'] for c in ref['reference_candidates']),
                        width_expired=width['status']=='EXPIRED',
                        normal_reproduction_rejected=side is not None and side not in width.get('normal_offset_reference_sides',[])),
                    lane_width_validation=r['lane_width_validation'],
                    required_evidence='Verified camera/plane plus independent opposite-boundary labels; do not relax 0.15 reproduction ratio'))
            if group=='scenes' or single:
                key=f'{group}_{index:04d}'; im=cv2.imread(str(path))
                for s,color in [('left',(255,120,0)),('right',(0,220,0))]:
                    if r[s]:cv2.polylines(im,[np.rint(r[s]['points_px']).astype(np.int32)],False,color,2)
                cv2.putText(im,key+' SEMANTIC UNKNOWN',(8,25),cv2.FONT_HERSHEY_SIMPLEX,.55,(0,0,255),1)
                cv2.imwrite(str(out/(key+'.jpg')),im)
                reviews.append(dict(id=key,index=index,group=group,image=str(path),sha256=row['sha256'],
                    overlay=key+'.jpg',detector_state=ref['state'],reason=ref['reason'],
                    candidates=ref['reference_candidates'],
                    labels=dict(left_actual_lane='UNKNOWN',right_actual_lane='UNKNOWN',curve='UNKNOWN',
                        occlusion='UNKNOWN',road_text='UNKNOWN',curb='UNKNOWN'),
                    boundary_truth_px=None,virtual_error_px=None,reviewer=None))
    (out/'blocked_frames.json').write_text(json.dumps(blocked,indent=2,allow_nan=False))
    (out/'review_queue.json').write_text(json.dumps(reviews,indent=2,allow_nan=False))
    summary=dict(counts=dict(counts),blocked_single_frames=len(blocked),
        reasons=dict(Counter(x['reason'] for x in blocked)),real_semantic_accuracy='UNKNOWN',
        real_virtual_success_count=counts['sequence/INFERRED_PAIR'],
        bev_distance_error_m=None,path_alignment_error_m=None,
        stored_replay_debug_ms_median=float(np.median(times)),stored_replay_debug_ms_p95=float(np.percentile(times,95)),
        timing_scope='Previously recorded sequential replay; excludes decoding, ROS and JPEG encoding')
    (out/'summary.json').write_text(json.dumps(summary,indent=2)); print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
