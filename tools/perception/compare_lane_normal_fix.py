#!/usr/bin/env python3
"""Replay identical stored observations into independent before/after builders.

Only geometry is compared. Assigned 30Hz replay times are not capture stamps.
"""
import argparse
import hashlib
import importlib.util
import json
from collections import Counter
from pathlib import Path
import numpy as np
from edgenode_perception.lane_bev import GroundBEV
from edgenode_perception.lane_pipeline import KCITY
from edgenode_perception.lane_reference import LaneReferenceBuilder,reference_normal_profile


def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--manifest',required=True)
    ap.add_argument('--before',required=True); ap.add_argument('--output',required=True); a=ap.parse_args()
    out=Path(a.output); out.mkdir(parents=True,exist_ok=False)
    spec=importlib.util.spec_from_file_location('normal_before',a.before)
    old=importlib.util.module_from_spec(spec); spec.loader.exec_module(old)
    before=old.LaneReferenceBuilder(); after=LaneReferenceBuilder(); projector=GroundBEV()
    records=[]; blocked=[]; curves=[]
    for i,line in enumerate(Path(a.manifest).read_text().splitlines()):
        raw=json.loads(line); r=raw['results']['after']; path=Path(raw['image_path'])
        if hashlib.sha256(path.read_bytes()).hexdigest()!=raw['sha256']:raise ValueError('IMAGE_HASH_MISMATCH')
        kwargs=dict(timestamp_s=1+i/30,frame_id=None)
        b=before.update(r,projector,KCITY,i+1,**kwargs); c=after.update(r,projector,KCITY,i+1,**kwargs)
        record=dict(index=i,image_path=str(path),sha256=raw['sha256'],before=b,after=c)
        records.append(record)
        if b['state']=='SINGLE_REFERENCE':
            side=b['reference']['side']; opposite='right' if side=='left' else 'left'
            model=before.model; p=model['reference_curves'][side]; target=model['reference_curves'][opposite]
            offset,reason=old.normal_offset(p,model['profile'],-1 if side=='left' else 1)
            comparable=(offset['virtual'][:,0]>=target[0,0])&(offset['virtual'][:,0]<=target[-1,0])
            slope=np.gradient(p[:,1],p[:,0],edge_order=2)
            normals=np.column_stack((-slope,np.ones(len(p))))/np.sqrt(1+slope*slope)[:,None]
            horizontal=np.interp(model['profile'][:,0],model['reference_curves']['left'][:,0],model['reference_curves']['left'][:,1])-np.interp(model['profile'][:,0],model['reference_curves']['right'][:,0],model['reference_curves']['right'][:,1])
            details=dict(index=i,image_path=str(path),sha256=raw['sha256'],
                source_frame_index=model['frame'],age_frames=b['width']['age_frames'],
                units=b['width']['units'],bev_status=r['bev_status'],pixel_bev_mixing=False,
                before_error_ratio=b['width']['offset_reproduction_error_ratio'].get(side),
                before_offset_sample_count=len(offset['virtual']),before_comparable_count=int(comparable.sum()),
                before_median_forward_shift=float(np.median(offset['virtual'][:,0]-offset['reference'][:,0])),
                normal_unit_max_error=float(np.max(np.abs(np.linalg.norm(normals,axis=1)-1))),
                normal_tangent_max_dot=float(np.max(np.abs(normals[:,0]+normals[:,1]*slope))),
                normal_width_range=model['profile'][:,1][[int(np.argmin(model['profile'][:,1])),int(np.argmax(model['profile'][:,1]))]].tolist(),
                horizontal_width_range=[float(horizontal.min()),float(horizontal.max())],
                reference_support=p[[0,-1],0].tolist(),opposite_support=target[[0,-1],0].tolist(),
                after_error_ratio=c['width'].get('offset_reproduction_error_ratio',{}).get(side),
                after_normal_validation=c['width'].get('normal_offset_validation',{}).get(side),
                after_state=c['state'],after_reason=c['reason'],
                accuracy_status='UNKNOWN_NO_SUPPORTED_NORMAL_COMPARISON_OR_INDEPENDENT_LABELS')
            blocked.append(details)
    summary=dict(frames=len(records),source='STORED_RAW_OBSERVATIONS_SHA_VERIFIED_IMAGES',
        replay_clock='ASSIGNED_30HZ_NOT_CAPTURE_TIME',threshold_before=.15,threshold_after=.15,
        before_states=dict(Counter(r['before']['state'] for r in records)),
        after_states=dict(Counter(r['after']['state'] for r in records)),
        blocked_frames=len(blocked),all_blocked_have_zero_comparison_support=all(r['before_comparable_count']==0 for r in blocked),
        all_blocked_have_zero_reference_normal_intersections=all(r['after_normal_validation']['intersection_count']==0 for r in blocked),
        before_median_unsupported_error_ratio=float(np.median([r['before_error_ratio'] for r in blocked])),
        after_supported_error_ratio=None,real_metric_accuracy=None,actuation_enabled=False)
    (out/'frames.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in records))
    (out/'blocked_frames.json').write_text(json.dumps(blocked,indent=2,allow_nan=False))
    (out/'summary.json').write_text(json.dumps(summary,indent=2)); print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
