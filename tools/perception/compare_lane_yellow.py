#!/usr/bin/env python3
"""Replay exact manifests, preserving baseline implementation and sequence resets."""
import argparse
from collections import Counter
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import cv2
import numpy as np
from edgenode_perception.lane_pipeline import LanePipeline,KCITY

def main():
    p=argparse.ArgumentParser();p.add_argument('--manifest');p.add_argument('--images');p.add_argument('--baseline',required=True);p.add_argument('--output',required=True);a=p.parse_args()
    base=Path(a.baseline)/'edgenode_perception'
    spec=importlib.util.spec_from_file_location('lane_before',base/'__init__.py',submodule_search_locations=[str(base)])
    mod=importlib.util.module_from_spec(spec);sys.modules['lane_before']=mod;spec.loader.exec_module(mod)
    from lane_before.lane_pipeline import LanePipeline as Before,KCITY as Old
    files=[Path(json.loads(line)['image_path']) for line in Path(a.manifest).read_text().splitlines()] if a.manifest else sorted(Path(a.images).glob('camera_*.bin'))
    profiles={'before':Before(Old),'mask_only':LanePipeline(dict(KCITY,yellow_min_contrast=45.)), 'after':LanePipeline(KCITY)}
    out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
    rows=[];parent=None
    for i,f in enumerate(files):
        if f.parent!=parent:
            for pipe in profiles.values():pipe.reset()
            parent=f.parent
        data=f.read_bytes();im=cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_COLOR)
        results={}
        for name,pipe in profiles.items():
            r,debug=pipe.process(im,True);results[name]=r
            if i%max(1,len(files)//8)==0 or (name=='after' and r['detection_mode']!=results['before']['detection_mode']):
                cv2.imwrite(str(out/f'{i:04d}_{name}.jpg'),debug)
            if name=='before':
                # Inspect the exact same old mask with enhanced rejection logging.
                from edgenode_perception.lane_tracker import LaneTracker
                mask=pipe.make_lane_mask(im);rej=[]
                cand=LaneTracker.candidates(mask,dict(KCITY,yellow_mask_enabled=False).__getitem__,im,rej)
                r['diagnostic_rejections']=rej
                r['diagnostic_candidates']=[dict(base=c.base,yellow=c.yellow,quality=c.quality) for c in cand]
        rows.append(dict(path=str(f),sha256=hashlib.sha256(data).hexdigest(),results=results))
    (out/'frames.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    summary=dict(frames=len(rows),unique_hashes=len({r['sha256'] for r in rows}),ground_truth=False,accuracy=None,precision=None,recall=None,profiles={})
    for name in profiles:
        rs=[r['results'][name] for r in rows]
        summary['profiles'][name]=dict(modes=dict(Counter(r['detection_mode'] for r in rs)),left=sum(r['left'] is not None for r in rs),right=sum(r['right'] is not None for r in rs),confidence_median=float(np.median([r['confidence'] for r in rs])),rejections=dict(Counter(x['reason'] for r in rs for x in r.get('rejected_candidates',r.get('diagnostic_rejections',[])))))
    (out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
