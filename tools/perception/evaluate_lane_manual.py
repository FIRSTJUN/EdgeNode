#!/usr/bin/env python3
"""Evaluate authored pixel labels; never equate output counts with accuracy."""
import argparse,importlib.util,json,sys,hashlib
from pathlib import Path
import cv2
import numpy as np
from edgenode_perception.lane_pipeline import LanePipeline

def main():
 p=argparse.ArgumentParser();p.add_argument('--labels',required=True);p.add_argument('--baseline',required=True);p.add_argument('--output',required=True);a=p.parse_args()
 base=Path(a.baseline)/'edgenode_perception';spec=importlib.util.spec_from_file_location('manual_before',base/'__init__.py',submodule_search_locations=[str(base)]);mod=importlib.util.module_from_spec(spec);sys.modules['manual_before']=mod;spec.loader.exec_module(mod)
 from manual_before.lane_pipeline import LanePipeline as Before
 labels=json.loads(Path(a.labels).read_text());out=Path(a.output);out.mkdir(exist_ok=False,parents=True);rows=[]
 totals={name:dict(tp=0,fp=0,fn=0,errors=[]) for name in ['before','after']}
 for i,label in enumerate(labels['frames']):
  f=Path(label['path']);data=f.read_bytes();im=cv2.imdecode(np.frombuffer(data,np.uint8),1);row=dict(path=str(f),sha256=hashlib.sha256(data).hexdigest(),scene=label['scene'],results={})
  for name,cls in [('before',Before),('after',LanePipeline)]:
   pipe=cls();r,debug=pipe.process(im,True);mask=pipe.make_lane_mask(im);counts=dict(tp=0,fp=0,fn=0,errors=[]);points=[]
   for side in ['left','right']:
    boundary=r[side]
    for x,y in label.get(side,[]):
     pred=None if boundary is None or not boundary['support_y_px'][0]<=y<=boundary['support_y_px'][1] else float(np.polyval(boundary['polynomial_x_of_y_px'],y))
     error=None if pred is None else abs(pred-x)
     if pred is None:counts['fn']+=1
     elif error<=labels['tolerance_px']:counts['tp']+=1;counts['errors'].append(error)
     else:counts['fp']+=1;counts['fn']+=1
     mask_hit=bool(np.any(mask[max(0,y-1):y+2,max(0,x-3):x+4]))
     candidate_hit=any(c.low<=y<=c.high and abs(float(np.polyval(c.fit,y))-x)<=labels['tolerance_px'] for c in pipe.tracker.debug.get('candidates',[]))
     points.append(dict(side=side,label=[x,y],prediction_x=pred,error_px=error,legacy_mask_hit=mask_hit,filtered_candidate_hit=candidate_hit))
     cv2.circle(debug,(x,y),4,(255,0,255),1)
   row['results'][name]=dict(counts=counts,points=points,report=r)
   for k in ['tp','fp','fn']:totals[name][k]+=counts[k]
   totals[name]['errors']+=counts['errors']
   cv2.imwrite(str(out/f'{i:02d}_{name}.jpg'),debug)
  rows.append(row)
 for v in totals.values():
  v['precision']=v['tp']/max(1,v['tp']+v['fp']);v['recall']=v['tp']/max(1,v['tp']+v['fn']);v['matched_mae_px']=float(np.mean(v.pop('errors'))) if v['tp'] else None
 summary=dict(label_author=labels['author'],human_reviewed=labels['human_reviewed'],frames=len(rows),tolerance_px=labels['tolerance_px'],scope='ANNOTATED_POINT_SAMPLES_ONLY_NOT_WHOLE_IMAGE_OR_LANE_SEMANTICS',profiles=totals)
 (out/'frames.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows));(out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
