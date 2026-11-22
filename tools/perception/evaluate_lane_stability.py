#!/usr/bin/env python3
"""Replay exact camera paths through snapshot/current code with separate states."""
import argparse,hashlib,importlib.util,json,sys,time
from collections import Counter
from pathlib import Path
import cv2
import numpy as np
from edgenode_perception.lane_pipeline import LanePipeline, KCITY

def main():
 p=argparse.ArgumentParser();p.add_argument('--manifest',required=True);p.add_argument('--baseline',required=True);p.add_argument('--output',required=True);p.add_argument('--improvements',action='store_true');p.add_argument('--independent-images',action='store_true');p.add_argument('--stage2',action='store_true');p.add_argument('--stage3',action='store_true');p.add_argument('--stage4',action='store_true');p.add_argument('--baseline-reference',action='store_true');p.add_argument('--calibration');p.add_argument('--image-frame');a=p.parse_args()
 base=Path(a.baseline)/'edgenode_perception';spec=importlib.util.spec_from_file_location('stability_before',base/'__init__.py',submodule_search_locations=[str(base)]);mod=importlib.util.module_from_spec(spec);sys.modules['stability_before']=mod;spec.loader.exec_module(mod)
 from stability_before.lane_pipeline import LanePipeline as Before,KCITY as BeforeKCITY
 files=[Path(json.loads(x)['image_path']) for x in Path(a.manifest).read_text().splitlines()];out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
 pipes=dict(before=Before(),after=LanePipeline(dict(KCITY,illumination_enabled=True,dynamic_roi_enabled=True)) if a.improvements else LanePipeline())
 if a.improvements:
  pipes['illumination_only']=LanePipeline(dict(KCITY,illumination_enabled=True))
  pipes['roi_only']=LanePipeline(dict(KCITY,dynamic_roi_enabled=True))
 if a.stage2:
  pipes=dict(before=Before(dict(BeforeKCITY,illumination_enabled=True,dynamic_roi_enabled=True)),
             after=LanePipeline(dict(KCITY,illumination_enabled=True,dynamic_roi_enabled=True,stabilization_enabled=True,bev_enabled=True,bev_debug_mosaic=True),calibration=a.calibration))
 if a.stage3:
  before_params=dict(BeforeKCITY,illumination_enabled=True,dynamic_roi_enabled=True,stabilization_enabled=True,bev_enabled=True,bev_debug_mosaic=True)
  after_params=dict(KCITY,illumination_enabled=True,dynamic_roi_enabled=True,stabilization_enabled=True,bev_enabled=True,bev_debug_mosaic=True,lane_edlines_enabled=True,lane_geometry_validation_enabled=True)
  pipes=dict(before=Before(before_params),after=LanePipeline(after_params,calibration=a.calibration))
 if a.stage4:
  shared=dict(illumination_enabled=True,dynamic_roi_enabled=True,stabilization_enabled=True,bev_enabled=True,bev_debug_mosaic=True,lane_edlines_enabled=True,lane_geometry_validation_enabled=True)
  before_shared=dict(shared,edlines_roi_only=True,lane_reference_enabled=True) if a.baseline_reference else shared
  pipes=dict(before=Before(dict(BeforeKCITY,**before_shared)),after=LanePipeline(dict(KCITY,**shared,edlines_roi_only=True,lane_reference_enabled=True),calibration=a.calibration))
 rows=[];parent=None
 for i,f in enumerate(files):
  if a.independent_images or f.parent!=parent:
   for pipe in pipes.values():pipe.reset()
   parent=f.parent
  data=f.read_bytes();im=cv2.imdecode(np.frombuffer(data,np.uint8),1);rs={}
  for name,pipe in pipes.items():
   start=time.perf_counter();r,debug=pipe.process(im,True,frame_id=a.image_frame) if a.stage4 or a.stage3 or (a.stage2 and name=='after') else pipe.process(im,True);r['pipeline_ms']=r.get('processing_ms');r['processing_ms']=(time.perf_counter()-start)*1000;rs[name]=r
   if i%max(1,len(files)//12)==0:cv2.imwrite(str(out/f'{i:04d}_{name}.jpg'),debug)
  rows.append(dict(image_path=str(f),sha256=hashlib.sha256(data).hexdigest(),results=rs))
 summary=dict(frames=len(rows),unique_hashes=len({x['sha256'] for x in rows}),ground_truth_labels=False,comparison_stage=4 if a.stage4 else (3 if a.stage3 else (2 if a.stage2 else 1)),temporal_metrics_valid=not a.independent_images,accuracy=None,precision=None,recall=None,actuation_enabled=False,profiles={})
 for name,pipe in pipes.items():
  rs=[x['results'][name] for x in rows];stats=dict(parameters=pipe.params,modes=dict(Counter(r['detection_mode'] for r in rs)),lane_status=dict(Counter(r['lane_status'] for r in rs)),confidence_median=float(np.median([r['confidence'] for r in rs])),pipeline_ms_median=float(np.median([r['pipeline_ms'] for r in rs if r['pipeline_ms'] is not None])),processing_ms_median=float(np.median([r['processing_ms'] for r in rs])),processing_ms_p95=float(np.percentile([r['processing_ms'] for r in rs],95)),rejections=dict(Counter(x['reason'] for r in rs for x in r['rejected_candidates'])),sides={})
  for side in ['left','right']:
   missing=maximum=transitions=0;previous=None;last_parent=None;deltas=[]
   for row,r in zip(rows,rs):
    par=Path(row['image_path']).parent
    if a.independent_images or par!=last_parent:previous=None;missing=0
    b=r[side]
    if b is None:missing+=1;maximum=max(maximum,missing)
    else:missing=0
    if previous is not None:
     if (previous[side] is None)!=(b is None):transitions+=1
     old=previous[side]
     if b and old:
      lo=max(old['support_y_px'][0],b['support_y_px'][0]);hi=min(old['support_y_px'][1],b['support_y_px'][1])
      if hi>=lo:
       y=float(np.clip(259,lo,hi));deltas.append(abs(float(np.polyval(b['polynomial_x_of_y_px'],y)-np.polyval(old['polynomial_x_of_y_px'],y))))
    previous=r;last_parent=par
   stats['sides'][side]=dict(observed=sum(r[side] is not None for r in rs),max_consecutive_missing_frames=None if a.independent_images else maximum,observed_missing_transitions=None if a.independent_images else transitions,consecutive_observed_delta_px_median=float(np.median(deltas)) if deltas else None,consecutive_observed_delta_px_p95=float(np.percentile(deltas,95)) if deltas else None)
  stats['reference_states']=dict(Counter(r.get('lane_reference',{}).get('state','DISABLED') for r in rs))
  stats['reference_reasons']=dict(Counter(r.get('lane_reference',{}).get('reason','DISABLED') for r in rs))
  stats['width_memory_states']=dict(Counter(r.get('lane_reference',{}).get('width',{}).get('status','DISABLED') for r in rs))
  stats['reference_sides']=dict(Counter((r.get('lane_reference',{}).get('reference') or {}).get('side','NONE') for r in rs))
  stats['virtual_boundaries']=sum(r.get('lane_reference',{}).get('virtual_boundary') is not None for r in rs)
  stats['edlines_processing_ms_median']=float(np.median([r.get('edlines_evidence',{}).get('processing_ms',0) for r in rs]))
  stats['edlines_backend']=dict(Counter(r.get('edlines_evidence',{}).get('backend','DISABLED') for r in rs))
  stats['edlines_status']=dict(Counter(r.get('edlines_evidence',{}).get('status','DISABLED') for r in rs))
  stats['fusion_actions']=dict(Counter(r.get('edlines_comparison',{}).get('action','DISABLED') for r in rs))
  stats['width_validation_status']=dict(Counter(r.get('lane_width_validation',{}).get('status','DISABLED') for r in rs))
  stats['side_agreement']={s:dict(Counter(r.get('edlines_comparison',{}).get('side_comparison',{}).get(s,{}).get('status','DISABLED') for r in rs)) for s in ('left','right')}
  stats['metric_width_outputs']=sum(r.get('lane_width_m') is not None for r in rs)
  stats['bev_status']=dict(Counter(r.get('bev_status','NOT_IMPLEMENTED') for r in rs))
  stats['both_observed']=sum(r['left'] is not None and r['right'] is not None for r in rs)
  summary['profiles'][name]=stats
 summary['pair_gained_indices']=[i for i,row in enumerate(rows) if row['results']['before']['detection_mode']!='PAIR' and row['results']['after']['detection_mode']=='PAIR']
 summary['pair_lost_indices']=[i for i,row in enumerate(rows) if row['results']['before']['detection_mode']=='PAIR' and row['results']['after']['detection_mode']!='PAIR']
 (out/'frames.jsonl').write_text(''.join(json.dumps(x,allow_nan=False)+'\n' for x in rows));(out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
