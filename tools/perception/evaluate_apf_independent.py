#!/usr/bin/env python3
"""Deterministic synthetic and unchanged recorded inputs, offline/APF only."""
import argparse,hashlib,importlib.util,json,math,sys
from collections import Counter
from pathlib import Path
import numpy as np
from edgenode_perception import apf_shadow as apf
from edgenode_perception.apf_diagnostics import evaluate,field_sample


def actor(x,y=0.,id=1):return dict(id=id,pedestrian=True,observed_map_xy_m=[x,y],radius_m=.35,uncertainty_m=.1,map_velocity_mps=[0.,0.],measurement_valid=True,pedestrian_risk=dict(motion='STATIONARY'))

def main():
 p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--events');p.add_argument('--baseline');a=p.parse_args();out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
 straight=[[float(x),0.] for x in range(61)]
 # Fine synthetic curve avoids conflating sharp map-polyline vertices with APF.
 arc=np.linspace(0,60,601);radius=150.;curve=np.c_[radius*np.sin(arc/radius),radius*(1-np.cos(arc/radius))].tolist()
 cases=[('A_no_obstacle',straight,[]),('A_front',straight,[actor(30)]),('A_left',straight,[actor(30,.9)]),('A_right',straight,[actor(30,-.9)]),('A_too_close',straight,[actor(1)]),('A_outside_lateral',straight,[actor(30,10)]),('A_short_return',straight,[actor(59)])]
 midpoint=np.asarray(curve[300]);t=.2;normal=np.array([-math.sin(t),math.cos(t)])
 for name,offset in [('B_front',0.),('B_left',.9),('B_right',-.9)]:cases.append((name,curve,[actor(*(midpoint+offset*normal))]))
 results=[]
 for name,path,tracks in cases:
  r=evaluate(path,tracks,provenance='SYNTHETIC');results.append(dict(name=name,path=path,tracks=tracks,ego=[0.,0.,0.],result=r))
 (out/'synthetic.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in results))
 force=[]
 for name,xy in [('no_obstacle',None),('front',[3.,0.]),('left',[3.,1.5]),('right',[3.,-1.5]),('very_close',[1.,0.]),('outside',[10.,0.])]:
  force.append(dict(name=name,result=field_sample([0,0],[] if xy is None else [actor(*xy)])))
 distance=[dict(distance_m=float(d),result=field_sample([0,0],[actor(float(d))])) for d in [0.,.5,1.,1.25,1.4,1.41,1.5,2.,3.,4.,5.,6.,6.25,7.,10.]]
 (out/'forces.json').write_text(json.dumps(dict(scenarios=force,distance_sweep=distance),indent=2))
 jitter=[];prior={}
 for i,y in enumerate([0.,.001,-.001,.005,-.005,0.,.01,-.01,0.]):
  r=evaluate(straight,[actor(30,y)],provenance='SYNTHETIC',previous=prior)
  prior={key:v['selected_side'] for key,v in r['profiles'].items()};jitter.append(dict(y=y,selected=prior))
 (out/'symmetric_jitter.json').write_text(json.dumps(jitter,indent=2))
 records=[];latest={}
 if a.events:
  for line in Path(a.events).open():
   e=json.loads(line);topic=e['topic']
   if topic in ['/planning/local_path','/localization/odometry']:latest[topic]=e
   if 'fusion' not in topic or len(latest)!=2:continue
   d=e['data'];pe=latest['/planning/local_path'];oe=latest['/localization/odometry'];pose=oe['data']['pose']['pose'];rot=pose['orientation'];ego=[pose['position']['x'],pose['position']['y'],math.atan2(2*(rot['w']*rot['z']+rot['x']*rot['y']),1-2*(rot['y']**2+rot['z']**2))]
   points=[[x['pose']['position']['x'],x['pose']['position']['y']] for x in pe['data']['poses']]
   # Preserve all observed geometry, motion classifications and source stamps.
   try:r=evaluate(points,d.get('tracks',[]),ego,provenance='RECORDED_REAL_KCITY',verified_input=False)
   except ValueError as exc:r=dict(mode='SHADOW_ONLY',actuation_enabled=False,approved=False,input_status='UNKNOWN',error=str(exc),profiles={})
   records.append(dict(stamp_s=d['stamp_s'],path_stamp_s=pe['source_stamp_s'],odom_stamp_s=oe['source_stamp_s'],frame_id=pe['frame_id'],odom_frame_id=oe['frame_id'],freshness=d.get('freshness'),path=points,tracks=d.get('tracks',[]),ego=ego,result=r))
  (out/'recorded.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in records))
 if a.baseline:
  spec=importlib.util.spec_from_file_location('edgenode_perception.apf_original',a.baseline);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
  comparisons=[]
  for row in results+records:
   before=module.generate(row['path'],row['tracks'],ego=row['ego'][:2]);after=apf.generate(row['path'],row['tracks'],ego=row['ego'][:2]);error=0.
   for side in before['candidates']:
    error=max(error,float(np.max(abs(np.asarray(before['candidates'][side]['points'])-np.asarray(after['candidates'][side]['points'])))))
   comparisons.append(dict(same_selection=before['selected_side']==after['selected_side'],same_rejections={k:v['rejection_reasons'] for k,v in before['candidates'].items()}=={k:v['rejection_reasons'] for k,v in after['candidates'].items()},max_point_delta_m=error))
  (out/'baseline_equivalence.json').write_text(json.dumps(dict(cases=len(comparisons),max_point_delta_m=max(x['max_point_delta_m'] for x in comparisons),all_same_selection=all(x['same_selection'] for x in comparisons),all_same_rejections=all(x['same_rejections'] for x in comparisons)),indent=2))
 def summarize(rows):
  return {name:dict(selections=dict(Counter(x['result']['profiles'].get(name,{}).get('selected_side') or 'NONE' for x in rows)),rejections=dict(Counter(reason for x in rows for c in x['result']['profiles'].get(name,{}).get('candidates',{}).values() for reason in c['rejection_reasons']))) for name in ['baseline','footprint_search']}
 summary=dict(synthetic_cases=len(results),synthetic=summarize(results),recorded_frames=len(records),recorded=summarize(records),recorded_input_status='UNKNOWN',actual_road_approval=False,live_stationary_scene='NOT_TESTED',events_sha256=hashlib.sha256(Path(a.events).read_bytes()).hexdigest() if a.events else None)
 (out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
