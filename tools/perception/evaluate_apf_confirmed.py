#!/usr/bin/env python3
"""Independent per-record candidate comparison, NOT online retries after STOP."""
import argparse,csv,hashlib,json
from collections import Counter
from pathlib import Path
import numpy as np
from edgenode_perception.apf_path_diagnostics import ContinuousReference,generate_continuous
from edgenode_perception.apf_bounded_search import generate_bounded
from edgenode_perception.apf_confirmed_policy import ConfirmedShadowPolicy


def main():
 p=argparse.ArgumentParser();p.add_argument('--records',required=True);p.add_argument('--output',required=True);a=p.parse_args()
 out=Path(a.output);out.mkdir(parents=True,exist_ok=False);records=[json.loads(x) for x in Path(a.records).read_text().splitlines()];rows=[];references={};policy=ConfirmedShadowPolicy();policy_rows=[]
 # Run the chronological policy trace first. No geometry generator is called
 # through this trace after STOP. Independent offline comparisons follow.
 for row in records:
  policy_frame=dict(now=row['stamp_s'],provenance='REAL_KCITY_RECORD',frame_id=row.get('frame_id','UNKNOWN'),ego=row['ego'],local_path=row['path'],global_path=[],fusion=dict(tracks=row['tracks']),stamps=dict(local_path=row.get('path_stamp_s'),odom=row.get('odom_stamp_s'),fusion=row['stamp_s']),receive_fresh=dict(odom=(row.get('freshness') or {}).get('odom',{}).get('fresh',False),local_path=(row.get('freshness') or {}).get('path',{}).get('fresh',False)))
  policy_rows.append(policy.evaluate(policy_frame))
 (out/'policy_trace.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in policy_rows))
 for index,row in enumerate(records):
  path=row['path'];key=hashlib.sha256(json.dumps(path).encode()).hexdigest()
  if key not in references:references[key]=ContinuousReference(path)
  curve=references[key]
  previous=generate_continuous(path,row['tracks'],row['ego'],reference=curve)
  result=generate_bounded(path,row['tracks'],row['ego'],reference=curve)
  policy_result=policy_rows[index]
  rows.append(dict(index=index,source_stamp_s=row['stamp_s'],provenance='REAL_KCITY_RECORD_INDEPENDENT_REEVALUATION',input_status='UNKNOWN',
    path=path,tracks=row['tracks'],ego=row['ego'],path_hash=key,diagnostic_reference=curve.sample()[0].tolist(),previous=previous,result=result,
    policy_decision=policy_result['state'],policy_result=policy_result,actuation_enabled=False,approved=False))
  if index%20==0:print('evaluated',index+1,flush=True)
 (out/'frames.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in rows))
 summary=dict(frames=len(rows),unique_paths=len(references),records_sha256=hashlib.sha256(Path(a.records).read_bytes()).hexdigest(),profiles={},policy_stop_frames=sum(r['policy_decision']=='STOP' for r in rows),policy_core_evaluation_calls=policy.evaluation_calls,offline_comparison_scope='INDEPENDENT_PER_FRAME_NOT_ONLINE_RETRY',actual_approved=0,actuation_enabled=False)
 for name in ['previous','result']:
  cs=[c for r in rows for c in r[name]['candidates'].values()];summary['profiles'][name]=dict(left_generated=sum('left' in r[name]['candidates'] for r in rows),right_generated=sum('right' in r[name]['candidates'] for r in rows),geometry_accepted=sum(c['geometry_feasible'] for c in cs),geometry_rejected=sum(not c['geometry_feasible'] for c in cs),selected_frames=sum(r[name]['selected_side'] is not None for r in rows),selection_statuses=dict(Counter(r[name]['selection_status'] for r in rows)),reasons=dict(Counter(reason for c in cs for reason in c['rejection_reasons'])),minimum_clearance_m=min([c.get('minimum_clearance_m',c.get('known_obstacle_clearance_m')) for c in cs]),max_curvature_median=float(np.median([c.get('maximum_curvature_1pm',c.get('max_curvature_1pm')) for c in cs])),max_curvature_max=max(c.get('maximum_curvature_1pm',c.get('max_curvature_1pm')) for c in cs))
 (out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
 with (out/'candidates.csv').open('w',newline='') as f:
  w=csv.writer(f);w.writerow(['frame','side','converged','max_curvature_1pm','minimum_clearance_m','geometry_feasible','reasons'])
  for r in rows:
   for side,c in r['result']['candidates'].items():w.writerow([r['index'],side,c['optimizer_converged'],c['maximum_curvature_1pm'],c['minimum_clearance_m'],c['geometry_feasible'],'|'.join(c['rejection_reasons'])])
if __name__=='__main__':main()
