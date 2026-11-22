#!/usr/bin/env python3
"""Same 112 inputs; separately audit geometry, smoothing, force and length."""
import argparse,copy,csv,hashlib,importlib.util,json,math
from collections import Counter
from pathlib import Path
import numpy as np
from edgenode_perception import apf_shadow as apf
from edgenode_perception.pedestrian_logic import projection
from edgenode_perception.apf_path_diagnostics import ContinuousReference,curvature,generate_continuous,quintic_return_minimum,field_probe


def circumcircle_curvature(q):
 a=q[1:-1]-q[:-2];b=q[2:]-q[1:-1];c=q[2:]-q[:-2]
 return 2*(a[:,0]*b[:,1]-a[:,1]*b[:,0])/np.maximum(np.linalg.norm(a,axis=1)*np.linalg.norm(b,axis=1)*np.linalg.norm(c,axis=1),1e-12)


def path_audit(path,curve,tracks):
 p=np.asarray(path);spacing=np.linalg.norm(np.diff(p,axis=0),axis=1);q,s,_=apf.reference(path);k=curvature(q,s);index=int(np.argmax(abs(k)))
 data=dict(length_m=curve.length,point_count=len(p),spacing_min_m=float(min(spacing)),spacing_max_m=float(max(spacing)),spacing_median_m=float(np.median(spacing)),spacing_m=spacing.tolist(),original_max_curvature_1pm=float(max(abs(k))),original_peak=dict(station_m=float(s[index]),xy_m=q[index].tolist(),curvature_1pm=float(k[index])),original_exceedances=[dict(station_m=float(s[i]),xy_m=q[i].tolist(),curvature_1pm=float(k[i])) for i in np.flatnonzero(abs(k)>apf.LIMIT)],max_smoothing_displacement_m=curve.max_deviation_m,linear_resolution_sweep={},smooth_resolution_sweep={})
 for step in [.2,.1,.05,.025]:
  t=np.linspace(0,curve.length,math.ceil(curve.length/step)+1);raw=np.c_[np.interp(t,curve.arc,p[:,0]),np.interp(t,curve.arc,p[:,1])];smooth=curve.evaluate(t)
  data['linear_resolution_sweep'][str(step)]=float(max(abs(curvature(raw,t))))
  data['smooth_resolution_sweep'][str(step)]=dict(finite_difference_max=float(max(abs(curvature(smooth,t)))),analytic_max=float(max(abs(curve.analytic_curvature(t)))))
 smooth,s,_=curve.sample();obs=apf.objects(tracks)
 data['reference_clearance_before_m']=apf.footprint_clearance(q,obs);data['reference_clearance_after_m']=apf.footprint_clearance(smooth,obs)
 data['smooth_analytic_max_curvature_1pm']=float(max(abs(curve.analytic_curvature(s))))
 data['original_circumcircle_max_curvature_1pm']=float(max(abs(circumcircle_curvature(q))))
 return data


def candidate_audit(c,path,curve,tracks,smooth):
 q=np.asarray(c['points']);_,s,_=curve.sample() if smooth else apf.reference(path)
 k=curvature(q,s);circle=circumcircle_curvature(q);clear=apf.footprint_clearances(q,apf.objects(tracks));stations=[projection(t['observed_map_xy_m'],path)[1] for t in tracks]
 active=np.flatnonzero(np.linalg.norm(q-(curve.sample()[0] if smooth else apf.reference(path)[0]),axis=1)>.01)
 amplitude=abs(c['amplitude_m']);reference_k=float(max(abs(curve.analytic_curvature(s)))) if smooth else 0.
 minimum=quintic_return_minimum(amplitude,max(1e-6,apf.LIMIT-reference_k))
 available=min((curve.length-station for station in stations),default=curve.length)
 # Diagnostic lengths are scoped to the same quintic rise/fall family.
 c['audit']=dict(clearance_min_m=float(min(clear)) if tracks else None,maximum_curvature_1pm=float(max(abs(k))),circumcircle_max_curvature_1pm=float(max(abs(circle))),curvature_jump_1pm=float(max(abs(np.diff(k)))),available_return_m=available,minimum_quintic_return_m=minimum,minimum_quintic_approach_m=minimum,full_clearance_hold_length_m=2*max((apf.HALF_LENGTH_M+radius+.1 for xy,radius in apf.objects(tracks)),default=0),length_bound_scope='STRAIGHT_QUINTIC_FAMILY_NOT_GLOBAL_OPTIMUM',peak_curvature_locations=[dict(station_m=float(s[i]),xy_m=q[i].tolist(),curvature_1pm=float(k[i])) for i in np.flatnonzero(abs(k)>apf.LIMIT)],collision_locations=[dict(station_m=float(s[i]),xy_m=q[i].tolist(),clearance_m=float(clear[i])) for i in np.flatnonzero(clear<=0)],returned_to_reference=bool(np.linalg.norm(q[-1]-np.asarray(path[-1]))<1e-7),end_position_error_m=float(np.linalg.norm(q[-1]-np.asarray(path[-1]))),sampled_collision_check=True,deviation_start_station_m=float(s[active[0]]) if len(active) else None,start_to_first_obstacle_m=min(stations)-float(s[active[0]]) if stations and len(active) else None)
 if smooth:
  # Do not accept by choosing whichever estimator happens to be lower.
  if max(abs(circle))>apf.LIMIT and 'STEERING_LIMIT' not in c['rejection_reasons']:c['rejection_reasons'].append('STEERING_LIMIT');c['geometry_feasible']=False
 return c


def main():
 p=argparse.ArgumentParser();p.add_argument('--records',required=True);p.add_argument('--output',required=True);p.add_argument('--baseline',required=True);a=p.parse_args();out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
 records=[json.loads(x) for x in Path(a.records).read_text().splitlines()]
 spec=importlib.util.spec_from_file_location('edgenode_perception.path_review_baseline',a.baseline);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
 rows=[];cache={};equivalence=[]
 for i,row in enumerate(records):
  path=row['path'];tracks=row['tracks'];ego=row['ego'];key=hashlib.sha256(json.dumps(path).encode()).hexdigest()
  if key not in cache:cache[key]=ContinuousReference(path)
  curve=cache[key];profiles={}
  before=module.generate(path,tracks,ego=ego[:2]);base=apf.generate(path,tracks,ego=ego[:2])
  equivalence.append(dict(same_selection=before['selected_side']==base['selected_side'],same_rejections={s:c['rejection_reasons'] for s,c in before['candidates'].items()}=={s:c['rejection_reasons'] for s,c in base['candidates'].items()},max_point_delta_m=max([float(np.max(abs(np.asarray(before['candidates'][s]['points'])-np.asarray(base['candidates'][s]['points'])))) for s in before['candidates']] or [0.])))
  profiles['baseline']=base;profiles['prior_diagnostic']=apf.generate_diagnostic(path,tracks,ego=ego[:2])
  profiles['smooth_old_field']=generate_continuous(path,tracks,ego,False,curve);profiles['smooth_stable_field']=generate_continuous(path,tracks,ego,True,curve)
  for name,result in profiles.items():
   for side,c in result['candidates'].items():
    candidate_audit(c,path,curve,tracks,name.startswith('smooth'))
    if name.startswith('smooth'):
     before_c=profiles['prior_diagnostic']['candidates'].get(side)
     c['audit']['clearance_delta_vs_prior_diagnostic_m']=None if before_c is None else c['audit']['clearance_min_m']-before_c['known_obstacle_clearance_m']
  guarded=copy.deepcopy(profiles['smooth_stable_field'])
  for c in guarded['candidates'].values():
   failures=[x for x in c['rejection_reasons'] if x!='ROAD_AND_PERCEPTION_UNVERIFIED']
   if c['audit']['available_return_m']+1e-6<c['audit']['minimum_quintic_return_m']:failures.append('INSUFFICIENT_RETURN_LENGTH')
   c['geometry_feasible']=not failures;c['rejection_reasons']=sorted(set(failures))+['ROAD_AND_PERCEPTION_UNVERIFIED']
  if not any(c['geometry_feasible'] for c in guarded['candidates'].values()) and guarded['candidates']:
   guarded.update(selected_side=None,selected_points=[],selection_status='STOP_HOLD',reason='NO_FEASIBLE_PATH_WITH_RECORDED_HORIZON')
  profiles['final_length_checked']=guarded
  q,s,_=curve.sample();rows.append(dict(index=i,source_stamp_s=row['stamp_s'],input_status='UNKNOWN',provenance='SAME_REAL_KCITY_RECORDS',path=path,tracks=tracks,ego=ego,original_path_hash=key,source_freshness=row.get('freshness'),path_audit=path_audit(path,curve,tracks),diagnostic_reference=q.tolist(),reference_parameter_m=s.tolist(),profiles=profiles,mode='SHADOW_ONLY',actuation_enabled=False,approved=False,extension_applied=False,extension_reason='NO_LONGER_RECORDED_REFERENCE_AVAILABLE'))
 (out/'frames.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in rows))
 summary=dict(frames=len(rows),unique_original_paths=len(cache),records_sha256=hashlib.sha256(Path(a.records).read_bytes()).hexdigest(),actual_approval_count=0,extension_applied_count=0,profiles={})
 for name in rows[0]['profiles']:
  cs=[c for r in rows for c in r['profiles'][name]['candidates'].values()];summary['profiles'][name]=dict(candidate_count=len(cs),left_generated=sum('left' in r['profiles'][name]['candidates'] for r in rows),right_generated=sum('right' in r['profiles'][name]['candidates'] for r in rows),geometry_accepted=sum(c['geometry_feasible'] for c in cs),geometry_rejected=sum(not c['geometry_feasible'] for c in cs),selected_frames=sum(r['profiles'][name]['selected_side'] is not None for r in rows),selection_status=dict(Counter(r['profiles'][name]['selection_status'] for r in rows)),rejections=dict(Counter(reason for c in cs for reason in c['rejection_reasons'])),minimum_clearance_m=min([c['audit']['clearance_min_m'] for c in cs] or [0]),maximum_curvature_1pm=max([c['audit']['maximum_curvature_1pm'] for c in cs] or [0]),median_max_curvature_1pm=float(np.median([c['audit']['maximum_curvature_1pm'] for c in cs])) if cs else None)
 (out/'summary.json').write_text(json.dumps(summary,indent=2))
 (out/'baseline_equivalence.json').write_text(json.dumps(dict(frames=len(equivalence),all_same_selection=all(x['same_selection'] for x in equivalence),all_same_rejections=all(x['same_rejections'] for x in equivalence),max_point_delta_m=max(x['max_point_delta_m'] for x in equivalence)),indent=2))
 fields=['frame','profile','side','geometry_feasible','clearance_min_m','maximum_curvature_1pm','curvature_jump_1pm','available_return_m','minimum_quintic_return_m','rejection_reasons']
 with (out/'candidates.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
  for row in rows:
   for name,result in row['profiles'].items():
    for side,c in result['candidates'].items():w.writerow(dict(frame=row['index'],profile=name,side=side,geometry_feasible=c['geometry_feasible'],**{k:c['audit'][k] for k in fields[4:-1]},rejection_reasons='|'.join(c['rejection_reasons'])))
 probes=[dict(baseline_force=float(np.linalg.norm(apf.repulsive_field(np.array([[d,0.]]),[(np.zeros(2),1.25)])[1][0])),**field_probe(d)) for d in [0.,.001,.1,.5,1.,1.25,1.4,1.41,1.5,2.,3.,4.,5.,6.,6.25,7.]]
 (out/'force_distance.json').write_text(json.dumps(probes,indent=2));print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
