#!/usr/bin/env python3
"""Offline independent geometry comparisons, never a post-STOP online retry."""
import argparse,hashlib,json,math
from collections import Counter
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from edgenode_perception.apf_curvature_trajectory import generate_curvature_constrained,trajectory,HARD_LIMIT
from edgenode_perception.apf_path_diagnostics import ContinuousReference,curvature
from edgenode_perception import apf_shadow as apf
from edgenode_perception.apf_bounded_search import generate_bounded


def actor(x=30.,y=0.):return dict(id=1,observed_map_xy_m=[x,y],radius_m=.35,uncertainty_m=.1,map_velocity_mps=[0.,0.],measurement_valid=True,pedestrian_risk=dict(motion='STATIONARY'))


def plot(row,target):
    curve=ContinuousReference(row['path']);q,s,n=curve.sample();fig,axes=plt.subplots(2,1,figsize=(13,8))
    ax=axes[0];p=np.asarray(row['path']);ax.plot(p[:,0],p[:,1],'k.--',label='Original local path');ax.plot(q[:,0],q[:,1],color='gray',label='Diagnostic reference')
    for xy,r in apf.objects(row['tracks']):
        ax.add_patch(plt.Circle(xy,r,color='orange',alpha=.3));ax.plot(*xy,'rx',label='Obstacle + inflated radius')
    for side,c in row['result']['candidates'].items():
        color='tab:blue' if side=='left' else 'tab:green'
        if c['points']:
            v=np.asarray(c['points']);ax.plot(v[:,0],v[:,1],color=color,label=side+(' GEOMETRY ONLY' if c['geometry_feasible'] else ' REJECTED'))
            station=np.linspace(0,curve.length,len(v));_,k,_,_=trajectory(curve,station,c['amplitude_m'],c['transition_length_m'],c['return_start_m'],c['transition_length_m']);axes[1].plot(station,k,color=color,label=side)
            if c['geometry_feasible']:
                i=np.argmin(abs(station-c['return_start_m']));ax.plot(v[i:,0],v[i:,1],color=color,linewidth=4,alpha=.4,label=side+' return')
        else:ax.text(.01,.95-(0 if side=='left' else .09),f"{side}: STOP; need {c['required_length_m']:.2f}m, observed {curve.length:.2f}m",transform=ax.transAxes)
    for side,c in row.get('previous',{}).get('candidates',{}).items():
        if c.get('points'):
            v=np.asarray(c['points']);ax.plot(v[:,0],v[:,1],':',alpha=.6,label='Previous '+side+(' geometry only' if c['geometry_feasible'] else ' rejected'));st=np.linspace(0,curve.length,len(v));k=curvature(v,st);axes[1].plot(st,k,':',alpha=.6,label='Previous '+side)
    if row['tracks']:
        sample=np.array([row['ego'][:2]],float);from edgenode_perception.apf_path_diagnostics import stable_repulsive_field
        _,f=stable_repulsive_field(sample,apf.objects(row['tracks']),apf.HALF_WIDTH_M)
        if np.linalg.norm(f)>0:
            direction=f[0]/np.linalg.norm(f);ax.arrow(*sample[0],*(direction*2),width=.04,color='purple',label='APF direction (normalized)')
    ax.axis('equal');ax.grid();ax.legend(fontsize=7,ncol=2);ax.set_title(row['label']+' | SHADOW ONLY / no road approval');ax.set_xlabel('map x [m]');ax.set_ylabel('map y [m]')
    axes[1].axhline(apf.LIMIT,color='r',label='Unchanged curvature limit');axes[1].axhline(-apf.LIMIT,color='r');axes[1].set_xlabel('Recorded reference station [m]');axes[1].set_ylabel('Curvature [1/m]');axes[1].grid();axes[1].legend(fontsize=7)
    fig.tight_layout();fig.savefig(target,dpi=150);plt.close(fig)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--records',required=True);parser.add_argument('--previous',required=True);parser.add_argument('--output',required=True);args=parser.parse_args();out=Path(args.output);out.mkdir(parents=True,exist_ok=False)
    records=[json.loads(x) for x in Path(args.records).read_text().splitlines()];previous=[json.loads(x) for x in Path(args.previous).read_text().splitlines()];assert len(records)==len(previous)==112
    references={};rows=[]
    for i,r in enumerate(records):
        key=json.dumps(r['path']);curve=references.setdefault(key,ContinuousReference(r['path']))
        result=generate_curvature_constrained(r['path'],r['tracks'],r['ego'],reference=curve)
        assert r['path']==previous[i]['path'] and r['tracks']==previous[i]['tracks'] and r['ego']==previous[i]['ego']
        # Record peak phases from previous output using the same reference station.
        phase=[]
        for side,c in previous[i]['result']['candidates'].items():
            points=np.asarray(c['points']);s=np.linspace(0,curve.length,len(points));k=curvature(points,s);index=int(np.argmax(abs(k)));obs=apf.objects(r['tracks']);stations=[float(curve.sample()[1][np.argmin(np.linalg.norm(curve.sample()[0]-xy,axis=1))]) for xy,rad in obs]
            hold_begin=min(t-apf.HALF_LENGTH_M-rad-.2 for t,(xy,rad) in zip(stations,obs));hold_end=max(t+apf.HALF_LENGTH_M+rad+.2 for t,(xy,rad) in zip(stations,obs));phase.append(dict(side=side,peak_station_m=float(s[index]),phase='OUT' if s[index]<hold_begin else 'RETURN' if s[index]>hold_end else 'PASS',maximum_curvature_1pm=float(max(abs(k)))))
        rows.append(dict(index=i,label=f'K-City record {i}',provenance='REAL_KCITY_RECORD_OFFLINE',path=r['path'],tracks=r['tracks'],ego=r['ego'],result=result,previous=previous[i]['result'],previous_peak_analysis=phase))
    (out/'frames.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in rows))
    x=np.linspace(0,60,121);synthetic=[]
    for label,p,t in [('Synthetic straight',np.c_[x,np.zeros(len(x))].tolist(),actor()),('Synthetic curve',np.c_[x,3*(1-np.cos(x/60))].tolist(),actor(30,.37))]:
        synthetic.append(dict(label=label,provenance='SYNTHETIC',path=p,tracks=[t],ego=[0.,0.,0.],previous=generate_bounded(p,[t],[0.,0.,0.]),result=generate_curvature_constrained(p,[t],[0.,0.,0.])))
    (out/'synthetic.json').write_text(json.dumps(synthetic,allow_nan=False))
    cs=[c for r in rows for c in r['result']['candidates'].values()];attempts=[a for c in cs for a in c['attempts']]
    summary=dict(mode='SHADOW_ONLY',actuation_enabled=False,actual_approved=0,frames=len(rows),records_sha256=hashlib.sha256(Path(args.records).read_bytes()).hexdigest(),unique_paths=len(references),curvature_limit_1pm=HARD_LIMIT,left_candidates=sum('left' in r['result']['candidates'] for r in rows),right_candidates=sum('right' in r['result']['candidates'] for r in rows),geometry_accepted=sum(c['geometry_feasible'] for c in cs),geometry_rejected=sum(not c['geometry_feasible'] for c in cs),candidate_reasons=dict(Counter(reason for c in cs for reason in c['rejection_reasons'])),input_stop_reasons=dict(Counter(r['result'].get('reason') for r in rows if not r['result']['candidates'])),parameter_attempts=len(attempts),constructed_trajectories=sum(bool(a['points']) for a in attempts),required_length_m_range=[min(c['required_length_m'] for c in cs),max(c['required_length_m'] for c in cs)],observed_length_m_range=[min(c['available_length_m'] for c in cs),max(c['available_length_m'] for c in cs)],out_available_m_range=[min(c['out_available_m'] for c in cs),max(c['out_available_m'] for c in cs)],return_available_m_range=[min(c['return_available_m'] for c in cs),max(c['return_available_m'] for c in cs)],previous_peak_phase_counts=dict(Counter(p['phase'] for r in rows for p in r['previous_peak_analysis'])),new_maximum_curvature_1pm=None if not any(c['points'] for c in cs) else max(c['maximum_curvature_1pm'] for c in cs if c['points']),new_minimum_clearance_m=None if not any(c['points'] for c in cs) else min(c['minimum_clearance_m'] for c in cs if c['points']),policy_action='STOP',scope='INDEPENDENT_OFFLINE_COMPARISON_NOT_POST_STOP_RECOVERY',synthetic=[dict(label=r['label'],selected_side=r['result']['selected_side'],candidates={s:{k:c[k] for k in ['geometry_feasible','maximum_curvature_1pm','minimum_clearance_m','required_length_m','transition_length_m','returned_to_reference','phase_peak_curvature']} for s,c in r['result']['candidates'].items()}) for r in synthetic])
    (out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2),flush=True)
    for i,r in enumerate(synthetic):plot(r,out/f'synthetic_{i}.png')
    actual=next(r for r in rows if r['result']['candidates']);plot(actual,out/'kcity_failure.png')

if __name__=='__main__':main()
