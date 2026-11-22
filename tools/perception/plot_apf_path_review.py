#!/usr/bin/env python3
"""Publishable offline figures: recorded geometry, rejected paths and force fix."""
import argparse,json,math
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np
from edgenode_perception import apf_shadow as apf
from edgenode_perception.pedestrian_logic import projection
from edgenode_perception.apf_path_diagnostics import field_probe,quintic_return_minimum


def main():
 p=argparse.ArgumentParser();p.add_argument('--review',required=True);a=p.parse_args();root=Path(a.review);rows=[json.loads(x) for x in (root/'frames.jsonl').read_text().splitlines()];row=next(r for r in rows if r['profiles']['baseline']['candidates']);audit=row['path_audit'];ego=row['ego'];yaw=ego[2];rot=np.array([[math.cos(yaw),-math.sin(yaw)],[math.sin(yaw),math.cos(yaw)]])
 def local(points):return (np.asarray(points)-ego[:2])@rot
 def save(fig,name):
  for ext in ['png','svg']:fig.savefig(root/(name+'.'+ext),dpi=170)
  plt.close(fig)
 original=np.asarray(row['path']);smooth=np.asarray(row['diagnostic_reference']);s=np.asarray(row['reference_parameter_m']);raw_q,raw_s,_=apf.reference(original)
 from edgenode_perception.apf_path_diagnostics import curvature
 fig,axes=plt.subplots(2,1,figsize=(12,7),layout='constrained')
 op=local(original);sp=local(smooth);axes[0].plot(op[:,0],op[:,1]*100,'o-',color='gray',ms=4,label='Original recorded points/polyline');axes[0].plot(sp[:,0],sp[:,1]*100,color='green',label='Separate C2 diagnostic curve')
 tiny=int(np.argmin(np.linalg.norm(np.diff(original,axis=0),axis=1)));axes[0].scatter(op[tiny:tiny+2,0],op[tiny:tiny+2,1]*100,color='red',label='Shortest segment (1.66 cm)');axes[0].set_ylabel('Left offset from ego (cm)');axes[0].set_xlabel('Forward from ego (m)');axes[0].legend(fontsize=8);axes[0].grid(alpha=.2)
 axes[1].plot(raw_s,curvature(raw_q,raw_s),color='gray',label='Original polyline: finite difference 0.1m');axes[1].plot(s,curvature(smooth,s),color='green',label='C2 diagnostic curve');axes[1].axhline(apf.LIMIT,color='red',ls='--',label='Unchanged steering curvature limit');axes[1].axhline(-apf.LIMIT,color='red',ls='--');axes[1].set_xlabel('Original reference station (m)');axes[1].set_ylabel('Curvature (1/m)');axes[1].legend(fontsize=8);axes[1].grid(alpha=.2)
 fig.suptitle('REAL RECORDED INPUT: diagnostic curve is NOT road ground truth\nEndpoints fixed; dense-check maximum displacement = %.2f mm'%(audit['max_smoothing_displacement_m']*1000));save(fig,'reference_curvature')
 fig,axes=plt.subplots(1,3,figsize=(18,6),layout='constrained')
 for ax,name in zip(axes,['baseline','prior_diagnostic','final_length_checked']):
  result=row['profiles'][name];ax.plot(op[:,0],op[:,1],color='gray',lw=2,label='Original local path');ax.plot(sp[:,0],sp[:,1],color='green',ls='--',lw=1,label='Separate continuous reference')
  for t,(xy,radius) in zip(row['tracks'],apf.objects(row['tracks'])):
   point=local([xy])[0];ax.add_patch(Circle(point,radius,color='red',alpha=.12));ax.add_patch(Circle(point,radius,fill=False,color='red',ls='--',label='Obstacle + unchanged safety radius'));ax.scatter(*point,c='red',s=30)
  text=[]
  for side,color in [('left','tab:orange'),('right','tab:blue')]:
   c=result['candidates'][side];q=local(c['points']);ax.plot(*q.T,color=color,label=side+' REJECTED')
   bad=np.array([x['xy_m'] for x in c['audit']['peak_curvature_locations']]);coll=np.array([x['xy_m'] for x in c['audit']['collision_locations']])
   if len(bad):z=local(bad[::3]);ax.scatter(*z.T,c='red',marker='x',s=16,label='Curvature exceeds limit' if side=='left' else None)
   if len(coll):z=local(coll[::5]);ax.scatter(*z.T,c='black',marker='x',s=20,label='Safety overlap' if side=='left' else None)
   station=np.asarray(row['reference_parameter_m']);obs_station=max(projection(t['observed_map_xy_m'],row['path'])[1] for t in row['tracks'])
   returned=station>obs_station;ax.plot(*q[returned].T,color='magenta',alpha=.5,ls=':',label='Return interval' if side=='left' else None)
   text.append(f"{side}: clearance={c['audit']['clearance_min_m']:.3f}m; max k={c['audit']['maximum_curvature_1pm']:.3f}/m")
  ax.axvspan(op[-1,0],28,facecolor='gray',alpha=.1,hatch='//',label='No recorded continuation');ax.set_xlim(-1,28);ax.set_ylim(-7,7);ax.grid(alpha=.2);ax.set_xlabel('Forward from ego (m)');ax.set_ylabel('Left from ego (m)');ax.legend(fontsize=6,loc='upper left');ax.set_title(name+'\n'+'\n'.join(text),fontsize=9)
 fig.suptitle('SAME REAL K-CITY RECORD | SHADOW_ONLY | all candidates rejected, approved=false\nGray hatching marks missing reference, not assumed safe road');save(fig,'recorded_candidates')
 fig,axes=plt.subplots(1,2,figsize=(12,4),layout='constrained');dist=np.linspace(.001,8,700);obs=[(np.zeros(2),1.25)];points=np.c_[dist,np.zeros(len(dist))]
 old_energy,old_force=apf.repulsive_field(points,obs);new=[field_probe(float(d)) for d in dist]
 axes[0].plot(dist,np.linalg.norm(old_force,axis=1),label='Old clipped gradient');axes[0].plot(dist,[r['force_magnitude'] for r in new],label='New finite capped force');axes[0].set_ylim(0,16000);axes[0].set_ylabel('Magnitude (potential units, NOT N)');axes[0].annotate('at exact center: direction undefined, STOP',xy=(0,14370),xytext=(1.3,13500),fontsize=8,arrowprops=dict(arrowstyle='->'))
 axes[1].plot(dist,old_energy,label='Old flat energy');axes[1].plot(dist,[r['energy'] for r in new],label='New energy grows toward contact');axes[1].set_ylabel('Potential energy (arbitrary units)')
 for ax in axes:ax.set_xlabel('Obstacle center distance (m)');ax.axvline(1.4,color='gray',ls='--');ax.grid(alpha=.2);ax.legend(fontsize=8)
 fig.suptitle('SYNTHETIC FIELD TEST | linear C1 continuation fixes the near-contact zero-gradient region');save(fig,'stable_force')
 fig,ax=plt.subplots(figsize=(9,4),layout='constrained');amplitudes=np.linspace(.5,4,50);minimum=[quintic_return_minimum(float(v)) for v in amplitudes]
 ax.plot(amplitudes,minimum,label='Minimum in straight quintic return family');ax.axhspan(6.5494,6.6145,color='red',alpha=.2,label='Recorded available return: 6.55-6.61m');ax.set_xlabel('Lateral peak displacement (m)');ax.set_ylabel('Return reference length (m)');ax.grid(alpha=.2);ax.legend();ax.set_title('Family-specific distance bound; not a globally optimal maneuver proof');save(fig,'return_length')
if __name__=='__main__':main()
