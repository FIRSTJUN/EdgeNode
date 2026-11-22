#!/usr/bin/env python3
"""Offline recorded-input plot. No command publication or road inference."""
import argparse,json,math
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np
from edgenode_perception import apf_shadow as apf
from edgenode_perception.apf_path_diagnostics import curvature


def main():
 p=argparse.ArgumentParser();p.add_argument('--evaluation',required=True);a=p.parse_args();root=Path(a.evaluation)
 rows=[json.loads(x) for x in (root/'frames.jsonl').read_text().splitlines()]
 row=next(r for r in rows if r['result']['candidates'] and r['result']['candidates']['right']['minimum_clearance_m']>0)
 ego=row['ego'];c,s=math.cos(ego[2]),math.sin(ego[2]);rotation=np.array([[c,-s],[s,c]])
 def local(points):return (np.asarray(points)-ego[:2])@rotation
 fig,axes=plt.subplots(1,3,figsize=(17,5),layout='constrained')
 for ax,name in zip(axes[:2],['previous','result']):
  ref=local(row['path']);smooth=local(row['diagnostic_reference']);ax.plot(*ref.T,color='gray',label='Original local path');ax.plot(*smooth.T,'--',color='green',label='Diagnostic reference only')
  for xy,radius in apf.objects(row['tracks']):
   pos=local([xy])[0];ax.add_patch(Circle(pos,radius,color='red',alpha=.15));ax.add_patch(Circle(pos,radius,fill=False,color='red',ls='--',label='Unchanged inflated obstacle'));ax.scatter(*pos,color='red')
  labels=[]
  for side,color in [('left','tab:orange'),('right','tab:blue')]:
   candidate=row[name]['candidates'][side];points=local(candidate['points']);ax.plot(*points.T,color=color,label=side+' rejected')
   k=candidate.get('maximum_curvature_1pm',candidate.get('max_curvature_1pm'));d=candidate.get('minimum_clearance_m',candidate.get('known_obstacle_clearance_m'))
   labels.append(f'{side}: k={k:.3f}/m, clearance={d:.3f}m')
  ax.axvspan(ref[-1,0],28,color='gray',alpha=.12,hatch='//',label='No recorded continuation');ax.set_xlim(-1,28);ax.set_ylim(-7,7);ax.set_xlabel('Forward from ego (m)');ax.set_ylabel('Left from ego (m)');ax.grid(alpha=.2);ax.legend(fontsize=7);ax.set_title(('Previous compact APF' if name=='previous' else 'Bounded APF + curvature objective')+'\n'+'\n'.join(labels),fontsize=9)
 q,sref,n=apf.reference(row['path'])
 for name,color in [('previous','gray'),('result','tab:blue')]:
  points=np.asarray(row[name]['candidates']['right']['points']);k=curvature(points,sref);axes[2].plot(sref,k,color=color,label=name+' right')
 axes[2].axhline(apf.LIMIT,color='red',ls='--',label='Unchanged limit 0.1604669/m');axes[2].axhline(-apf.LIMIT,color='red',ls='--');axes[2].set_xlabel('Recorded reference station (m)');axes[2].set_ylabel('Curvature (1/m)');axes[2].grid(alpha=.2);axes[2].legend(fontsize=7)
 fig.suptitle('SAME REAL K-CITY INPUT | all candidates rejected | SHADOW STOP\nOptimizer convergence is NOT approval. No search/recovery after policy STOP.')
 for ext in ['png','svg']:fig.savefig(root/('comparison.'+ext),dpi=170)
 plt.close(fig)
if __name__=='__main__':main()
