#!/usr/bin/env python3
"""Standalone scientific path/field figures; no ROS or control publication."""
import argparse,json,math
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle,Polygon
import numpy as np
from edgenode_perception import apf_shadow as apf
from edgenode_perception.apf_diagnostics import field_sample


def main():
 p=argparse.ArgumentParser();p.add_argument('--evaluation',required=True);p.add_argument('--live');a=p.parse_args();root=Path(a.evaluation)
 rows=[json.loads(x) for x in (root/'synthetic.jsonl').read_text().splitlines()];by_name={r['name']:r for r in rows}
 def figure(row,name,title):
  ego=row['ego'];c,s=math.cos(ego[2]),math.sin(ego[2]);rotation=np.array([[c,-s],[s,c]])
  def local(points):return (np.asarray(points)-np.asarray(ego[:2]))@rotation
  reference=local(row['path']);tracks=row['tracks']
  fig,axes=plt.subplots(1,2,figsize=(15,5),layout='constrained')
  for ax,profile in zip(axes,['baseline','footprint_search']):
   result=row['result']['profiles'][profile];ax.plot(*reference.T,color='gray',lw=2,label='Original local path')
   for t,(xy,radius) in zip(tracks,apf.objects(tracks)):
    point=local([xy])[0];ax.add_patch(Circle(point,radius,color='red',alpha=.12));ax.add_patch(Circle(point,max(.35,t.get('radius_m',.35)),color='red',alpha=.8))
    ax.add_patch(Circle(point,radius,fill=False,ec='red',ls='--',label='Obstacle + uncertainty + safety margin'))
    xx,yy=np.meshgrid(np.linspace(point[0]-5,point[0]+5,9),np.linspace(point[1]-5,point[1]+5,9));grid=np.c_[xx.ravel(),yy.ravel()];world=grid@rotation.T+ego[:2]
    padding=apf.HALF_WIDTH_M if profile=='footprint_search' else 0.
    force=apf.repulsive_field(world,apf.objects(tracks),padding)[1]@rotation;norm=np.linalg.norm(force,axis=1);active=norm>1e-8
    unit=force[active]/norm[active,None]
    ax.quiver(grid[active,0],grid[active,1],unit[:,0],unit[:,1],color='purple',alpha=.25,angles='xy',scale_units='xy',scale=1.7,width=.003)
   for side,color in [('left','tab:orange'),('right','tab:blue')]:
    candidate=result['candidates'].get(side)
    if not candidate:continue
    q=local(candidate['points']);ax.plot(*q.T,color=color,lw=1.4,label=f'{side}: '+('feasible' if candidate['geometry_feasible'] else 'REJECTED'))
   selected=result['selected_side']
   if selected:
    candidate=result['candidates'][selected];q=local(candidate['points']);ax.plot(*q.T,color='green',lw=3,label='Selected geometry (UNAPPROVED)')
    ref,station,normal=apf.reference(row['path']);obs_stations=[float(np.argmin(np.linalg.norm(ref-np.asarray(t['observed_map_xy_m']),axis=1))) for t in tracks]
    first_return=int(max(obs_stations,default=len(q)-1));ax.plot(*q[first_return:].T,color='magenta',lw=3,label='Return interval')
    for index in np.linspace(0,len(q)-1,5).astype(int):
     direction=q[min(index+1,len(q)-1)]-q[max(0,index-1)];direction/=max(np.linalg.norm(direction),1e-9);normal=np.array([-direction[1],direction[0]])
     corners=[q[index]+direction*x+normal*y for x,y in [(-2.9,-1.4),(2.9,-1.4),(2.9,1.4),(-2.9,1.4)]];ax.add_patch(Polygon(corners,fill=False,ec='green',alpha=.35))
   lines=[]
   for side,candidate in result['candidates'].items():lines.append(f"{side}: clearance={candidate['known_obstacle_clearance_m']:.3f}m, k={candidate['max_curvature_1pm']:.3f}/m\n"+', '.join(x for x in candidate['rejection_reasons'] if x!='ROAD_AND_PERCEPTION_UNVERIFIED'))
   ax.set_title(profile+'\n'+'\n'.join(lines),fontsize=9);ax.set_xlabel('Forward from ego (m)');ax.set_ylabel('Left from ego (m)');ax.grid(alpha=.2);ax.axis('equal');ax.legend(fontsize=7,loc='best')
  fig.suptitle(title+'\nSHADOW_ONLY | approved=false | arrows show normalized direction, not force magnitude',fontsize=12)
  for ext in ['png','svg']:fig.savefig(root/(name+'.'+ext),dpi=160)
  plt.close(fig)
 figure(by_name['A_front'],'A_straight','A: SYNTHETIC straight path + stationary center obstacle')
 figure(by_name['B_front'],'B_curve','B: SYNTHETIC curved path + stationary center obstacle')
 recorded=[json.loads(x) for x in (root/'recorded.jsonl').read_text().splitlines()] if (root/'recorded.jsonl').exists() else []
 if recorded:
  row=next(r for r in recorded if r['result']['profiles']['baseline']['candidates']);figure(row,'C_recorded','C: REAL RECORDED geometry | input accuracy UNKNOWN | both profiles rejected')
 fig,ax=plt.subplots(figsize=(10,4),layout='constrained');dist=np.r_[np.linspace(0,1.4,40),np.linspace(1.401,8,600)]
 tracks=lambda x:[dict(id=1,observed_map_xy_m=[float(x),0.],radius_m=.35,uncertainty_m=.1)]
 for padding,label in [(0.,'Original point objective'),(1.4,'Diagnostic footprint objective')]:
  mag=[field_sample([0,0],tracks(x),padding=padding)['magnitude'] for x in dist];ax.plot(dist,mag,label=label)
 ax.axvspan(0,1.4,color='red',alpha=.12,label='Original flat floor: zero gradient');ax.axvline(6.25,color='gray',ls='--',label='Original center-distance cutoff 6.25m')
 ax.set_yscale('symlog',linthresh=.01);ax.set_ylim(0,25000);ax.set_xlabel('Obstacle center distance from test point (m)');ax.set_ylabel('Repulsive magnitude (potential units, NOT N)');ax.set_title('SYNTHETIC point-field sweep | clipped potential has a flat near-obstacle region');ax.grid(alpha=.2);ax.legend(fontsize=8)
 for ext in ['png','svg']:fig.savefig(root/('force_distance.'+ext),dpi=160)
 plt.close(fig)
if __name__=='__main__':main()
