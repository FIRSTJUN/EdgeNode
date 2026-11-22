#!/usr/bin/env python3
"""Real-map pairwise profiles and plots; no ROS publishers or vehicle changes."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import statistics
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'ros2_ws/src/edgenode_planning'))
from edgenode_planning.map_matcher import MapMatcher,angle_difference_deg
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.lane_structure import LaneStructureAnalyzer,unknown
from edgenode_planning.adjacent_candidates import AdjacentCandidateAnalyzer,TARGET_LINKS
from edgenode_planning.lane_policy import LanePolicyStore,map_fingerprint


def analyze(args):
    args.output.mkdir(parents=True,exist_ok=True)
    m=MapMatcher(args.map_dir);p=DijkstraPlanner(args.map_dir);a=LaneStructureAnalyzer(m,p)
    candidates=AdjacentCandidateAnalyzer(a);g=a.geometry
    policy=LanePolicyStore(ROOT/'ros2_ws/src/edgenode_planning/config/lane_policy.kcity_route.json',args.map_dir,a)
    report=dict(kind='OFFLINE_ACTUAL_KCITY_MAP; CANDIDATE_GEOMETRY_NOT_CHANGE_PERMISSION',
        map_fingerprint=map_fingerprint(args.map_dir),profile_build_seconds=candidates.profile_build_seconds,
        profile_scope=list(candidates.profiles),links={},reference_link='A219BS010404',reference_samples=[],
        profiles=candidates.profiles,query_timing_ms={})
    for key in TARGET_LINKS:
        link=p.links_by_id[key];length=g.curves[key][1][-1];samples=[];curvatures=[]
        for station in sorted(set([float(i) for i in range(math.ceil(length))]+[length])):
            center=g.sample(key,station);lo=max(0.,station-2.);hi=min(length,station+2.)
            h0=g.sample(key,lo)['heading'];h1=g.sample(key,hi)['heading']
            curvature=math.radians((h1-h0+180.)%360.-180.)/(hi-lo) if hi>lo else 0.
            samples.append(dict(station_m=station,heading_deg=center['heading'],curvature_rad_per_m=curvature))
            curvatures.append(abs(curvature))
        nodes={}
        for node in (link['from_node_idx'],link['to_node_idx']):
            nodes[node]=dict(incoming=sorted(k for k in a.valid if p.links_by_id[k]['to_node_idx']==node),
                            outgoing=sorted(k for k in a.valid if p.links_by_id[k]['from_node_idx']==node))
        report['links'][key]=dict(length_xy_m=length,declared_length_m=link['link_length'],
            from_node_idx=link['from_node_idx'],to_node_idx=link['to_node_idx'],nodes=nodes,
            raw_left=link.get('left_lane_change_dst_link_idx'),raw_right=link.get('right_lane_change_dst_link_idx'),
            heading_start_deg=samples[0]['heading_deg'],heading_end_deg=samples[-1]['heading_deg'],
            maximum_abs_curvature_rad_per_m=max(curvatures),samples=samples,points=link['points'])
    times=[];decisions=[]
    key=report['reference_link']
    for row in report['links'][key]['samples']:
        station=row['station_m'];source=g.sample(key,station);sides={}
        start=time.perf_counter_ns();query=candidates.query(key,station);times.append((time.perf_counter_ns()-start)/1e6)
        for side,other in (('left','A219BS010403'),('right','A219BS010405')):
            target=g.project(other,source['point']);theta=math.radians(source['heading'])
            dx,dy=target['point'][0]-source['point'][0],target['point'][1]-source['point'][1]
            sides[side]=dict(link_id=other,lateral_m=math.cos(theta)*dy-math.sin(theta)*dx,
                longitudinal_m=math.cos(theta)*dx+math.sin(theta)*dy,
                heading_diff_deg=angle_difference_deg(source['heading'],target['heading']),
                target_station_m=target['station'],classification=query[side])
        report['reference_samples'].append(dict(station_m=station,sides=sides))
        # Observe current draft policy without feeding a candidate back into it.
        base=unknown('OFFLINE_PROFILE_TEST');base.update(current_link_id=key,map_match_status='MATCHED')
        pose=(source['point'][0],source['point'][1],math.radians(source['heading']))
        old=policy.apply(base,pose);annotated=candidates.annotate(old,pose)
        if any(annotated[k]!=old[k] for k in old):raise ValueError('EXISTING_POLICY_DIAGNOSTIC_CHANGED')
        decisions.append(annotated['obstacle_policy'])
    report['query_timing_ms']=dict(median=statistics.median(times),p95=sorted(times)[int(.95*(len(times)-1))],maximum=max(times))
    report['policy_results']=dict(Counter(decisions))
    (args.output/'analysis.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    summary=dict(map_hash=report['map_fingerprint']['digest'],links={k:{name:v for name,v in value.items() if name not in ('samples','points')} for k,value in report['links'].items()},
        candidate_intervals={k:{side:[i for i in profile['intervals'][side] if i['status']=='ADJACENT_CANDIDATE'] for side in ('left','right')} for k,profile in candidates.profiles.items()},
        reference_status_counts={side:dict(Counter(r['sides'][side]['classification']['status'] for r in report['reference_samples'])) for side in ('left','right')},
        policy_results=report['policy_results'],profile_build_seconds=report['profile_build_seconds'],query_timing_ms=report['query_timing_ms'])
    (args.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2))


def plot(args):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    report=json.loads((args.output/'analysis.json').read_text());key=report['reference_link'];rows=report['reference_samples']
    colors={'A219BS010404':'#2563eb','A219BS010403':'#15965b','A219BS010405':'#ea8614'}
    fig=plt.figure(figsize=(16,11));grid=fig.add_gridspec(3,2,width_ratios=[1,1.5])
    ax=fig.add_subplot(grid[:,0]);left=fig.add_subplot(grid[0,1]);right=fig.add_subplot(grid[1,1]);status=fig.add_subplot(grid[2,1])
    for link_id,link in report['links'].items():
        points=link['points'];color=colors[link_id]
        ax.plot([p[0] for p in points],[p[1] for p in points],color=color,lw=2,label=link_id)
        for suffix,index in (('start',0),('end',-1)):
            p=points[index];node=link['from_node_idx'] if index==0 else link['to_node_idx'];context=link['nodes'][node]
            branch=len(context['incoming'])>1 or len(context['outgoing'])>1
            ax.scatter(p[0],p[1],marker='X' if branch else 'o',color='red' if branch else color,s=50)
            ax.annotate(link_id[-3:]+' '+suffix,(p[0],p[1]),fontsize=8)
        j=len(points)//2;a,b=points[j-1:j+1];ax.annotate('',xy=b[:2],xytext=a[:2],arrowprops=dict(arrowstyle='->',color=color,lw=2))
    current=report['links'][key]['points']
    # Marks use reference-link samples, not an invented lateral-offset curve.
    from edgenode_planning.lane_geometry import LaneGeometry
    links={k:dict(v,idx=k) for k,v in report['links'].items()};g=LaneGeometry(links,set(links))
    for row in rows:
        point=g.sample(key,row['station_m'])['point']
        if row['station_m']%10==0:ax.annotate(str(int(row['station_m']))+'m',point[:2],fontsize=7)
        for side,other in (('left','A219BS010403'),('right','A219BS010405')):
            if row['sides'][side]['classification']['status']=='ADJACENT_CANDIDATE':
                target=g.project(other,point)['point']
                ax.scatter(target[0],target[1],color=colors[other],s=16)
    ax.set_aspect('equal');ax.grid(alpha=.2);ax.set_xlabel('Local map X (m)');ax.set_ylabel('Local map Y (m)')
    ax.set_title('Actual MGeo geometry: red X = branch/merge topology');ax.legend(fontsize=9)
    stations=[r['station_m'] for r in rows]
    for side,chart,color in (('left',left,colors['A219BS010403']),('right',right,colors['A219BS010405'])):
        chart.plot(stations,[r['sides'][side]['lateral_m'] for r in rows],color=color,label=side+' signed separation')
        for i in report['profiles'][key]['intervals'][side]:
            chart.axvspan(i['start_s'],i['end_s'],color=color if i['status']=='ADJACENT_CANDIDATE' else 'gray',alpha=.15 if i['status']=='ADJACENT_CANDIDATE' else .05)
        rejected=[r for r in rows if any(p['reason']=='LATERAL_SPACING_VARIATION' for p in r['sides'][side]['classification'].get('evidence',{}).get('rejected_pairs',[]))]
        chart.scatter([r['station_m'] for r in rejected],[r['sides'][side]['lateral_m'] for r in rejected],marker='x',color='red',s=13,label='existing width-variation rejection')
        chart.set_ylabel('Signed lateral gap (m)');chart.set_xlabel('404 source station (m)');chart.grid(alpha=.2);chart.legend(fontsize=8)
    for side,y,color in (('left',1,colors['A219BS010403']),('right',0,colors['A219BS010405'])):
        for i in report['profiles'][key]['intervals'][side]:
            status.broken_barh([(i['start_s'],i['end_s']-i['start_s'])],(y-.2,.4),facecolors=color if i['status']=='ADJACENT_CANDIDATE' else '#aaa' if i['status']=='AMBIGUOUS' else '#eee')
    status.set_yticks([0,1],['right','left']);status.set_xlabel('404 source station (m)');status.set_title('Candidate only; legal permission UNKNOWN; existing STOP unchanged')
    status.legend(handles=[Patch(color=colors['A219BS010403'],label='left candidate'),Patch(color=colors['A219BS010405'],label='right candidate'),Patch(color='#aaa',label='ambiguous'),Patch(color='#eee',label='no adjacent evidence')],fontsize=8)
    fig.tight_layout();fig.savefig(args.output/'adjacent_map_and_gaps.png',dpi=150);fig.savefig(args.output/'adjacent_map_and_gaps.svg');plt.close(fig)
    fig,axes=plt.subplots(2,1,figsize=(12,8))
    for link_id,link in report['links'].items():
        samples=link['samples'];axes[0].plot([r['station_m'] for r in samples],[r['heading_deg'] for r in samples],label=link_id,color=colors[link_id])
        axes[1].plot([r['station_m'] for r in samples],[r['curvature_rad_per_m'] for r in samples],label=link_id,color=colors[link_id])
    axes[0].set_ylabel('ENU heading (deg)');axes[1].set_ylabel('Signed curvature (rad/m)')
    for ax in axes:ax.set_xlabel('Each link own XY station (m)');ax.grid(alpha=.2);ax.legend()
    fig.suptitle('Original polylines; curvature is 4m finite-difference heading diagnostic')
    fig.tight_layout();fig.savefig(args.output/'heading_and_curvature.png',dpi=150);plt.close(fig)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--map-dir',type=Path,default=ROOT/'local_data/kcity_mgeo')
    p.add_argument('--output',type=Path,required=True);p.add_argument('--plot',action='store_true');args=p.parse_args()
    plot(args) if args.plot else analyze(args)


if __name__=='__main__':main()
