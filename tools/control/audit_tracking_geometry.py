#!/usr/bin/env python3
"""Read-only recorded-route geometry audit; eligibility is not observed activation."""
import argparse,bisect,json,math,statistics
from pathlib import Path
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.local_path_planner import LocalPathPlanner
from edgenode_planning.corner_speed_planner import CornerSpeedPlanner


def audit(directory,map_dir):
    metadata=json.loads((directory/'metadata.json').read_text())
    params=metadata['parameters_before']['/planning_node']
    paths={v['path_id']:v['points'] for line in (directory/'paths.jsonl').open() for v in [json.loads(line)]}
    msg=next(json.loads(line)['message'] for line in (directory/'messages.jsonl').open()
             if json.loads(line)['topic']=='/planning/global_path')
    points=paths[msg['path_id']];planner=DijkstraPlanner(map_dir)
    goals=params.get('route_node_ids') or [params['goal_node_id']]
    routes=[]
    for link,record in planner.links_by_id.items():
        if math.dist(record['points'][0],points[0])>1e-5:continue
        r=planner.plan_route(link,goals)
        if r and len(r['points'])==len(points) and all(math.dist(a,b)<1e-5 for a,b in zip(r['points'],points)):
            routes.append(r)
    if len(routes)!=1:raise ValueError('Recorded global route could not be uniquely reconstructed')
    route=routes[0];lengths=[math.dist(a[:2],b[:2]) for a,b in zip(points,points[1:])]
    arcs=[0.]
    for d in lengths:arcs.append(arcs[-1]+d)
    headings=[math.atan2(b[1]-a[1],b[0]-a[0]) for a,b,d in zip(points,points[1:],lengths) if d>1e-9]
    changes=[abs(math.degrees(math.atan2(math.sin(b-a),math.cos(b-a)))) for a,b in zip(headings,headings[1:])]
    lp=LocalPathPlanner();sp=CornerSpeedPlanner();samples=[];runs=[];run=None;spatial_arcs=[]
    # This is an upper bound: omit pose noise, entry stability and callback timing.
    speed=50.;candidate=10.;required=max(20.,speed/3.6*3+candidate+5)
    for s in range(0,int(arcs[-1]-3),5):
        i=min(len(points)-2,bisect.bisect_right(arcs,s)-1)
        while lengths[i]<=1e-9:i+=1
        f=(s-arcs[i])/lengths[i];pos=[a+f*(b-a) for a,b in zip(points[i],points[i+1])]
        local=lp.extract(points,*pos[:2],previous_index=i,previous_arc_m=float(s))
        profile=sp.plan(points,float(s),local['points'],50.) if local else None
        eligible=bool(profile and max(profile['global_max_curvature'],profile['local_max_curvature'])<.002
                      and profile['preview_distance_m']>=required)
        spatial=bool(profile and max(profile['straight_global_curvature'],profile['straight_local_curvature'])<.002
                     and profile['straight_support_m']>=required) if profile and profile['straight_global_curvature'] is not None and profile['straight_local_curvature'] is not None else False
        if spatial:spatial_arcs.append(s)
        samples.append(dict(arc_m=s,geometry_eligible=eligible,spatial_geometry_eligible=spatial,profile=profile))
        if eligible:
            if run is None:run=[float(s),min(float(s+5),arcs[-1])]
            else:run[1]=min(float(s+5),arcs[-1])
        elif run is not None:runs.append(run);run=None
    if run is not None:runs.append(run)
    gaps=[math.dist(planner.links_by_id[a]['points'][-1],planner.links_by_id[b]['points'][0])
          for a,b in zip(route['link_ids'],route['link_ids'][1:])]
    return dict(start_link=route['start_link_id'],waypoints=goals,length_m=arcs[-1],point_count=len(points),
        raw_spacing_m=dict(min=min(lengths),median=statistics.median(lengths),max=max(lengths)),
        max_raw_heading_step_deg=max(changes,default=0.),max_link_boundary_gap_m=max(gaps,default=0.),
        straight_geometry_runs_m=runs,geometry_eligible_length_m=sum(b-a for a,b in runs),
        geometry_eligible_fraction=sum(b-a for a,b in runs)/arcs[-1],
        spatial_candidate_arcs_m=spatial_arcs,spatial_candidate_sampled_length_m=len(spatial_arcs)*5.,
        modeled_speed_kmh=speed,required_support_m=required,sample_step_m=5.,samples=samples,
        limitation='Recorded MGeo geometry, sampled every 5m. Necessary geometry gates only, not observed Control activation or steering improvement.')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path)
    p.add_argument('--mgeo-dir',default='/workspace/local_data/kcity_mgeo');p.add_argument('--output',required=True,type=Path)
    a=p.parse_args();result=audit(a.directory,a.mgeo_dir);a.output.mkdir(parents=True,exist_ok=False)
    (a.output/'geometry.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='samples'},indent=2))
