#!/usr/bin/env python3
"""Offline directed-route joint verification. No ROS node or drive commands."""
import argparse
from bisect import bisect_right
import json
import math
from pathlib import Path

from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.local_path_planner import LocalPathPlanner
from edgenode_planning.progress_recovery import recover_progress
from edgenode_planning.speed_planner import SpeedPlanner
from edgenode_planning.corner_speed_planner import CornerSpeedPlanner
from route_extension_candidates import audit,length


def verify(map_dir,start,via,goal):
    planner=DijkstraPlanner(map_dir)
    whole=planner.plan_route(start,[via,goal]);first=planner.plan(start,via)
    if not whole or not first:raise ValueError('No directed waypoint itinerary')
    metrics=audit(planner,whole)
    next_link=whole['link_ids'][len(first['link_ids'])]
    second=planner.plan(next_link,goal)
    if not second or whole['link_ids']!=first['link_ids']+second['link_ids']:
        raise ValueError('Route legs do not join as the existing directed itinerary')
    if first['points'][-1]!=second['points'][0]:raise ValueError('Non-shared joint')
    expected=first['points']+second['points'][1:]
    if whole['points']!=expected:raise ValueError('Joint point concatenation mismatch')
    joint=first['points'][-1];points=whole['points']
    if points.count(joint)!=1:raise ValueError('Ambiguous repeated joint')
    arcs=[0.]
    for a,b in zip(points,points[1:]):arcs.append(arcs[-1]+math.dist(a[:2],b[:2]))
    joint_arc=length(first['points'])
    local_planner=LocalPathPlanner();previous_index=previous_arc=None;trials=[]
    for delta in (-1.,-.5,-.1,0.,.1,.5,1.):
        wanted=joint_arc+delta;i=min(len(points)-2,bisect_right(arcs,wanted)-1)
        t=(wanted-arcs[i])/(arcs[i+1]-arcs[i])
        pose=[a+t*(b-a) for a,b in zip(points[i],points[i+1])]
        local=local_planner.extract(points,*pose[:2],previous_index=previous_index,previous_arc_m=previous_arc)
        if not local or local['nearest_distance_m']>2:raise ValueError('Local joint tracking invalid')
        if not local['progress_arc_m']>=wanted-1e-6:raise ValueError('Global arc reset at joint')
        corner=CornerSpeedPlanner().plan(points,local['progress_arc_m'],local['points'],50.)
        if not SpeedPlanner().plan(local['points']) or not corner or corner['target_speed_kmh']<=0:
            raise ValueError('Speed geometry invalid or zero at intermediate waypoint')
        if math.dist(local['points'][-1][:2],joint[:2])<1.:
            raise ValueError('Local path terminates at joint')
        previous_index,previous_arc=local['nearest_index'],local['progress_arc_m']
        trials.append(dict(delta_from_joint_m=delta,index=previous_index,global_arc_m=previous_arc,
                           path_error_m=local['nearest_distance_m'],local_points=len(local['points']),
                           corner_recommended_kmh=corner['target_speed_kmh']))
    a,b=planner.links_by_id[next_link]['points'][:2]
    yaw=math.atan2(b[1]-a[1],b[0]-a[0])
    recovered=recover_progress(whole,planner.links_by_id,next_link,(joint[0],joint[1],yaw))
    if abs(recovered['arc_m']-joint_arc)>1e-6:raise ValueError('Recovery uses leg-local instead of global arc')
    return dict(start_link_id=start,route_node_ids=[via,goal],goal_node_id=goal,
                first_length_m=length(first['points']),second_length_m=length(second['points']),
                total_length_m=length(points),joint_xyz=joint,joint_global_index=points.index(joint),
                joint_global_arc_m=joint_arc,consecutive_duplicates=sum(a==b for a,b in zip(points,points[1:])),
                metrics=metrics,trials=trials,recovery={k:v for k,v in recovered.items() if k!='local_points'},
                ideal_minimum_seconds_at_50_kmh=length(points)/(50/3.6),
                route=whole,limitation='Offline geometry and mocked FSM tests only; no MORAI driving.')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mgeo-dir',default='/workspace/local_data/kcity_mgeo')
    parser.add_argument('--start-link',default='A219BS010380')
    parser.add_argument('--via',default='A119BS010245');parser.add_argument('--goal',default='A119BS010208')
    parser.add_argument('--output',required=True,type=Path);a=parser.parse_args()
    result=verify(a.mgeo_dir,a.start_link,a.via,a.goal)
    a.output.mkdir(parents=True,exist_ok=False)
    (a.output/'verification.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='route'},indent=2))


if __name__=='__main__':main()
