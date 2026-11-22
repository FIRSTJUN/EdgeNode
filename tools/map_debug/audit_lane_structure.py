#!/usr/bin/env python3
"""Probe actual map geometry, not live vehicle poses or measured road truth."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import statistics
import sys
import time

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'ros2_ws/src/edgenode_planning'))
from edgenode_planning.map_matcher import MapMatcher
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.local_path_planner import LocalPathPlanner
from edgenode_planning.lane_structure import LaneStructureAnalyzer


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_dir',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    matcher=MapMatcher(args.map_dir);planner=DijkstraPlanner(args.map_dir);projector=LocalPathPlanner()
    analyzer=LaneStructureAnalyzer(matcher,planner,projector)
    records=[];durations=[]
    for key,link in sorted(planner.links_by_id.items()):
        if key not in analyzer.valid:continue
        points=link['points'];segment=max(0,min(len(points)-2,(len(points)-1)//2))
        a,b=points[segment:segment+2]
        pose=((a[0]+b[0])/2,(a[1]+b[1])/2,math.atan2(b[1]-a[1],b[0]-a[0]))
        matcher.previous_link_id=None
        match=matcher.match(pose[0],pose[1],math.degrees(pose[2]))
        route=planner.plan(key,link['to_node_idx'])
        local=projector.extract(route['points'],*pose[:2]) if route else None
        start=time.perf_counter_ns()
        result=analyzer.evaluate(pose,match,route,local)
        durations.append((time.perf_counter_ns()-start)/1e6)
        records.append(dict(probed_link_id=key,probe_pose=pose,result=result))
    raw=list(planner.links_by_id.values())
    report=dict(validation_kind='OFFLINE_REAL_MAP_GEOMETRY_PROBES_NOT_LIVE_VEHICLE_OR_SURVEY',
        map_dir=str(args.map_dir),map_sha256={name:hashlib.sha256((args.map_dir/name).read_bytes()).hexdigest()
            for name in ('node_set.json','link_set.json')},link_count=len(raw),
        metadata=dict(missing_section=sum(not analyzer._metadata(v)[0] for v in raw),
            explicit_drivable=sum(type(v.get('drivable')) is bool for v in raw),
            explicit_intersection=sum(type(v.get('is_intersection')) is bool for v in raw),
            explicit_left_permission=sum(type(v.get('can_move_left_lane')) is bool for v in raw),
            explicit_right_permission=sum(type(v.get('can_move_right_lane')) is bool for v in raw),
            left_reference=sum(bool(v.get('left_lane_change_dst_link_idx')) for v in raw),
            right_reference=sum(bool(v.get('right_lane_change_dst_link_idx')) for v in raw)),
        statuses=dict(Counter(r['result']['lane_structure_status'] for r in records)),
        policies=dict(Counter(r['result']['obstacle_policy'] for r in records)),
        reasons=dict(Counter(r['result']['reason'] for r in records)),
        known_counts=dict(Counter(str(r['result']['same_direction_lane_count']) for r in records
            if r['result']['same_direction_lane_count'] is not None)),
        offline_analyzer_ms=dict(median=statistics.median(durations),p95=sorted(durations)[int(.95*(len(durations)-1))],
            maximum=max(durations)),records=records)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='records'},indent=2))


if __name__=='__main__':main()
