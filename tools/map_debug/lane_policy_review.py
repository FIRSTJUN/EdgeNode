#!/usr/bin/env python3
"""Prepare a recorded-route review bundle or validate an evidence-bound policy."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import shutil
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'ros2_ws/src/edgenode_planning'))
sys.path.insert(0,str(ROOT/'tools/map_conversion'))
from edgenode_planning.map_matcher import MapMatcher
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.lane_structure import LaneStructureAnalyzer
from edgenode_planning.lane_policy import LanePolicyStore, map_fingerprint
from convert_ngii import read_dbf, read_shapes, check_crs


def boundaries(map_dir,rows):
    """Read source B2 vectors in the established local map frame; no code decoding."""
    try:
        info=json.loads((map_dir/'global_info.json').read_text())
        source=Path(info['source_directory']);origin=info['local_origin_in_global']
        check_crs(source/'B2_SURFACELINEMARK.prj')
        attrs=read_dbf(source/'B2_SURFACELINEMARK.dbf','cp949')
        shapes,_=read_shapes(source/'B2_SURFACELINEMARK.shp',13)
        if len(shapes)!=len(attrs):raise ValueError('B2 record count mismatch')
        points=[p for row in rows for p in row['points']]
        x0,x1=min(p[0] for p in points)-50,max(p[0] for p in points)+50
        y0,y1=min(p[1] for p in points)-50,max(p[1] for p in points)+50
        vectors=[]
        for attr,shape in zip(attrs,shapes):
            local=[[p[0]-origin[0],p[1]-origin[1]] for p in shape]
            if max(p[0] for p in local)<x0 or min(p[0] for p in local)>x1 or max(p[1] for p in local)<y0 or min(p[1] for p in local)>y1:continue
            vectors.append(dict(id=attr['ID'],type=attr['Type'],kind=attr['Kind'],points=local))
        return dict(status='SOURCE_BOUNDARY_VECTORS_NOT_LEGAL_PERMISSION',vectors=vectors,
                    source=str(source),shp_sha256=hashlib.sha256((source/'B2_SURFACELINEMARK.shp').read_bytes()).hexdigest())
    except (OSError,ValueError,KeyError) as exc:
        return dict(status='UNAVAILABLE',reason=str(exc),vectors=[])


def load_map(directory):
    matcher=MapMatcher(directory);planner=DijkstraPlanner(directory)
    return planner,LaneStructureAnalyzer(matcher,planner)


def prepare(args):
    planner,analyzer=load_map(args.map_dir)
    record=json.loads(args.route_record.read_text());route=record.get('route',record)
    if not isinstance(route,dict) or not route.get('link_ids'):
        raise ValueError('No recorded ordered link IDs. A replacement driving route is not generated.')
    _,error=analyzer._route_owner(route,dict(progress_segment_index=0))
    if error:raise ValueError(error)
    fingerprint=map_fingerprint(args.map_dir);digest=fingerprint['digest']
    args.output_dir.mkdir(parents=True,exist_ok=True)
    rows=[];policies=[]
    for index,key in enumerate(route['link_ids']):
        link=planner.links_by_id[key];length=analyzer.lengths[key];g=analyzer.geometry
        sample=g.sample(key,length/2);estimate=g.estimate(key,sample['point'])
        left=estimate['left'];right=estimate['right']
        neighbors=estimate['evidence']['same_direction_candidate_ids']
        row=dict(route_index=index,link_id=key,length_xy_m=length,declared_length_m=link['link_length'],
            from_node_idx=link['from_node_idx'],to_node_idx=link['to_node_idx'],heading_at_midpoint_deg=sample['heading'],
            geometric_lane_count=estimate['count'],geometry_reason=estimate['reason'],
            left_candidate=left,right_candidate=right,same_direction_candidates=neighbors,
            raw_left_reference=link.get('left_lane_change_dst_link_idx'),raw_right_reference=link.get('right_lane_change_dst_link_idx'),
            branch_at_start=analyzer.incoming[link['from_node_idx']]>1 or analyzer.outgoing[link['from_node_idx']]>1,
            branch_at_end=analyzer.incoming[link['to_node_idx']]>1 or analyzer.outgoing[link['to_node_idx']]>1,
            intersection_status=link.get('is_intersection'),geometry=estimate['evidence'],
            explicit_permission_present=any(type(link.get('can_move_'+s+'_lane')) is bool for s in ('left','right')),
            points=link['points'])
        rows.append(row)
        if any(p['link_id']==key for p in policies):continue
        policies.append(dict(policy_id=f'route-{index:02d}-{key}',map_hash=digest,link_id=key,
            s_start_m=0.,s_end_m=length,same_direction_lane_count=None,
            left_adjacent_link_id=left,right_adjacent_link_id=right,
            lane_change_permission=dict(left='UNKNOWN',right='UNKNOWN'),is_intersection=None,
            proposed_lane_count=estimate['count'],
            evidence=[dict(kind='GEOMETRY_ESTIMATE',source='route_inventory.json',route_index=index,
                           note='Not independent evidence; never VERIFIED automatically')],
            verification=dict(status='UNKNOWN',reviewer=None,reviewed_at=None,checks={})))
    one=next((r for r in rows if r['length_xy_m']>=30 and r['geometry_reason']=='NO_SUPPORTED_NEIGHBOR_IS_NOT_SINGLE_LANE_PROOF'),None)
    two=next((r for r in rows if r['geometric_lane_count']==2),None)
    cases=[dict(link_id=r['link_id'],proposed_count=n,status='REQUIRES_MORAI_CONFIRMATION',
                reason='Hypothesis only; absence of neighbors is not single-lane proof' if n==1 else 'Geometry only')
           for n,r in ((1,one),(2,two)) if r]
    payload=dict(schema_version=1,map_hash=digest,map_fingerprint=fingerprint,
        route_source=dict(kind='RECORDED_EXISTING_GLOBAL_ROUTE',file=str(args.route_record),
            sha256=hashlib.sha256(args.route_record.read_bytes()).hexdigest(),active_route_confirmed=False,
            link_ids=route['link_ids'],route_node_ids=record.get('route_node_ids')),
        policies=policies)
    inventory=dict(map_hash=digest,route_source=payload['route_source'],link_count=len(rows),
        total_xy_length_m=sum(r['length_xy_m'] for r in rows),
        geometry_count_distribution=dict(Counter(str(r['geometric_lane_count']) for r in rows)),
        review_cases=cases,links=rows)
    (args.output_dir/'route_inventory.json').write_text(json.dumps(inventory,indent=2)+'\n')
    (args.output_dir/'lane_policy.draft.json').write_text(json.dumps(payload,indent=2)+'\n')
    if args.policy_output:
        if args.policy_output.exists():raise ValueError('Refusing to overwrite an existing policy; review/merge explicitly')
        args.policy_output.write_text(json.dumps(payload,indent=2)+'\n')
    # Existing camera is supplied as an unregistered reference, never attached
    # automatically to an arbitrary route link or promoted to measurement truth.
    reference=ROOT/'local_data/lane_input_evidence_20261111/reference_bundle'
    if (reference/'reference_camera.jpg').is_file():
        shutil.copyfile(reference/'reference_camera.jpg',args.output_dir/'historical_camera.jpg')
        shutil.copyfile(reference/'bundle.json',args.output_dir/'historical_camera_metadata.json')
    data=dict(policy=payload,inventory=inventory,
        boundaries=boundaries(args.map_dir,rows),
        links={key:dict(points=link['points']) for key,link in planner.links_by_id.items()},
        historical_camera=dict(image='historical_camera.jpg',metadata='historical_camera_metadata.json',
            status='UNREGISTERED_HISTORICAL_REFERENCE; NOT_SELECTED_LINK_EVIDENCE'))
    template=Path(__file__).with_name('lane_policy_review.html').read_text()
    encoded=json.dumps(data,ensure_ascii=True).replace('<','\\u003c')
    (args.output_dir/'review.html').write_text(template.replace('__REVIEW_DATA__',encoded))
    (args.output_dir/'boundary_manifest.json').write_text(json.dumps({k:v for k,v in data['boundaries'].items() if k!='vectors'},indent=2)+'\n')
    print(json.dumps({k:v for k,v in inventory.items() if k!='links'},indent=2))


def main():
    parser=argparse.ArgumentParser(description=__doc__);sub=parser.add_subparsers(dest='command',required=True)
    p=sub.add_parser('prepare');p.add_argument('--map-dir',type=Path,required=True)
    p.add_argument('--route-record',type=Path,required=True);p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--policy-output',type=Path)
    p=sub.add_parser('validate');p.add_argument('--map-dir',type=Path,required=True);p.add_argument('--policy',type=Path,required=True)
    args=parser.parse_args()
    if args.command=='prepare':prepare(args)
    else:
        _,analyzer=load_map(args.map_dir);store=LanePolicyStore(args.policy,args.map_dir,analyzer)
        counts=Counter(p['verification']['status'] for p in store.entries)
        print(json.dumps(dict(status=store.status,error=store.error,map_hash=store.map_hash,
                              policy_file_sha256=store.policy_hash,verification_counts=dict(counts)),indent=2))
        if store.status!='LOADED':sys.exit(1)


if __name__=='__main__':main()
