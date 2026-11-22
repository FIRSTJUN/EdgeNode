#!/usr/bin/env python3
"""Evidence inspection for two actual K-City links; no runtime detection changes.

Reuses stored map geometry and existing estimators. Review intervals indicate
changes in measured evidence/support, not independently verified road changes.
"""
import argparse
from collections import Counter
import copy
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'ros2_ws/src/edgenode_planning'))
sys.path.insert(0,str(ROOT/'tools/map_conversion'))
from edgenode_planning.map_matcher import MapMatcher,angle_difference_deg
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.lane_structure import LaneStructureAnalyzer
from edgenode_planning.lane_policy import map_fingerprint
from convert_ngii import read_dbf,read_shapes,check_crs

TARGETS=('A219BS010380','A219BS010404')


def analyze(args):
    directory=args.map_dir;out=args.output;out.mkdir(parents=True,exist_ok=True)
    matcher=MapMatcher(directory);planner=DijkstraPlanner(directory);a=LaneStructureAnalyzer(matcher,planner);g=a.geometry
    info=json.loads((directory/'global_info.json').read_text());source=Path(info['source_directory']);origin=info['local_origin_in_global']
    check_crs(source/'B2_SURFACELINEMARK.prj')
    records=read_dbf(source/'B2_SURFACELINEMARK.dbf','cp949');shapes,_=read_shapes(source/'B2_SURFACELINEMARK.shp',13)
    if len(records)!=len(shapes):raise ValueError('BOUNDARY_RECORD_COUNT_MISMATCH')
    camera_dir=ROOT/'local_data/lane_input_evidence_20261111/reference_bundle'
    bundle=json.loads((camera_dir/'bundle.json').read_text());t=bundle['T_map_base_at_image']
    image=camera_dir/bundle['reference_image'];image_hash=hashlib.sha256(image.read_bytes()).hexdigest()
    if image_hash!=bundle['reference_image_sha256']:raise ValueError('REFERENCE_IMAGE_HASH_MISMATCH')
    ego=(t[0][3],t[1][3],math.degrees(math.atan2(t[1][0],t[0][0])))
    image_match=matcher.match(*ego)
    report=dict(validation_kind='ACTUAL_MAP_AND_RECORDED_MORAI_EVIDENCE_REVIEW; NO_INDEPENDENT_ROAD_VERIFICATION',
        map_fingerprint=map_fingerprint(directory),source_crs=info['source_crs'],local_origin=origin,
        source_boundary_hashes={name:hashlib.sha256((source/name).read_bytes()).hexdigest()
            for name in ('B2_SURFACELINEMARK.shp','B2_SURFACELINEMARK.dbf')},
        historical_image=dict(file=str(image),sha256=image_hash,stamp_ns=bundle['reference_stamp_ns'],
            recorded_ego_xy_heading_deg=ego,match=image_match,
            map_registration_verified=bundle['morai_map_registration_verified'],
            optical_transform_verified=bundle['optical_transform_verified'],
            scope='ONE_VIEW; NOT_FULL_LINK_OR_METRIC_GROUND_COVERAGE'),targets=[])
    for key in TARGETS:
        link=planner.links_by_id[key];length=a.lengths[key]
        item=dict(link_id=key,length_xy_m=length,declared_length_m=link['link_length'],attributes=link['ngii'],
            from_node_idx=link['from_node_idx'],to_node_idx=link['to_node_idx'],points=link['points'],
            utm_endpoints=[[p[0]+origin[0],p[1]+origin[1],p[2]] for p in (link['points'][0],link['points'][-1])],
            node_context={},raw_neighbors={},boundaries=[],samples=[],review_intervals=[],
            actual_same_direction_lane_count=None,lane_change_permission=dict(left='UNKNOWN',right='UNKNOWN'),
            verification_status='UNKNOWN')
        for node in (link['from_node_idx'],link['to_node_idx']):
            item['node_context'][node]=dict(incoming=sorted(k for k in a.valid if planner.links_by_id[k]['to_node_idx']==node),
                outgoing=sorted(k for k in a.valid if planner.links_by_id[k]['from_node_idx']==node))
        for side in ('left','right'):
            other=link.get(side+'_lane_change_dst_link_idx')
            if other:item['raw_neighbors'][side]=dict(link_id=other,points=planner.links_by_id[other]['points'],attributes=planner.links_by_id[other]['ngii'])
        for attr,shape in zip(records,shapes):
            if key not in (attr['L_linkID'],attr['R_linkID']):continue
            local=[[p[0]-origin[0],p[1]-origin[1],p[2]] for p in shape]
            projected=[g.project(key,p) for p in local]
            item['boundaries'].append(dict(attributes=attr,points=local,
                clamped_projected_station_span_m=[min(p['station'] for p in projected),max(p['station'] for p in projected)],
                span_status='MAP_REFERENCE_ONLY; NOT_VALIDATED_POLICY_COVERAGE',
                max_center_distance_m=max(p['distance'] for p in projected)))
        stations=sorted(set([float(v) for v in range(math.ceil(length))]+[length]))
        for station in stations:
            center=g.sample(key,station);est=g.estimate(key,center['point']);near={}
            for side,neighbor in item['raw_neighbors'].items():
                q=g.project(neighbor['link_id'],center['point']);theta=math.radians(center['heading'])
                dx,dy=q['point'][0]-center['point'][0],q['point'][1]-center['point'][1]
                near[side]=dict(link_id=neighbor['link_id'],lateral_m=math.cos(theta)*dy-math.sin(theta)*dx,
                    heading_diff_deg=angle_difference_deg(center['heading'],q['heading']),
                    station_m=q['station'],distance_m=q['distance'])
            item['samples'].append(dict(station_m=station,fraction=station/length,estimated_count=est['count'],
                reason=est['reason'],left=est['left'],right=est['right'],raw_neighbor_measurements=near,
                pair_evidence=est['evidence']['pairs']))
        # Partition where count/support changes, also isolating 10m endpoint
        # review zones. Thresholds here do not approve or modify any algorithm.
        cuts={0.,min(10.,length),max(0.,length-10.),length}
        for previous,current in zip(item['samples'],item['samples'][1:]):
            signature=lambda s:(s['estimated_count'],s['left'],s['right'],s['reason'])
            if signature(previous)!=signature(current):cuts.add(current['station_m'])
        cuts=sorted(cuts)
        for lo,hi in zip(cuts,cuts[1:]):
            rows=[s for s in item['samples'] if lo<=s['station_m']<hi]
            counts={r['estimated_count'] for r in rows}
            proposed=next(iter(counts)) if len(counts)==1 else None
            item['review_intervals'].append(dict(s_start_m=lo,s_end_m=hi,fraction_start=lo/length,fraction_end=hi/length,
                proposed_geometric_count=proposed,geometry_reasons=sorted({r['reason'] for r in rows}),
                actual_lane_count=None,verification_status='UNKNOWN',
                interpretation='EVIDENCE_REVIEW_PARTITION; NOT_PROOF_OF_CONSTANT_ACTUAL_ROAD_STRUCTURE',
                transition_resolution_m=1.))
        projection=g.project(key,ego[:2]);item['historical_image_projection']=projection
        item['image_association_status']='PLAUSIBLE_RECORDED_POSE_MATCH; REGISTRATION_UNVERIFIED' if image_match and image_match['link_id']==key else 'NO_MATCHING_IMAGE_FOUND_IN_REFERENCE_BUNDLE'
        report['targets'].append(item)
    destination=out/'target_review.json';destination.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps({t['link_id']:dict(length_m=t['length_xy_m'],review_intervals=t['review_intervals'],
          image_association=t['image_association_status']) for t in report['targets']},indent=2))


def update_policy(args):
    report=json.loads((args.output/'target_review.json').read_text());path=args.policy
    document=json.loads(path.read_text())
    if document['map_hash']!=report['map_fingerprint']['digest']:raise ValueError('MAP_HASH_MISMATCH')
    if any(p['verification']['status']=='VERIFIED' for p in document['policies'] if p['link_id'] in TARGETS):
        raise ValueError('REFUSE_TO_REPLACE_VERIFIED_POLICY')
    originals={p['link_id']:p for p in document['policies'] if p['link_id'] in TARGETS}
    digest=hashlib.sha256((args.output/'target_review.json').read_bytes()).hexdigest()
    entries=[]
    for p in document['policies']:
        if p['link_id'] not in TARGETS:entries.append(p);continue
        # Do not duplicate a previously partitioned link when rerun.
        if p['link_id'] not in originals:continue
        original=originals.pop(p['link_id']);target=next(t for t in report['targets'] if t['link_id']==p['link_id'])
        for i,interval in enumerate(target['review_intervals']):
            entry=copy.deepcopy(original)
            entry.update(policy_id=f"actual-review-{p['link_id']}-{i:02d}",s_start_m=interval['s_start_m'],s_end_m=interval['s_end_m'],
                same_direction_lane_count=None,proposed_lane_count=interval['proposed_geometric_count'],
                lane_change_permission=dict(left='UNKNOWN',right='UNKNOWN'),is_intersection=None,
                verification=dict(status='UNKNOWN',reviewer=None,reviewed_at=None,checks={}))
            for side in ('left','right'):entry[side+'_adjacent_link_id']=target['raw_neighbors'].get(side,{}).get('link_id')
            entry['evidence']=[dict(kind='MAP_AND_GEOMETRY_INSPECTION',file=str((args.output/'target_review.json').resolve()),
                sha256=digest,link_id=p['link_id'],s_start_m=interval['s_start_m'],s_end_m=interval['s_end_m'],
                note='Only map reference and estimator support reviewed. Not independent verified road evidence.')]
            entry['review_scope_note']=interval['interpretation'];entries.append(entry)
    document['policies']=entries
    backup=args.output/'policy_before.json'
    if not backup.exists():backup.write_bytes(path.read_bytes())
    path.write_text(json.dumps(document,indent=2)+'\n')


def plot(args):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import image as mpimg
    report=json.loads((args.output/'target_review.json').read_text())
    for item in report['targets']:
        fig,(ax,chart)=plt.subplots(1,2,figsize=(15,8),gridspec_kw={'width_ratios':[1.2,1]})
        points=item['points'];ax.plot([p[0] for p in points],[p[1] for p in points],label='Current centerline',color='tab:blue',lw=2)
        for side,n in item['raw_neighbors'].items():ax.plot([p[0] for p in n['points']],[p[1] for p in n['points']],label=side+' '+n['link_id'],lw=1.5)
        for b in item['boundaries']:
            p=b['points'];attr=b['attributes'];ax.plot([v[0] for v in p],[v[1] for v in p],lw=.8,label=attr['ID']+' Type='+attr['Type']+' Kind='+attr['Kind'])
        for target in (points[0],points[-1]):ax.scatter(target[0],target[1],color='black',s=25)
        # Show distance labels by interpolating the original centerline.
        cumulative=0.;next_station=0.
        for p,q in zip(points,points[1:]):
            length=math.hypot(q[0]-p[0],q[1]-p[1])
            if length<=1e-8:continue
            while next_station<=cumulative+length:
                f=(next_station-cumulative)/length;x=p[0]+f*(q[0]-p[0]);y=p[1]+f*(q[1]-p[1])
                ax.annotate(f'{next_station:.0f}m',(x,y),fontsize=7,color='navy');next_station+=20.
            cumulative+=length
        ax.set_aspect('equal');ax.set_xlabel('local map X (m)');ax.set_ylabel('local map Y (m)');ax.grid(alpha=.25)
        ax.legend(fontsize=7,loc='best');ax.set_title(item['link_id']+' — map source evidence only')
        stations=[s['station_m'] for s in item['samples']]
        values=[float('nan') if s['estimated_count'] is None else s['estimated_count'] for s in item['samples']]
        chart.step(stations,values,where='post',label='Existing geometric estimate',color='tab:orange')
        chart.scatter([s['station_m'] for s in item['samples'] if s['estimated_count'] is None],
                      [0 for s in item['samples'] if s['estimated_count'] is None],s=5,color='gray',label='UNKNOWN (drawn at 0 only)')
        for interval in item['review_intervals']:chart.axvline(interval['s_start_m'],alpha=.15,color='black')
        chart.set_yticks([0,1,2,3,4],['UNKNOWN','1','2','3','4']);chart.set_ylim(-.2,4.2)
        chart.set_xlabel('Station along original link (m)');chart.set_ylabel('Count estimate, NOT verified actual count');chart.grid(alpha=.25)
        chart.legend(fontsize=8);chart.set_title('Review partitions: road truth remains UNKNOWN')
        fig.tight_layout();fig.savefig(args.output/(item['link_id']+'_map_and_scope.png'),dpi=150);plt.close(fig)
    # The actual source image is copied/compared, never used to fabricate a view
    # at the second link or to claim a ground-distance coverage interval.
    image=ROOT/'local_data/lane_input_evidence_20261111/reference_bundle/reference_camera.jpg'
    fig,ax=plt.subplots(figsize=(10,7));ax.imshow(mpimg.imread(image));ax.axis('off')
    ax.set_title('Recorded MORAI view: plausible link 380 station 87.91m\nMap registration unverified; not full-link evidence')
    fig.tight_layout();fig.savefig(args.output/'historical_morai_view.png',dpi=150);plt.close(fig)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--map-dir',type=Path,default=ROOT/'local_data/kcity_mgeo')
    p.add_argument('--output',type=Path,required=True);p.add_argument('--plot',action='store_true')
    p.add_argument('--policy',type=Path,help='Partition only unverified target policies after analysis')
    args=p.parse_args()
    if args.plot:plot(args)
    else:
        analyze(args)
        if args.policy:update_policy(args)


if __name__=='__main__':main()
