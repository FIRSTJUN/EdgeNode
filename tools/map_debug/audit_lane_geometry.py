#!/usr/bin/env python3
"""Reproducible real-map probes, raw-source inventory and SVG evidence.

No ROS node, vehicle command, map write or surveyed truth is produced.
"""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import statistics
import sys
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'ros2_ws/src/edgenode_planning'))
sys.path.insert(0, str(ROOT/'tools/map_conversion'))
from edgenode_planning.map_matcher import MapMatcher
from edgenode_planning.map_matcher import angle_difference_deg
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.local_path_planner import LocalPathPlanner
from edgenode_planning.lane_structure import LaneStructureAnalyzer
from convert_ngii import read_dbf


def source_inventory(map_dir, links):
    info=json.loads((map_dir/'global_info.json').read_text())
    source=Path(info['source_directory'])
    result={'directory':str(source),'layers':{},'legal_permission_decoded':False}
    pairs=set()
    for layer in ('B2_SURFACELINEMARK','A3_DRIVEWAYSECTION'):
        path=source/(layer+'.dbf')
        if not path.is_file():
            result['layers'][layer]={'status':'UNAVAILABLE'}
            continue
        rows=read_dbf(path,'cp949')
        item=dict(count=len(rows),fields=list(rows[0]) if rows else [],
                  dbf_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
        for field in ('Type','Kind'):
            item[field+'_codes']=dict(Counter(r[field] for r in rows if field in r))
        if layer=='B2_SURFACELINEMARK':
            pairs={frozenset((r['L_linkID'],r['R_linkID'])) for r in rows
                   if r.get('L_linkID') in links and r.get('R_linkID') in links and r['L_linkID']!=r['R_linkID']}
            item.update(left_reference_rows=sum(bool(r.get('L_linkID')) for r in rows),
                        right_reference_rows=sum(bool(r.get('R_linkID')) for r in rows),
                        unique_boundary_link_pairs=len(pairs))
        result['layers'][layer]=item
    return result,pairs


def draw_svg(path, links, records, bounds=None, title='K-City local geometry estimates'):
    points=[p for link in links.values() for p in link['points']]
    if bounds is None:
        bounds=(min(p[0] for p in points)-10,min(p[1] for p in points)-10,
                max(p[0] for p in points)+10,max(p[1] for p in points)+10)
    x0,y0,x1,y1=bounds; width,height=x1-x0,y1-y0
    scale=1100/max(width,height)
    canvas_width=max(1100.,width*scale)
    svg=ET.Element('svg',xmlns='http://www.w3.org/2000/svg',viewBox=f'0 0 {canvas_width} {height*scale+70}')
    defs=ET.SubElement(svg,'defs')
    marker=ET.SubElement(defs,'marker',id='direction',viewBox='0 0 10 10',refX='9',refY='5',
                         markerWidth='5',markerHeight='5',orient='auto-start-reverse')
    ET.SubElement(marker,'path',d='M 0 0 L 10 5 L 0 10 z',fill='#e5e7eb')
    ET.SubElement(svg,'rect',width='100%',height='100%',fill='#111827')
    ET.SubElement(svg,'text',x='10',y='22',fill='white',**{'font-size':'15'}).text=title
    ET.SubElement(svg,'text',x='10',y='43',fill='#d1d5db',**{'font-size':'12'}).text='Green: estimated group; orange: geometric neighbor; red: crossing rejected; purple: opposite rejected. Hover links for IDs.'
    def xy(p):return ((p[0]-x0)*scale+(canvas_width-width*scale)/2,(y1-p[1])*scale+65)
    lookup={r['link_id']:r for r in records}
    for key,link in sorted(links.items()):
        ps=link['points']
        if max(p[0] for p in ps)<x0 or min(p[0] for p in ps)>x1 or max(p[1] for p in ps)<y0 or min(p[1] for p in ps)>y1:continue
        record=lookup.get(key);color='#687489'
        if record and record['geometry']['count']:color='#4ade80'
        poly=ET.SubElement(svg,'polyline',points=' '.join(f'{x:.2f},{y:.2f}' for x,y in map(xy,ps)),
                           fill='none',stroke=color,**{'stroke-width':'1.4'})
        ET.SubElement(poly,'title').text=key+(' estimated='+str(record['geometry']['count']) if record else '')
        if record:
            j=min(len(ps)-2,len(ps)//2);a,b=ps[j:j+2]
            length=math.hypot(b[0]-a[0],b[1]-a[1])
            if length>0:
                x,y=xy(a);dx,dy=(b[0]-a[0])/length,-(b[1]-a[1])/length
                ET.SubElement(svg,'line',x1=str(x-3*dx),y1=str(y-3*dy),x2=str(x+3*dx),y2=str(y+3*dy),
                              stroke='#e5e7eb',**{'stroke-width':'.6','marker-end':'url(#direction)'})
    for record in records:
        point=record['probe_point'];g=record['geometry']
        if not x0<=point[0]<=x1 or not y0<=point[1]<=y1:continue
        x,y=xy(point)
        for pair in g['evidence']['pairs']:
            accepted=pair['accepted'];reason=pair['reason']
            if not accepted and reason not in ('OPPOSITE_DIRECTION','DIRECTION_DIVERGENCE_OR_CROSSING'):continue
            target=record['neighbor_points'].get(pair['link_id'])
            if not target:continue
            tx,ty=xy(target)
            line=ET.SubElement(svg,'line',x1=str(x),y1=str(y),x2=str(tx),y2=str(ty),
                stroke='#fb923c' if accepted else '#c084fc' if reason=='OPPOSITE_DIRECTION' else '#f87171',
                **{'stroke-width':'1.3','stroke-dasharray':'3 2' if not accepted else 'none'})
            ET.SubElement(line,'title').text=f"{record['link_id']} -> {pair['link_id']}: {reason}"
        if 'CROSSING' in g['reason']:
            marker=ET.SubElement(svg,'circle',cx=str(x),cy=str(y),r='3',fill='#ef4444')
            ET.SubElement(marker,'title').text=record['link_id']+': '+g['reason']
    bar_y=height*scale+57
    ET.SubElement(svg,'line',x1='15',y1=str(bar_y),x2=str(15+10*scale),y2=str(bar_y),
                  stroke='white',**{'stroke-width':'2'})
    ET.SubElement(svg,'text',x=str(25+10*scale),y=str(bar_y+4),fill='white',**{'font-size':'11'}).text='10 m (map units); +Y upward. Legal permission and road truth unverified.'
    ET.ElementTree(svg).write(path,encoding='unicode',xml_declaration=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_dir',type=Path)
    parser.add_argument('output_dir',type=Path)
    args=parser.parse_args();args.output_dir.mkdir(parents=True,exist_ok=True)
    matcher=MapMatcher(args.map_dir);planner=DijkstraPlanner(args.map_dir);projector=LocalPathPlanner()
    analyzer=LaneStructureAnalyzer(matcher,planner,projector);g=analyzer.geometry
    source,boundary_pairs=source_inventory(args.map_dir,planner.links_by_id)
    records=[];durations=[];geom_durations=[]
    for key in sorted(analyzer.valid):
        probe=g.sample(key,g.curves[key][1][-1]/2);point=probe['point']
        start=time.perf_counter_ns();geometry=g.estimate(key,point)
        geom_durations.append((time.perf_counter_ns()-start)/1e6)
        matcher.previous_link_id=None
        match=matcher.match(point[0],point[1],probe['heading'])
        route=planner.plan(key,planner.links_by_id[key]['to_node_idx'])
        local=projector.extract(route['points'],point[0],point[1]) if route else None
        start=time.perf_counter_ns()
        result=analyzer.evaluate((point[0],point[1],math.radians(probe['heading'])),match,route,local)
        durations.append((time.perf_counter_ns()-start)/1e6)
        neighbor_points={}
        for pair in geometry['evidence']['pairs']:
            target=g.project(pair['link_id'],point)
            neighbor_points[pair['link_id']]=target['point'] if target else None
            link=planner.links_by_id[key];other=pair['link_id']
            pair['raw_neighbor_reference_support']=other in (link.get('left_lane_change_dst_link_idx'),link.get('right_lane_change_dst_link_idx'))
            pair['source_boundary_reference_support']=frozenset((key,other)) in boundary_pairs
        samples=g.window(key,probe['station'])
        sweep=max((angle_difference_deg(a['heading'],b['heading']) for a in samples for b in samples),default=0.)
        records.append(dict(link_id=key,probe_point=point,station_m=probe['station'],window_heading_sweep_deg=sweep,
                            geometry=geometry,diagnostic=result,neighbor_points=neighbor_points))
    def timing(values):return dict(median=statistics.median(values),p95=sorted(values)[int(.95*(len(values)-1))],maximum=max(values))
    accepted=[(r['link_id'],p) for r in records for p in r['geometry']['evidence']['pairs'] if p['accepted']]
    report=dict(validation_kind='OFFLINE_REAL_MAP_ARC_MIDPOINT_PROBES; NOT_SURVEYED_OR_LIVE_TRUTH',
        map_sha256={name:hashlib.sha256((args.map_dir/name).read_bytes()).hexdigest() for name in ('node_set.json','link_set.json')},
        link_count=len(planner.links_by_id),node_count=len(planner.nodes_by_id),
        centerline_points=sum(len(v['points']) for v in planner.links_by_id.values()),
        actual_link_fields=dict(Counter(k for v in planner.links_by_id.values() for k in v)),
        raw_ngii_codes={field:dict(Counter(v.get('ngii',{}).get(field) for v in planner.links_by_id.values()))
                        for field in ('LaneNo','LinkType','RoadType','RoadRank','SectionID')},
        source=source,
        geometric_candidates_present=sum(bool(r['geometry']['evidence']['geometric_candidate_ids']) for r in records),
        same_direction_candidates_present=sum(bool(r['geometry']['evidence']['same_direction_candidate_ids']) for r in records),
        geometric_count_estimated=sum(r['geometry']['count'] is not None for r in records),
        geometric_count_unknown=sum(r['geometry']['count'] is None for r in records),
        geometric_count_distribution=dict(Counter(str(r['geometry']['count']) for r in records if r['geometry']['count'] is not None)),
        diagnostic_count_states=dict(Counter(r['diagnostic']['lane_count_status'] for r in records)),
        diagnostic_policies=dict(Counter(r['diagnostic']['obstacle_policy'] for r in records)),
        explicit_permission_links=sum(any(type(v.get('can_move_'+s+'_lane')) is bool for s in ('left','right')) for v in planner.links_by_id.values()),
        geometric_reasons=dict(Counter(r['geometry']['reason'] for r in records)),
        pair_rejections=dict(Counter(p['reason'] for r in records for p in r['geometry']['evidence']['pairs'] if not p['accepted'])),
        accepted_directed_pairs=len(accepted),
        accepted_pairs_with_raw_neighbor_reference=sum(p['raw_neighbor_reference_support'] for _,p in accepted),
        accepted_pairs_with_source_boundary_reference=sum(p['source_boundary_reference_support'] for _,p in accepted),
        geometry_only_ms=timing(geom_durations),diagnostic_ms=timing(durations),
        false_positive_rate='UNKNOWN: no independently labelled road truth',records=records)
    (args.output_dir/'audit.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    draw_svg(args.output_dir/'kcity_lane_geometry.svg',planner.links_by_id,records)
    cases=[]
    for name,test in [('estimated',lambda r:r['geometry']['count'] is not None),
                      ('curved_estimated',lambda r:r['geometry']['count'] is not None and r['window_heading_sweep_deg']>=15.),
                      ('crossing_rejected',lambda r:'CROSSING' in r['geometry']['reason']),
                      ('opposite_rejected',lambda r:any(p['reason']=='OPPOSITE_DIRECTION' for p in r['geometry']['evidence']['pairs']))]:
        row=next((r for r in records if test(r)),None)
        if row:
            x,y=row['probe_point'][:2]
            draw_svg(args.output_dir/(name+'.svg'),planner.links_by_id,records,(x-50,y-50,x+50,y+50),name+' '+row['link_id'])
            cases.append(dict(case=name,link_id=row['link_id'],geometry=row['geometry']))
    (args.output_dir/'cases.json').write_text(json.dumps(cases,indent=2)+'\n')
    summary=json.dumps({k:v for k,v in report.items() if k not in ('records','raw_ngii_codes')},indent=2)
    (args.output_dir/'summary.json').write_text(summary+'\n')
    print(summary)


if __name__=='__main__':main()
