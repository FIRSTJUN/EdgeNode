#!/usr/bin/env python3
"""Offline corner/map/model evidence. No simulator services or control writes."""
import argparse,bisect,json,math,statistics,sys
from pathlib import Path
from edgenode_planning.steering_geometry import sample


def ns(message):return message['header']['stamp']['sec']*1_000_000_000+message['header']['stamp']['nanosec']


def run(directory,map_dir,source_map,output):
    events=[json.loads(l) for l in (directory/'messages.jsonl').open()]
    metadata=json.loads((directory/'metadata.json').read_text());params=metadata['parameters_before']['/control_node']
    paths={p['path_id']:p['points'] for l in (directory/'paths.jsonl').open() for p in [json.loads(l)]}
    points=next(paths[e['message']['path_id']] for e in events if e['topic']=='/planning/global_path')
    link=next(r for r in json.loads((map_dir/'link_set.json').read_text()) if r['idx']=='A219BS010649')
    lengths=[math.dist(a[:2],b[:2]) for a,b in zip(link['points'],link['points'][1:])]
    steps=[]
    for a,b,c in zip(link['points'],link['points'][1:],link['points'][2:]):
        h0=math.atan2(b[1]-a[1],b[0]-a[0]);h1=math.atan2(c[1]-b[1],c[0]-b[0]);steps.append(math.degrees(math.atan2(math.sin(h1-h0),math.cos(h1-h0))))
    limit=math.tan(params['max_front_steer_normalized']*params['max_wheel_angle_rad'])/params['wheelbase_m']
    total=sum(math.dist(a[:2],b[:2]) for a,b in zip(points,points[1:]));samples={}
    for start in range(0,int(total),90):
        block=sample(points,float(start),100.,1.)
        if block:
            for a,k in block['samples']:samples[a]=k
    runs=[];current=[]
    for a,k in sorted(samples.items()):
        exceeds=abs(k)>limit
        if current and (not exceeds or a-current[-1][0]>1.00001 or current[-1][1]*k<=0):
            if len(current)>=2:runs.append(current)
            current=[]
        if exceeds:current.append((a,k))
    if len(current)>=2:runs.append(current)
    imu=sorted((ns(e['message']),e['message']['angular_velocity']['z']) for e in events if e['topic']=='/Imu');it=[t for t,v in imu]
    radii=[];effective_wheelbase=[]
    for e in events:
        if e['topic']!='/ego_vehicle_status' or not 102.2<=e['t_s']<=104.9:continue
        m=e['message'];angle=math.radians(abs(m['front_steer_angle']))
        if abs(math.degrees(angle)-24.5)>.05:continue
        t=ns(m);i=bisect.bisect_left(it,t)
        i=min([j for j in (i-1,i) if 0<=j<len(imu)],key=lambda j:abs(imu[j][0]-t))
        rate=abs(imu[i][1]);v=math.sqrt(sum(m['velocity'][k]**2 for k in ('x','y','z')))
        if abs(imu[i][0]-t)>15_000_000 or rate<.1:continue
        r=v/rate;radii.append(r);effective_wheelbase.append(r*math.tan(angle))
    boundary_matches=None
    if source_map:
        sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'map_conversion'))
        from convert_ngii import read_dbf
        boundary_matches=[r for r in read_dbf(source_map/'B2_SURFACELINEMARK.dbf','cp949') if any(link['idx']==v for v in r.values())]
    result=dict(link_id=link['idx'],point_count=len(link['points']),link_length_m=sum(lengths),
        max_abs_heading_step_deg=max(map(abs,steps)),configured_wheelbase_m=params['wheelbase_m'],
        configured_full_angle_deg=math.degrees(params['max_wheel_angle_rad']),
        effective_command_angle_deg=math.degrees(params['max_wheel_angle_rad']*params['max_front_steer_normalized']),
        configured_max_curvature=limit,configured_min_radius_m=1/limit,
        sustained_exceedance_runs=[dict(start_arc_m=g[0][0],end_arc_m=g[-1][0],peak_curvature=max(abs(k) for a,k in g)) for g in runs],
        boundary_associations=boundary_matches,road_relocation_authorized=False,
        measured_steady_saturation_radius_m=dict(count=len(radii),median=statistics.median(radii),min=min(radii),max=max(radii)) if radii else None,
        dynamic_effective_wheelbase_m=dict(median=statistics.median(effective_wheelbase),min=min(effective_wheelbase),max=max(effective_wheelbase)) if effective_wheelbase else None,
        limitations=['VehicleSpec / physical wheelbase not independently verified.',
                    'v/yaw_rate estimates reference-point trajectory radius; it is not an exact tire/axle model.',
                    'Missing link boundary associations do not prove no physical lane boundaries exist.',
                    'Sampled polyline curvature is a feasibility screen, not a certified drivable corridor.'])
    output.mkdir(parents=True,exist_ok=False);(output/'audit.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
    print(json.dumps(result,indent=2,ensure_ascii=False));return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path)
    p.add_argument('--mgeo-dir',type=Path,required=True);p.add_argument('--source-map',type=Path)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args();run(a.directory,a.mgeo_dir,a.source_map,a.output)
