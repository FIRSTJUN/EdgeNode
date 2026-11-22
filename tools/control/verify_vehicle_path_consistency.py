#!/usr/bin/env python3
"""Read-only identification from recorded commands, wheel angles and map paths.
No ROS initialization/services/publishers. Never infers a hardware wheelbase
or physical steering stop from a limited-command trajectory.
"""
import argparse,bisect,json,math,statistics
from pathlib import Path
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.steering_geometry import sample


def stamp(msg):return msg['header']['stamp']['sec']*1_000_000_000+msg['header']['stamp']['nanosec']


def angle_delta(a,b):return math.atan2(math.sin(b-a),math.cos(b-a))


def fit(x,y):
    if len(x)<3 or len(x)!=len(y):return None
    mx,my=statistics.mean(x),statistics.mean(y)
    xx=sum((a-mx)**2 for a in x)
    if xx<1e-12:return None
    slope=sum((a-mx)*(b-my) for a,b in zip(x,y))/xx;offset=my-slope*mx
    errors=[b-(slope*a+offset) for a,b in zip(x,y)]
    return dict(n=len(x),degrees_per_command=slope,offset_deg=offset,
                rmse_deg=math.sqrt(statistics.mean(v*v for v in errors)))


def joins(links,ids):
    out=[]
    for a,b in zip(ids,ids[1:]):
        pa,pb=links[a]['points'],links[b]['points']
        aa=next((x for x in reversed(pa[:-1]) if math.dist(x[:2],pa[-1][:2])>1e-9),None)
        bb=next((x for x in pb[1:] if math.dist(x[:2],pb[0][:2])>1e-9),None)
        if aa is None or bb is None:raise ValueError('Degenerate link')
        h0=math.atan2(pa[-1][1]-aa[1],pa[-1][0]-aa[0]);h1=math.atan2(bb[1]-pb[0][1],bb[0]-pb[0][0])
        out.append(dict(from_link=a,to_link=b,gap_m=math.dist(pa[-1][:2],pb[0][:2]),tangent_step_deg=math.degrees(angle_delta(h0,h1))))
    return out


def point_distance(point,path):
    best=math.inf
    for a,b in zip(path,path[1:]):
        dx,dy=b[0]-a[0],b[1]-a[1];n=dx*dx+dy*dy
        if n<1e-18:continue
        f=max(0.,min(1.,((point[0]-a[0])*dx+(point[1]-a[1])*dy)/n))
        best=min(best,math.hypot(point[0]-a[0]-f*dx,point[1]-a[1]-f*dy))
    return best


def route_candidates(map_dir,limit):
    results=[]
    for blocked in [[],['A219BS010649'],['A219BS010649','A219BS010655']]:
        planner=DijkstraPlanner(str(map_dir))
        # Private offline graph only. Never edits the map or a live planner.
        planner.graph={n:[e for e in es if e['link_id'] not in blocked] for n,es in planner.graph.items()}
        route=planner.plan_route('A219BS010380',['A119BS010245','A119BS010208'])
        if route is None:
            results.append(dict(excluded_links=blocked,status='UNREACHABLE'));continue
        points=route['points'];length=sum(math.dist(a[:2],b[:2]) for a,b in zip(points,points[1:]));values={}
        for start in range(0,int(length),90):
            block=sample(points,float(start),100.,1.)
            if block:
                for a,k in block['samples']:values[a]=k
        peaks=[(a,k) for a,k in sorted(values.items()) if abs(k)>limit]
        pairs=[dict(arc_m=a,curvature=k) for (a,k),(b,l) in zip(peaks,peaks[1:]) if b-a<=1.00001 and k*l>0]
        boundaries=joins(planner.links_by_id,route['link_ids'])
        results.append(dict(excluded_links=blocked,length_m=length,link_ids=route['link_ids'],
            max_join_gap_m=max((b['gap_m'] for b in boundaries),default=0.),
            sustained_limit_pairs=pairs,status='NOT_SAFETY_CERTIFIED',
            reason='Existing directed centerlines only; full corridor/vehicle validation still required'))
    return results


def expiry_stop(events):
    stops=[json.loads(e['message']['data']) for e in events if e['topic']=='/planning/last_safety_stop']
    stops=[s for s in stops if s.get('reason_code')=='DRIVE_DURATION_EXPIRED']
    if not stops:return None
    t0=stops[0]['stamp_ns']
    cmds=[(stamp(e['message']),e['message']) for e in events if e['topic']=='/ctrl_cmd' and stamp(e['message'])>=t0]
    braking=next(((t,m) for t,m in cmds if m['accel']==0 and m['brake']>.1),None)
    if braking is None:return dict(reason='NO_OBSERVED_BRAKING_COMMAND')
    tb,cmd=braking
    ego=sorted((stamp(e['message']),e['message']) for e in events if e['topic']=='/ego_vehicle_status')
    speed=lambda m:math.sqrt(sum(m['velocity'][q]**2 for q in ('x','y','z')))
    before=[(t,m) for t,m in ego if t<=tb]
    if not before:return dict(reason='NO_PRIOR_SPEED')
    speed0=speed(before[-1][1]);future=[(t,m) for t,m in ego if tb<=t<=tb+5e9]
    stable=None;confirmed=None;distance=0.;previous=(tb,speed0);distance_at_stable=None
    for t,m in future:
        v=speed(m);distance+=(v+previous[1])*.5*(t-previous[0])/1e9;previous=(t,v)
        if v*3.6<=.5:
            if stable is None:stable=t;distance_at_stable=distance
            if t-stable>=500_000_000:confirmed=t;break
        else:stable=None;distance_at_stable=None
    return dict(reason='OBSERVED_LOW_SPEED_DURATION_STOP',initial_speed_kmh=speed0*3.6,
        brake_command=cmd['brake'],steering_command=cmd['front_steer'],
        planning_to_brake_s=(tb-t0)/1e9,
        brake_to_below_0_5_kmh_s=(stable-tb)/1e9 if confirmed is not None else None,
        speed_integral_distance_m=distance_at_stable if confirmed is not None else None,
        stop_sustained_half_second=confirmed is not None,
        limitation='One low-speed expiry stop. Not validation of emergency braking in the problem corner.')


def run(directory,map_dir,output):
    events=[json.loads(l) for l in (directory/'messages.jsonl').open()]
    meta=json.loads((directory/'metadata.json').read_text());params=meta['parameters_before']['/control_node']
    poses=[(d['stamp_ns'],d) for e in events if e['topic']=='/control/tracking_diagnostics' for d in [json.loads(e['message']['data'])]]
    poses.sort(key=lambda x:x[0]);pt=[t for t,d in poses]
    commands=sorted((stamp(e['message']),e['message']['front_steer']) for e in events if e['topic']=='/ctrl_cmd');ct=[t for t,v in commands]
    ego=[e['message'] for e in events if e['topic']=='/ego_vehicle_status'];fits=[]
    for tick in range(26):
        lag=tick*.01;x=[];y=[]
        for m in ego:
            t=stamp(m);j=bisect.bisect_right(pt,t)-1
            if j<0 or poses[j][1]['state']!='TRACKING':continue
            i=bisect.bisect_right(ct,t-round(lag*1e9))-1
            if i<0 or t-round(lag*1e9)-ct[i]>100_000_000:continue
            if math.sqrt(sum(m['velocity'][q]**2 for q in ('x','y','z')))<.3:continue
            x.append(commands[i][1]);y.append(m['front_steer_angle'])
        result=fit(x,y)
        if result:fits.append(dict(lag_s=lag,**result))
    best=min(fits,key=lambda r:r['rmse_deg'])
    samples=[d for t,d in poses if d['state']=='TRACKING']
    clipped=[d for d in samples if abs(d['front_steer'])>=params['max_front_steer_normalized']-1e-8]
    paths={v['path_id']:v['points'] for l in (directory/'paths.jsonl').open() for v in [json.loads(l)]}
    gp=next(paths[e['message']['path_id']] for e in events if e['topic']=='/planning/global_path')
    local=[paths[e['message']['path_id']] for e in events if e['topic']=='/planning/local_path' and 99<=e['t_s']<=107][::10]
    worst_local=max(point_distance(p,gp) for path in local for p in path)
    planner=DijkstraPlanner(str(map_dir));rp=planner.plan_route('A219BS010380',['A119BS010245','A119BS010208'])
    if len(rp['points'])!=len(gp) or max(math.dist(a,b) for a,b in zip(rp['points'],gp))>1e-5:raise ValueError('Recorded route does not match reconstructed route')
    i=rp['link_ids'].index('A219BS010649');near=rp['link_ids'][max(0,i-1):i+2]
    model_angle=params['max_wheel_angle_rad'];wb=params['wheelbase_m'];cap=params['max_front_steer_normalized']
    result=dict(recording=str(directory),response_fits=fits,best_lag_fit=best,
        observed_expiry_stop=expiry_stop(events),
        configured_wheelbase_m=wb,verified_physical_wheelbase_m=None,verified_physical_max_steering_deg=None,
        configured_full_scale_angle_deg=math.degrees(model_angle),software_command_cap=cap,
        observed_command_range=[min(v for t,v in commands),max(v for t,v in commands)],
        observed_wheel_range_deg=[min(m['front_steer_angle'] for m in ego),max(m['front_steer_angle'] for m in ego)],
        clipped_tracking_samples=len(clipped),pp_demand_in_clipped_samples=[min(abs(d['selected']['steering_normalized']) for d in clipped),max(abs(d['selected']['steering_normalized']) for d in clipped)],
        alternative_route_screen=route_candidates(map_dir,math.tan(cap*model_angle)/wb),
        configured_limited_radius_m=wb/math.tan(cap*model_angle),
        hypothetical_full_scale_radius_m=wb/math.tan(model_angle),
        near_link_joins=joins(planner.links_by_id,near),local_vertices_global_distance_max_m=worst_local,
        corrections=['Observed 24.5deg is an imposed command limit, not a demonstrated mechanical steering stop.',
            '6.65m is an observed limited-command transient trajectory radius, not a verified physical minimum.',
            'Full-scale radius is hypothetical; no command cap increase is authorized.',
            'No independently verified rear-axle/GPS reference transform is available.'],
        identification_limits=['Source clocks are assumed comparable; lag includes clock offset, sampling and transport.',
            'Fits identify observed command range only, not untested full-scale behavior.',
            'Pure Pursuit vehicle dimensions and reference point remain unvalidated independently.'])
    output.mkdir(parents=True,exist_ok=False);(output/'identification.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='response_fits'},indent=2));return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path)
    p.add_argument('--mgeo-dir',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();run(a.directory,a.mgeo_dir,a.output)
