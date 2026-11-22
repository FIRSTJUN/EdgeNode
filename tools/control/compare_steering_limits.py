#!/usr/bin/env python3
"""Offline steering-only experiment on recorded route/speed/sensing schedules.
No ROS imports, nodes, commands or parameter writes. Longitudinal PID is not
retuned or simulated: all cases use the same observed Ego speed history.
"""
import argparse,bisect,csv,json,math,statistics
from dataclasses import dataclass,asdict
from pathlib import Path
from edgenode_control.pure_pursuit import PurePursuit
from edgenode_control.steering_command import to_morai_front_steer
from edgenode_planning.local_path_planner import LocalPathPlanner
from compare_straight_lookahead import reference_error
from analyze_steering import steering_metrics


def wrap(x):return math.atan2(math.sin(x),math.cos(x))
def stamp(m):return m['header']['stamp']['sec']*1_000_000_000+m['header']['stamp']['nanosec']
def rms(xs):return math.sqrt(statistics.mean(x*x for x in xs)) if xs else None


@dataclass(frozen=True)
class Plant:
    name:str='nominal'
    wheelbase_m:float=2.84
    physical_angle_deg:float=35.
    tau_s:float=.12
    delay_s:float=0.
    residual:bool=True


PLANTS=[Plant(),Plant('instant',tau_s=0.),Plant('slow',tau_s=.30),
    Plant('delay50ms',delay_s=.05),Plant('delay150ms',delay_s=.15),
    Plant('wheelbase2_6',wheelbase_m=2.6),Plant('wheelbase3_1',wheelbase_m=3.1),
    Plant('physical24_5',physical_angle_deg=24.5),Plant('physical28',physical_angle_deg=28.),
    Plant('combined_uncertain',wheelbase_m=3.1,physical_angle_deg=24.5,tau_s=.30,delay_s=.15),
    Plant('no_residual',residual=False)]


def interpolate(ts,values,t,angle_index=None):
    i=bisect.bisect_right(ts,t)-1
    if i<0:return list(values[0])
    if i>=len(ts)-1:return list(values[-1])
    f=(t-ts[i])/(ts[i+1]-ts[i]);a,b=values[i:i+2]
    return [x+f*(wrap(y-x) if j==angle_index else y-x) for j,(x,y) in enumerate(zip(a,b))]


def episodes(rows,key):
    runs=[];start=None;last_end=None
    for r in rows:
        if r[key]:
            if start is None:start=r['t_s']
            last_end=r['t_s']+r['dt_s']
        elif start is not None:runs.append(last_end-start);start=None
    if start is not None:runs.append(last_end-start)
    return runs


def summarize(rows,status):
    active=[r for r in rows if r['active']]
    def group(g):
        return dict(samples=len(g),lateral_rms_m=rms([r['error_m'] for r in g]),
            max_error_m=max((r['error_m'] for r in g),default=None),
            steering=steering_metrics([(r['t_s'],r['command']) for r in g],max_gap=.08))
    result=dict(status=status,**group(active),regions={k:group([r for r in active if r['region']==k]) for k in ['straight','gentle','sharp']})
    for key in ['software_saturated','hardware_saturated']:
        rr=episodes(rows,key);result[key]=dict(episodes=len(rr),seconds=sum(rr),longest_s=max(rr,default=0.),durations_s=rr)
    corner=[r for r in active if 270<=r['arc_m']<=300]
    result['problem_corner']=group(corner)
    corner_rows=[dict(r,corner_saturation=r['software_saturated'] and 270<=r['arc_m']<=300) for r in rows]
    rr=episodes(corner_rows,'corner_saturation')
    result['problem_corner_saturation']=dict(episodes=len(rr),seconds=sum(rr),longest_s=max(rr,default=0.))
    result['corner_entry_max_m']=max((r['error_m'] for r in active if 270<=r['arc_m']<=278),default=None)
    result['corner_exit_max_m']=max((r['error_m'] for r in active if 281<=r['arc_m']<=300),default=None)
    # Recovery: first sustained 0.5s within 0.1m and 3deg after arc285.
    exit_t=None;stable=None;recovered=None
    for r in active:
        if r['arc_m']<285:continue
        if exit_t is None:exit_t=r['t_s']
        if r['error_m']<=.1 and abs(r['heading_error_deg'])<=3:
            if stable is None:stable=r['t_s']
            if r['t_s']+r['dt_s']-stable>=.5:recovered=stable-exit_t;break
        else:stable=None
    result['corner_recovery_s']=recovered
    return result


def load(directory):
    events=[json.loads(l) for l in (directory/'messages.jsonl').open()]
    pp=json.loads((directory/'metadata.json').read_text())['parameters_before']
    frames=[json.loads(e['message']['data']) for e in events if e['topic']=='/control/tracking_diagnostics'];frames.sort(key=lambda d:d['stamp_ns'])
    origin=frames[0]['stamp_ns'];frames=[dict(d,t=(d['stamp_ns']-origin)/1e9) for d in frames]
    paths={d['path_id']:d['points'] for l in (directory/'paths.jsonl').open() for d in [json.loads(l)]}
    ids={e['message']['path_id'] for e in events if e['topic']=='/planning/global_path'}
    if len(ids)!=1:raise ValueError('Split route changes into separate recordings')
    route=paths[next(iter(ids))]
    ev=sorted((stamp(e['message']),e['message']) for e in events if e['topic']=='/ego_vehicle_status')
    ts=[(t-origin)/1e9 for t,m in ev];values=[]
    for t,m in ev:
        v=math.sqrt(sum(m['velocity'][k]**2 for k in ['x','y','z']))
        values.append([m['position']['x'],m['position']['y'],math.radians(m['heading']),v])
    for d in frames:
        source=(d['pose_source_stamp_ns']-origin)/1e9
        truth=interpolate(ts,values,source,2);dx,dy=d['pose'][0]-truth[0],d['pose'][1]-truth[1]
        d['sensor_source_t']=source
        d['residual_body']=[math.cos(truth[2])*dx+math.sin(truth[2])*dy,-math.sin(truth[2])*dx+math.cos(truth[2])*dy,wrap(d['pose'][2]-truth[2])]
    return dict(frames=frames,route=route,params=pp,ego_times=ts,ego=values)


def simulate(data,limit,plant,substep=1/120):
    if not 0<limit<=1 or plant.wheelbase_m<=0 or plant.tau_s<0 or plant.delay_s<0 or not 0<plant.physical_angle_deg<90:raise ValueError('Invalid model')
    cfg=data['params']['/control_node'];pcfg=data['params']['/planning_node']
    pp=PurePursuit(cfg['wheelbase_m'],cfg['max_wheel_angle_rad']);lp=LocalPathPlanner();route=data['route']
    x,y,yaw=interpolate(data['ego_times'],data['ego'],data['frames'][0]['t'],2)[:3]
    wheel=0.;history_t=[data['frames'][0]['t']];history=[[x,y,yaw]];command_t=[-10.];commands=[0.]
    rows=[];index=arc=None;path=None;revision=None;status='COMPLETED_RECORDED_WINDOW'
    arcs=[0.]
    for a,b in zip(route,route[1:]):arcs.append(arcs[-1]+math.dist(a[:2],b[:2]))
    def xy(s):
        s=max(0,min(arcs[-1],s));i=min(len(route)-2,max(0,bisect.bisect_right(arcs,s)-1));f=(s-arcs[i])/(arcs[i+1]-arcs[i]);return [route[i][j]+f*(route[i+1][j]-route[i][j]) for j in [0,1]]
    def curvature(s):
        a,b,c=xy(s-5),xy(s),xy(s+5)
        return wrap(math.atan2(c[1]-b[1],c[0]-b[0])-math.atan2(b[1]-a[1],b[0]-a[0]))/5
    frames=data['frames']
    for i,d in enumerate(frames):
        t=d['t'];dt=frames[i+1]['t']-t if i+1<len(frames) else 1/30
        if not 0<dt<.1:status='INVALID_CLOCK_GAP';break
        feedback=interpolate(history_t,history,d['sensor_source_t'],2)
        dx,dy,dyaw=d['residual_body'] if plant.residual else (0.,0.,0.)
        mx=feedback[0]+math.cos(feedback[2])*dx-math.sin(feedback[2])*dy
        my=feedback[1]+math.sin(feedback[2])*dx+math.cos(feedback[2])*dy;myaw=feedback[2]+dyaw
        if revision!=d['path_source_stamp_ns'] or path is None:
            local=lp.extract(route,mx,my,horizon_m=pcfg['local_path_length_m'],previous_index=index,
                previous_arc_m=arc,search_back=pcfg['local_path_search_back'],search_forward=pcfg['local_path_search_forward'],
                resample_spacing_m=pcfg['local_path_resample_spacing_m'])
            if local is None:status='LOCAL_PATH_INVALID';break
            path=local['points'];index,arc=local['nearest_index'],local['progress_arc_m'];revision=d['path_source_stamp_ns']
        error,tangent=reference_error(route,x,y,index);head=math.degrees(wrap(tangent-yaw))
        active=d['state']=='TRACKING' and d['target_speed_kmh']>.05
        cmd=0.;raw=0.;stop=False
        if active:
            result=pp.compute(path,mx,my,myaw,lookahead_distance_m=d['context']['selected_lookahead_m'])
            if result is None:status='PP_TARGET_INVALID';break
            a,b=path[result['nearest_segment_index']:result['nearest_segment_index']+2]
            measured_heading=math.degrees(wrap(math.atan2(b[1]-a[1],b[0]-a[0])-myaw))
            if result['nearest_distance_m']>cfg['max_path_error_m'] or abs(measured_heading)>cfg['max_path_heading_error_deg']:
                stop=True;status='SAFETY_STOP_REQUIRED'
            timeouts={'pose':cfg['localization_timeout_sec'],'path':cfg['local_path_timeout_sec'],
                'gps_speed':cfg['gps_speed_timeout_sec'],'target':cfg['command_timeout_sec']}
            if any(d['receive_ages_s'].get(key) is None or not 0<=d['receive_ages_s'][key]<=timeout for key,timeout in timeouts.items()):
                stop=True;status='WATCHDOG_STOP_REQUIRED'
            raw=-result['steering_normalized'];cmd=to_morai_front_steer(result['steering_normalized'],cfg['steering_sign'],limit) if not stop else 0.
        angle=-cmd*cfg['max_wheel_angle_rad'];hardware=math.radians(plant.physical_angle_deg)
        desired=max(-hardware,min(hardware,angle));command_t.append(t);commands.append(desired)
        row=dict(t_s=t,dt_s=dt,active=active,arc_m=arc,x_m=x,y_m=y,yaw_rad=yaw,error_m=error,heading_error_deg=head,
            command=cmd,raw_command=raw,wheel_angle_deg=math.degrees(wheel),
            software_saturated=active and abs(cmd)>=limit-1e-9 and not stop,
            hardware_saturated=active and abs(angle)>=hardware-1e-9 and not stop,
            region='straight' if abs(curvature(arc))<.002 else 'gentle' if abs(curvature(arc))<.025 else 'sharp',
            observed_target_kmh=d['target_speed_kmh'],observed_gps_kmh=d['measured_speed_kmh'])
        rows.append(row)
        if stop:break  # prescribed speed cannot predict braking after a novel stop
        n=math.ceil(dt/substep);h=dt/n
        for k in range(n):
            tt=t+(k+.5)*h;speed=interpolate(data['ego_times'],data['ego'],tt,2)[3]
            j=bisect.bisect_right(command_t,tt-plant.delay_s)-1;target=commands[max(0,j)]
            wheel=target if plant.tau_s==0 else target+(wheel-target)*math.exp(-h/plant.tau_s)
            rate=speed/plant.wheelbase_m*math.tan(wheel)
            x+=speed*math.cos(yaw+rate*h/2)*h;y+=speed*math.sin(yaw+rate*h/2)*h;yaw+=rate*h
            history_t.append(t+(k+1)*h);history.append([x,y,yaw])
    return summarize(rows,status),rows


def run(directory,output):
    data=load(directory);output.mkdir(parents=True,exist_ok=False);result={};nominal={}
    for plant in PLANTS:
        result[plant.name]={}
        for limit in [.7,.8,.9,1.]:
            metrics,rows=simulate(data,limit,plant)
            result[plant.name][str(limit)]=metrics
            if plant.name=='nominal':
                nominal[str(limit)]=rows
                with (output/('nominal_'+str(limit)+'.csv')).open('x') as f:
                    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
            print(plant.name,limit,metrics['status'],'corner max',metrics['problem_corner']['max_error_m'],flush=True)
    convergence={}
    for limit in [.7,1.]:
        m,_=simulate(data,limit,PLANTS[0],substep=1/240);convergence[str(limit)]=m
    observed=[d for d in data['frames'] if d['state']=='TRACKING']
    report=dict(recording=str(directory),observed=dict(lateral_rms_m=rms([d['selected']['nearest_distance_m'] for d in observed]),
        max_error_m=max(d['selected']['nearest_distance_m'] for d in observed),target_mean_kmh=statistics.mean(d['target_speed_kmh'] for d in observed),
        gps_mean_kmh=statistics.mean(d['measured_speed_kmh'] for d in observed)),plants=[asdict(p) for p in PLANTS],cases=result,
        integration_convergence=convergence,
        limitations=['No physical vehicle specs or corridor/footprint certification.',
            'Controller model fixed at recorded settings; plant dimensions/caps/delays are hypothetical sensitivity cases.',
            'All candidates use common recorded Ego speed and GPS feedback. PID and corner-braking response to changed steering are not simulated.',
            'Recorded Lookahead values and sensing/path update schedules are retained; local path regenerated at modeled pose.',
            'Recorded pose residual relative to source-aligned Ego is transferred in body frame; it is not pure sensor noise.',
            'Recorded drive gates are retained; Planning FSM/MapMatching response to changed trajectories is not re-simulated.',
            'Novel safety-stop demand ends simulation: no invented braking or continued motion beyond the guard.'])
    (output/'comparison.json').write_text(json.dumps(report,indent=2)+'\n')
    plot(nominal,output,data)
    return report


def plot(cases,output,data):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(3,1,figsize=(12,9),sharex=True)
    for name,rows in cases.items():
        axes[0].plot([r['t_s'] for r in rows],[r['error_m'] for r in rows],label=name)
        axes[1].plot([r['t_s'] for r in rows],[r['command'] for r in rows],label=name)
        axes[2].plot([r['t_s'] for r in rows],[r['wheel_angle_deg'] for r in rows],label=name)
    for ax in axes:ax.legend();ax.grid(alpha=.3)
    axes[0].set_ylabel('model path error (m)');axes[1].set_ylabel('normalized command');axes[2].set_ylabel('LEFT-positive model wheel (deg)');axes[2].set_xlabel('recorded source time (s)')
    fig.tight_layout();fig.savefig(output/'nominal_comparison.png');plt.close(fig)
    fig,ax=plt.subplots(figsize=(8,8))
    for name,rows in cases.items():
        r=[r for r in rows if 270<=r['arc_m']<=300];ax.plot([d['x_m'] for d in r],[d['y_m'] for d in r],label=name)
    pts=data['route'];arcs=[0.]
    for a,b in zip(pts,pts[1:]):arcs.append(arcs[-1]+math.dist(a[:2],b[:2]))
    ref=[p for p,a in zip(pts,arcs) if 260<=a<=310];ax.plot([p[0] for p in ref],[p[1] for p in ref],'k--',label='original MGeo')
    actual=[d['pose'] for d in data['frames'] if d['profile'] and d['profile'].get('progress_arc_m') is not None and 270<=d['profile']['progress_arc_m']<=300]
    ax.plot([p[0] for p in actual],[p[1] for p in actual],color='gray',label='observed EKF (0.7)')
    ax.set_aspect('equal');ax.legend();ax.grid(alpha=.3);ax.set_title('Model trajectories only; no lane/collision certification');fig.tight_layout();fig.savefig(output/'corner_trajectories.png');plt.close(fig)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);p.add_argument('--output',required=True,type=Path)
    a=p.parse_args();run(a.directory,a.output)
