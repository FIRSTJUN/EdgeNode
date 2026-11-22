#!/usr/bin/env python3
"""Deterministic offline A/B/C comparison; no ROS imports or vehicle commands.

Fixed-speed kinematic bicycle, wheelbase 2.84m, 100ms actuator lag, 30Hz,
identical deterministic pose noise. Not a MORAI tire/suspension/control model.
"""
import argparse,bisect,csv,json,math,statistics,hashlib
import edgenode_control.steering_dynamics as dynamics_module
import edgenode_control.pure_pursuit as pure_pursuit_module
from pathlib import Path
from edgenode_control.pure_pursuit import PurePursuit
from edgenode_control.dynamic_lookahead import calculate_lookahead_distance
from edgenode_control.steering_command import to_morai_front_steer
from edgenode_control.steering_dynamics import SteeringDynamics,SteeringDynamicsConfig,cumulative,point_at

DT=1/30


def path_from_segments(segments):
    points=[[0.,0.,0.]];yaw=0.;phase=[];arc=0.;turns=[]
    for length,k in segments:
        if abs(k)>1e-9:turns.append((arc,arc+length))
        steps=max(1,math.ceil(length/.5));ds=length/steps
        for _ in range(steps):
            mid=yaw+k*ds/2;x,y,_=points[-1]
            points.append([x+ds*math.cos(mid),y+ds*math.sin(mid),0.]);yaw+=k*ds;arc+=ds
            phase.append(k)
    return points,turns


def scenarios():
    straight=[(75.,0.)];gentle=[(18.,0.),(35*math.pi/3,1/35),(25.,0.)]
    corner=[(18.,0.),(7*math.pi/2,1/7),(28.,0.)]
    s=[(15.,0.),(18*math.pi/3,1/18),(18*2*math.pi/3,-1/18),(18*math.pi/3,1/18),(20.,0.)]
    definitions=[('straight',straight,[5,20,50],0.),('gentle_left',gentle,[10,30,50],0.),
        ('gentle_right',[(d,-k) for d,k in gentle],[10,30,50],0.),
        ('corner_90',corner,[5,10,15],0.),('s_bend',s,[10,20,30],0.),
        ('corner_entry',[(6.,0.),(9*math.pi/2,1/9),(12.,0.)],[5,10,20],0.),
        ('corner_apex',[(7*math.pi/4,1/7),(18.,0.)],[5,10,15],0.),
        ('corner_exit',[(7*math.pi/8,1/7),(30.,0.)],[5,15,25],0.),
        ('irregular_spacing',corner,[5,10,15],0.),('offset_entry',corner,[5,10,15],1.)]
    out=[]
    for name,segs,speeds,offset in definitions:
        points,turns=path_from_segments(segs)
        if name=='irregular_spacing':
            original=points;points=[original[0]];i=0;steps=[1,2,5,3,1,4]
            while i<len(original)-1:
                i=min(len(original)-1,i+steps[len(points)%len(steps)]);points.append(original[i])
        out.append((name,points,turns,speeds,offset))
    return out


def projection(points,arcs,x,y,last=0):
    best=None
    for i in range(max(0,last-5),min(len(points)-1,last+12)):
        a,b=points[i:i+2];dx=b[0]-a[0];dy=b[1]-a[1];d2=dx*dx+dy*dy
        t=max(0.,min(1.,((x-a[0])*dx+(y-a[1])*dy)/d2)) if d2>1e-12 else 0.
        dist=math.hypot(x-a[0]-t*dx,y-a[1]-t*dy)
        if best is None or dist<best[0]:best=(dist,arcs[i]+t*(arcs[i+1]-arcs[i]),i)
    return best


def local_path(points,arcs,progress):
    start=max(0.,progress-2.);end=min(arcs[-1],progress+22.)
    i=bisect.bisect_right(arcs,start);j=bisect.bisect_left(arcs,end)
    return [point_at(points,arcs,start)]+points[i:j]+[point_at(points,arcs,end)],start


def simulate(name,points,turns,speed,offset,mode,config=None):
    arcs=cumulative(points);x,y=points[0][:2];y+=offset
    yaw=math.atan2(points[1][1]-points[0][1],points[1][0]-points[0][0]);wheel=0.;pp=PurePursuit()
    policy=SteeringDynamics(config);last_idx=0;rows=[];failure=None
    analysis_end=arcs[-1]-10.
    # Fixed-speed tracking is not a goal-stop model. Avoid endpoint preview
    # collapse; real goal/stop behavior is covered by existing Control tests.
    max_steps=math.ceil((arcs[-1]+20)/(speed/3.6)/DT)
    for step in range(max_steps):
        error,progress,last_idx=projection(points,arcs,x,y,last_idx)
        if progress>=analysis_end:break
        path,start=local_path(points,arcs,progress)
        pose=(x,y+.035*math.sin(step*.71)+.015*math.sin(step*1.87),yaw+.006*math.sin(step*.83))
        base=calculate_lookahead_distance(speed);preview=base
        result=pp.compute(path,*pose,lookahead_distance_m=base)
        if result is None:failure='BASE_TARGET_INVALID';break
        if mode!='baseline':
            diagnostics=policy.preview(path,result,base,2.5,10.,DT)
            preview=diagnostics['lookahead_m']
            result=policy.continuous_compute(pp,path,pose,preview) if mode=='C' else pp.compute(path,*pose,lookahead_distance_m=preview)
        if result is None:failure='TARGET_INVALID';break
        raw=to_morai_front_steer(result['steering_normalized']);command=raw
        if mode!='baseline':command=policy.shape(raw,speed,result['curvature'],DT,mode)['command']
        alpha=math.atan2(result['target_left_m'],result['target_forward_m'])
        target_arc=start+result['target_arc_m'];global_idx=min(len(points)-2,bisect.bisect_right(arcs,target_arc)-1)
        rows.append(dict(t=step*DT,progress=progress,error_m=error,command=command,raw=raw,
            alpha=alpha,curvature=result['curvature'],lookahead=preview,target_index=global_idx,
            target_x=result['target_point'][0],target_y=result['target_point'][1],target_arc=target_arc))
        desired=-command*.610865;wheel+=(-math.expm1(-DT/.10))*(desired-wheel)
        v=speed/3.6;dyaw=v/2.84*math.tan(wheel)*DT
        x+=v*math.cos(yaw+dyaw/2)*DT;y+=v*math.sin(yaw+dyaw/2)*DT;yaw+=dyaw
    if not rows:return dict(failure=failure or 'NO_SAMPLES'),[]
    u=[r['command'] for r in rows];d1=[b-a for a,b in zip(u,u[1:])]
    d2=[b-a for a,b in zip(d1,d1[1:])];d3=[b-a for a,b in zip(d2,d2[1:])]
    def peak(values):return max((abs(v) for v in values),default=0.)
    entry=apex=unwind=0.
    if turns:
        a,b=turns[0];middle=(a+b)/2
        for prev,r in zip(rows,rows[1:]):
            growth=(abs(r['command'])-abs(prev['command']))/DT
            if a-5<=r['progress']<=a+5:entry=max(entry,growth)
            if middle-2<=r['progress']<=middle+2:apex=max(apex,abs(r['command']-prev['command']))
            if b-3<=r['progress']<=b+6:unwind=max(unwind,-growth)
    metrics=dict(scenario=name,speed_kmh=speed,candidate=mode,failure=failure,
        completed=rows[-1]['progress']>=analysis_end-speed/3.6*DT-.1,
        tracking_error_rms_m=math.sqrt(statistics.mean(r['error_m']**2 for r in rows)),
        tracking_error_max_m=max(r['error_m'] for r in rows),
        steering_rms=math.sqrt(statistics.mean(v*v for v in u)),
        max_steering=peak(u),mean_abs_steering=statistics.mean(abs(v) for v in u),
        startup_step_abs=abs(u[0]),steering_delta_peak_with_startup=max(abs(u[0]),peak(d1)),
        steering_delta_peak=peak(d1),steering_acceleration_peak=peak(d2)/DT**2,
        steering_jerk_peak=peak(d3)/DT**3,
        target_index_jump_peak=peak([b['target_index']-a['target_index'] for a,b in zip(rows,rows[1:])]),
        target_world_jump_peak_m=max((math.hypot(b['target_x']-a['target_x'],b['target_y']-a['target_y']) for a,b in zip(rows,rows[1:])),default=0.),
        backwards_target_moves=sum(b['target_arc']<a['target_arc']-1e-6 for a,b in zip(rows,rows[1:])),
        alpha_delta_peak=peak([b['alpha']-a['alpha'] for a,b in zip(rows,rows[1:])]),
        curvature_delta_peak=peak([b['curvature']-a['curvature'] for a,b in zip(rows,rows[1:])]),
        entry_growth_rate_peak=entry,apex_delta_peak=apex,exit_unwind_rate_peak=unwind)
    return metrics,rows


def run(output):
    output.mkdir(parents=True,exist_ok=True);all_metrics=[];traces={}
    for name,points,turns,speeds,offset in scenarios():
        for speed in speeds:
            for mode in ('baseline','A','B','C'):
                metrics,rows=simulate(name,points,turns,speed,offset,mode)
                all_metrics.append(metrics)
                if speed==speeds[1] and name in ('straight','corner_90','s_bend','irregular_spacing','offset_entry'):
                    key=f'{name}_{speed}_{mode}';traces[key]=rows
                    with (output/(key+'.csv')).open('w') as f:
                        writer=csv.DictWriter(f,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)
    summary={}
    for mode in ('baseline','A','B','C'):
        group=[m for m in all_metrics if m['candidate']==mode]
        summary[mode]={k:statistics.mean(m[k] for m in group) for k in (
            'tracking_error_rms_m','tracking_error_max_m','steering_rms','steering_delta_peak','steering_jerk_peak',
            'target_index_jump_peak','curvature_delta_peak','startup_step_abs','steering_delta_peak_with_startup','entry_growth_rate_peak','apex_delta_peak','exit_unwind_rate_peak')}
        summary[mode].update(failures=sum(bool(m['failure']) or not m['completed'] for m in group),
            worst_tracking_error_m=max(m['tracking_error_max_m'] for m in group),
            max_steering=max(m['max_steering'] for m in group))
    report=dict(assumptions='Kinematic bicycle; fixed speed; 100ms actuator lag; deterministic pose noise; no ROS/physical validation.',
        code_sha256={Path(m.__file__).name:hashlib.sha256(Path(m.__file__).read_bytes()).hexdigest() for m in (dynamics_module,pure_pursuit_module)},
        dt=DT,endpoint_policy='Last 10m excluded: fixed-speed tracking only; explicit goal-stop covered by unit tests.',config=vars(SteeringDynamicsConfig()),summary=summary,metrics=all_metrics)
    (output/'comparison.json').write_text(json.dumps(report,indent=2))
    with (output/'metrics.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=all_metrics[0].keys());writer.writeheader();writer.writerows(all_metrics)
    print(json.dumps(summary,indent=2))
    try:
        import matplotlib;matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,axes=plt.subplots(3,2,figsize=(13,10))
        for mode in ('baseline','A','B','C'):
            for column,name in enumerate(('straight_20','corner_90_10')):
                rows=traces[name+'_'+mode]
                axes[0,column].plot([r['t'] for r in rows],[r['command'] for r in rows],label=mode)
                axes[1,column].plot([r['t'] for r in rows],[r['error_m'] for r in rows])
                axes[2,column].plot([r['t'] for r in rows],[r['lookahead'] for r in rows])
        for col,title in enumerate(('Straight 20 km/h','90-degree R7m corner 10 km/h')):
            axes[0,col].set_title(title);axes[0,col].legend()
            for row,label in enumerate(('Normalized MORAI steering','Lateral error [m]','Lookahead [m]')):
                axes[row,col].set_ylabel(label);axes[row,col].grid(True)
            axes[2,col].set_xlabel('time [s]')
        fig.suptitle('Offline model only: identical noise, speed and actuator lag');fig.tight_layout();fig.savefig(output/'steering_comparison.png');plt.close(fig)
    except ImportError:pass


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True)
    run(parser.parse_args().output)
