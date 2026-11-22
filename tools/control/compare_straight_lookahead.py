#!/usr/bin/env python3
"""Offline noisy-pose bicycle comparison, no ROS initialization or commands.

Longitudinal speed follows the existing corner envelope in an idealized model;
reported simulated speed is NOT MORAI measurement or PID validation.
"""
import argparse,json,math
from pathlib import Path
from edgenode_control.dynamic_lookahead import calculate_lookahead_distance
from edgenode_control.straight_lookahead import StraightLookahead
from edgenode_control.pure_pursuit import PurePursuit
from edgenode_planning.local_path_planner import LocalPathPlanner
from edgenode_planning.corner_speed_planner import CornerSpeedPlanner
from analyze_steering import steering_metrics


def road(radius=None,sign=1):
    pts=[[float(i),0.,0.] for i in range(201)]
    if radius:
        n=math.ceil(radius*math.pi/2)
        pts += [[200+radius*math.sin(i/n*math.pi/2),sign*radius*(1-math.cos(i/n*math.pi/2)),0.] for i in range(1,n+1)]
        end=pts[-1]
        pts += [[end[0],end[1]+sign*i,0.] for i in range(1,201)]
    else:pts += [[float(i),0.,0.] for i in range(201,501)]
    return pts


def curve_intervals(points):
    intervals=[];arc=0.
    for a,b,c in zip(points,points[1:],points[2:]):
        ab,bc,ac=math.dist(a[:2],b[:2]),math.dist(b[:2],c[:2]),math.dist(a[:2],c[:2]);arc+=ab
        if min(ab,bc,ac)<1e-9:continue
        k=abs(2*((b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]))/(ab*bc*ac))
        if k>=.003:
            if intervals and arc-intervals[-1][1]<=2.5:intervals[-1][1]=arc
            else:intervals.append([arc,arc])
    return intervals


def reference_error(points,x,y,index):
    # Evaluate on original GLOBAL geometry, including segments behind the pose.
    # A clipped local path may start ahead of the true pose due to GPS noise;
    # its nearest distance can contain longitudinal noise and is not cross-track error.
    best=None
    for a,b in zip(points[max(0,index-8):index+13],points[max(0,index-8)+1:index+14]):
        dx,dy=b[0]-a[0],b[1]-a[1];d2=dx*dx+dy*dy
        if d2<=1e-18:continue
        fraction=max(0.,min(1.,((x-a[0])*dx+(y-a[1])*dy)/d2))
        distance=math.hypot(x-a[0]-fraction*dx,y-a[1]-fraction*dy)
        if best is None or distance<best[0]:best=(distance,math.atan2(dy,dx))
    if best is None:raise AssertionError('Global reference geometry unavailable')
    return best


def simulate(points,extended,cap=50.,noise=True,*,offset_m=.1,heading_deg=.5,
             noise_phase=0.,dt=1/30,actuator_tau=.12,classification_mode='raw',curve_regions=None,initial_pose=None):
    pp=PurePursuit();lp=LocalPathPlanner();speed_planner=CornerSpeedPlanner();guard=StraightLookahead()
    x,y,yaw=(0.,offset_m,math.radians(heading_deg)) if initial_pose is None else initial_pose
    v=0.;wheel=0.;index=arc=None
    steering={'straight':[],'corner':[]};errors={'straight':[],'corner':[]}
    legacy_errors={'straight':[],'corner':[]}
    targets=[];speeds=[];active=0;profile=None;first_curve=None;saturation=0
    entry_errors=[];exit_errors=[];saturation_runs=[];saturation_start=None
    intervals=curve_intervals(points) if curve_regions is None else curve_regions
    recoveries=[dict(exit_time=None,stable_since=None,recovery_s=None) for _ in intervals]
    length=sum(math.dist(a[:2],b[:2]) for a,b in zip(points,points[1:]))
    period=max(1,round(.1/dt));curve_ld_mismatch=0;latest_ld_release_arc=None
    for step in range(math.ceil(180/dt)):
        t=step*dt;now=int((t+1)*1e9)
        mx=x+(.02*math.sin(17*t+noise_phase) if noise else 0)
        my=y+(.025*math.sin(17*t+noise_phase)+.015*math.sin(7*t+noise_phase) if noise else 0)
        myaw=yaw+(.004*math.sin(11*t+noise_phase) if noise else 0)
        local=lp.extract(points,mx,my,previous_index=index,previous_arc_m=arc)
        if not local:raise AssertionError('local path invalid')
        index,arc=local['nearest_index'],local['progress_arc_m']
        if arc>=length-22:break
        if step%period==0 or profile is None:
            raw=speed_planner.plan(points,arc,local['points'],cap)
            if raw is None:raise AssertionError('speed profile invalid')
            profile=dict(raw,status='VALID',frame_id='map',stamp_ns=now,progress_arc_m=arc)
            receive=now
        desired=profile['target_speed_kmh']/3.6
        v=max(0.,min(desired,v+.8*dt))
        base=calculate_lookahead_distance(v*3.6)
        baseline=pp.compute(local['points'],mx,my,myaw,lookahead_distance_m=base)
        if baseline is None:raise AssertionError('baseline target invalid')
        a,b=local['points'][baseline['nearest_segment_index']:baseline['nearest_segment_index']+2]
        angle=math.atan2(b[1]-a[1],b[0]-a[0])-myaw
        heading=abs(math.degrees(math.atan2(math.sin(angle),math.cos(angle))))
        ld=guard.update(base,v*3.6,profile,receive,now,'map',baseline['nearest_distance_m'],heading,enabled=extended,use_spatial_curvature=classification_mode=='spatial',use_near_curvature=classification_mode=='near')
        result=pp.compute(local['points'],mx,my,myaw,lookahead_distance_m=ld)
        if result is None:raise AssertionError('extended target invalid')
        cmd=max(-.7,min(.7,-result['steering_normalized']))
        wheel+=(-cmd*pp.max_wheel_angle_rad-wheel)*min(1.,dt/actuator_tau)
        yaw+=v/pp.wheelbase_m*math.tan(wheel)*dt
        x+=v*math.cos(yaw)*dt;y+=v*math.sin(yaw)*dt
        legacy=pp.compute(local['points'],x,y,yaw,lookahead_distance_m=base)
        if legacy is None:raise AssertionError('true target invalid')
        error,tangent=reference_error(points,x,y,index)
        truth_heading=abs(math.degrees(math.atan2(math.sin(tangent-yaw),math.cos(tangent-yaw))))
        phase='corner' if any(start-25<=arc<=end+25 for start,end in intervals) else 'straight'
        errors[phase].append(error);legacy_errors[phase].append(legacy['nearest_distance_m'])
        steering[phase].append((t,cmd))
        in_curve=any(start-5<=arc<=end+2 for start,end in intervals)
        if in_curve and ld!=base:curve_ld_mismatch+=1
        if curve_ld_mismatch:raise AssertionError('straight mode leaked into curve entry or active curve')
        if error>2:raise AssertionError('2 m safety threshold exceeded')
        for (start,end),state in zip(intervals,recoveries):
            if arc<end or state['recovery_s'] is not None:continue
            if state['exit_time'] is None:state['exit_time']=t
            if error<=.02 and truth_heading<=1.:
                if state['stable_since'] is None:state['stable_since']=t
                if t-state['stable_since']>=.5:
                    state['recovery_s']=state['stable_since']-state['exit_time']
            else:state['stable_since']=None
        active+=int(ld>base+1e-6);saturation+=int(abs(cmd)>=.699)
        if any(start-5<=arc<=start+5 for start,end in intervals):entry_errors.append(error)
        if any(end-2<=arc<=end+10 for start,end in intervals):exit_errors.append(error)
        if abs(cmd)>=.699:
            if saturation_start is None:saturation_start=t
        elif saturation_start is not None:
            saturation_runs.append(t-saturation_start);saturation_start=None
        if first_curve is None and profile['target_speed_kmh']<cap-.1:first_curve=arc
        targets.append(profile['target_speed_kmh']);speeds.append(v*3.6)
    else:
        raise AssertionError('Model did not complete its route in 180 seconds')
    if saturation_start is not None:saturation_runs.append(t+dt-saturation_start)
    metrics={}
    for phase in steering:
        samples=steering[phase];values=errors[phase]
        variation=sum(abs(b[1]-a[1]) for a,b in zip(samples,samples[1:]) if 0<b[0]-a[0]<.6)
        metrics[phase]=dict(steering_metrics(samples),total_variation=variation,
                           saturation_fraction=sum(abs(v)>=.699 for _,v in samples)/len(samples) if samples else 0.,
                           lateral_rms_m=math.sqrt(sum(v*v for v in values)/len(values)) if values else 0.)
    return dict(**metrics,straight_max_error_m=max(errors['straight'],default=0),
                corner_max_error_m=max(errors['corner'],default=0),
                legacy_corner_max_error_m=max(legacy_errors['corner'],default=0),
                corner_recovery_seconds=[s['recovery_s'] for s in recoveries],
                curve_lookahead_mismatch_steps=curve_ld_mismatch,
                extended_steps=active,saturated_steps=saturation,first_speed_reduction_arc_m=first_curve,
                saturation_episode_seconds=saturation_runs,corner_entry_peak_m=max(entry_errors,default=0.),
                corner_exit_peak_m=max(exit_errors,default=0.),
                max_target_kmh=max(targets),max_simulated_speed_kmh=max(speeds),steps=step,
                model=dict(dt=dt,offset_m=offset_m,heading_deg=heading_deg,
                           noise_phase=noise_phase,noise=noise,actuator_tau=actuator_tau,classification_mode=classification_mode,initial_pose=initial_pose))


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',required=True,type=Path);a=p.parse_args()
    results={}
    for name,radius,sign in [('straight',None,1),('gentle_left',60.,1),('gentle_right',60.,-1),
                             ('sharp_left',10.,1),('sharp_right',10.,-1)]:
        points=road(radius,sign)
        before=simulate(points,False);after=simulate(points,True)
        results[name]=dict(before=before,after=after,
            corner_not_worse=after['corner_max_error_m']<=before['corner_max_error_m']+1e-6)
        print(name,json.dumps(results[name]),flush=True)
    a.output.mkdir(parents=True,exist_ok=False)
    (a.output/'comparison.json').write_text(json.dumps(results,indent=2)+'\n')
    if not all(v['corner_not_worse'] for v in results.values()):
        raise SystemExit('DO NOT ENABLE: corner maximum path error degraded')


if __name__=='__main__':main()
