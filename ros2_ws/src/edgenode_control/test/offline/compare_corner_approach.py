#!/usr/bin/env python3
"""Current C vs forward preview/response/feed-forward. No ROS or commands."""
import argparse,bisect,csv,hashlib,json,math,statistics,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from offline.compare_steering import path_from_segments,projection
from offline.reference_steering_c import SteeringDynamics as ReferenceC
from edgenode_control.steering_dynamics import SteeringDynamics,SteeringDynamicsConfig,cumulative,point_at
from edgenode_control.pure_pursuit import PurePursuit
from edgenode_control.dynamic_lookahead import calculate_lookahead_distance
from edgenode_control.steering_command import to_morai_front_steer
DT=1/30


def local_path(points,arcs,progress):
    """Match Planning: projection-first, 20m forward, original vertices kept."""
    end=min(arcs[-1],progress+20.)
    i=bisect.bisect_right(arcs,progress);j=bisect.bisect_left(arcs,end)
    raw=[point_at(points,arcs,progress)]+points[i:j]+[point_at(points,arcs,end)]
    out=[raw[0]]
    for a,b in zip(raw,raw[1:]):
        n=max(1,math.ceil(math.dist(a[:2],b[:2])/2.))
        for k in range(1,n+1):out.append([v+(z-v)*k/n for v,z in zip(a,b)])
    return out,progress


def policies():
    return dict(A=None,
        B=SteeringDynamicsConfig(corner_preview_distance_m=20.),
        C=SteeringDynamicsConfig(corner_preview_distance_m=20.,corner_response_gain_m=4.),
        D=SteeringDynamicsConfig(corner_preview_distance_m=20.,corner_response_gain_m=4.))


class FeedForwardCandidate(SteeringDynamics):
    """Rejected experimental option; feed-forward is NOT shipped in runtime."""
    def shape(self,raw,speed_kmh,curvature,dt,candidate='C'):
        original=raw;ff=0.
        if self.bend_distance is not None:
            zone=max(10.,2*(self.lookahead or 2.5))
            approach=max(0.,1-self.bend_distance/zone)
            fade=1-min(1.,abs(self.current_curvature)/max(1e-9,abs(self.lead_curvature)))
            angle=-math.atan(2.84*self.lead_curvature)/.610865
            ff=max(-.04,min(.04,angle*.08))*approach*fade
            if raw*ff<0 and abs(raw)>2*abs(ff):ff=0.
        r=super().shape(max(-.7,min(.7,raw+ff)),speed_kmh,curvature,dt,candidate)
        r.update(raw_pp_command=original,feedforward_command=ff)
        return r


def cases():
    gentle=[(40.,0.),(35*math.pi/3,1/35),(30.,0.)]
    corner=[(40.,0.),(7*math.pi/2,1/7),(30.,0.)]
    definitions=[('straight',[(85.,0.)],[5,20,50],0.),
        ('gentle_left',gentle,[10,30,50],0.),('gentle_right',[(d,-k) for d,k in gentle],[10,30,50],0.),
        ('corner_90',corner,[5,10,15],0.),
        ('s_bend',[(40.,0.),(18*math.pi/3,1/18),(36*math.pi/3,-1/18),(18*math.pi/3,1/18),(30.,0.)],[10,20,30],0.),
        ('entry',[(40.,0.),(12*math.pi/2,1/12),(30.,0.)],[10,20,30],0.),
        ('exit',[(40.,0.),(10*math.pi/2,1/10),(40.,0.)],[10,20,30],0.),
        ('irregular',corner,[5,10,15],0.),('offset',corner,[5,10,15],1.)]
    result=[]
    for name,segs,speeds,offset in definitions:
        points,turns=path_from_segments(segs)
        if name=='irregular':
            original=points;points=[original[0]];i=0
            while i<len(original)-1:
                i=min(len(original)-1,i+[1,2,5,3,1,4][len(points)%6]);points.append(original[i])
        result.append((name,points,turns,speeds,offset))
    return result


def mean(values):return statistics.mean(values) if values else None


def onset(rows,key,entry,sign,threshold=.025):
    eligible=[r for r in rows if entry-12<=r['progress']<=entry+4]
    for i in range(len(eligible)-3):
        if all(-sign*r[key]>=threshold for r in eligible[i:i+4]):return entry-eligible[i]['progress']
    return None


def simulate(case,speed,mode,noise=True):
    name,points,turns,_,offset=case;arcs=cumulative(points)
    policy=ReferenceC() if mode=='A' else FeedForwardCandidate(policies()[mode]) if mode=='D' else SteeringDynamics(policies()[mode]);pp=PurePursuit()
    x,y=points[0][:2];y+=offset;yaw=0.;wheel=0.;last=0;rows=[];failure=None
    for step in range(math.ceil((arcs[-1]+20)/(speed/3.6)/DT)):
        error,s,last=projection(points,arcs,x,y,last)
        if s>=arcs[-1]-10:break
        path,start=local_path(points,arcs,s)
        pose=(x,y+(.035*math.sin(step*.71)+.015*math.sin(step*1.87) if noise else 0.),yaw+(.006*math.sin(step*.83) if noise else 0.))
        base=calculate_lookahead_distance(speed);r=pp.compute(path,*pose,lookahead_distance_m=base)
        if r is None:failure='PROJECTION_INVALID';break
        preview=policy.preview(path,r,base,2.5,10.,DT)
        r=policy.continuous_compute(pp,path,pose,preview['lookahead_m'])
        if r is None:failure='TARGET_INVALID';break
        raw=to_morai_front_steer(r['steering_normalized'])
        shaped=policy.shape(raw,speed,r['curvature'],DT,'C');u=shaped['command']
        ia,ib,ic=points[max(0,last-1)],points[last],points[min(len(points)-1,last+1)]
        la=math.dist(ia[:2],ib[:2]);lb=math.dist(ib[:2],ic[:2]);lc=math.dist(ia[:2],ic[:2])
        true_k=2*((ib[0]-ia[0])*(ic[1]-ia[1])-(ib[1]-ia[1])*(ic[0]-ia[0]))/(la*lb*lc) if min(la,lb,lc)>1e-6 else 0.
        correction=u-max(-.7,min(.7,-math.atan(2.84*true_k)/.610865))
        rows.append(dict(apex_correction=correction,t=step*DT,progress=s,distance_to_entry=turns[0][0]-s if turns else None,
            error_m=error,raw_pp=raw,raw_with_ff=shaped['raw_command'],final=u,
            lookahead=preview['lookahead_m'],target_curvature=r['curvature'],
            target_x=r['target_point'][0],target_y=r['target_point'][1],
            preview_curvature=preview['path_curvature'],filtered_curvature=preview['filtered_path_curvature'],
            bend_distance=preview.get('bend_distance_m'),filter_tau=shaped['filter_tau_sec'],
            feedforward=shaped.get('feedforward_command',0.)))
        wheel+=(-math.expm1(-DT/.10))*(-u*.610865-wheel)
        dyaw=speed/3.6/2.84*math.tan(wheel)*DT
        x+=speed/3.6*math.cos(yaw+dyaw/2)*DT;y+=speed/3.6*math.sin(yaw+dyaw/2)*DT;yaw+=dyaw
    if not rows:return dict(failure=failure or 'NO_SAMPLES'),rows
    u=[r['final'] for r in rows];d1=[b-a for a,b in zip(u,u[1:])];d2=[b-a for a,b in zip(d1,d1[1:])];d3=[b-a for a,b in zip(d2,d2[1:])]
    apex=[r['error_m'] for r in rows if any(abs(r['progress']-(a+b)/2)<=2 for a,b in turns)]
    apex_rows=[r for r in rows if any(abs(r['progress']-(a+b)/2)<=2 for a,b in turns)]
    exit_rows=[r for r in rows if turns and turns[-1][1]+2<=r['progress']<=turns[-1][1]+6]
    peak=lambda v:max((abs(x) for x in v),default=0.)
    metrics=dict(scenario=name,speed_kmh=speed,candidate=mode,noise=noise,failure=failure,
        completed=rows[-1]['progress']>=arcs[-1]-10-speed/3.6*DT-.1,
        path_rms_error_m=math.sqrt(mean([r['error_m']**2 for r in rows])),
        path_max_error_m=max(r['error_m'] for r in rows),steering_delta_peak=peak(d1),
        steering_jerk_peak=peak(d3)/DT**3,steering_rms=math.sqrt(mean([v*v for v in u])),
        max_steering=peak(u),max_feedforward=peak([r['feedforward'] for r in rows]),
        apex_rms_error_m=math.sqrt(mean([v*v for v in apex])) if apex else None,
        apex_correction_rms=math.sqrt(mean([r['apex_correction']**2 for r in apex_rows])) if apex_rows else None,
        exit_residual_steering=mean([abs(r['final']) for r in exit_rows]))
    if turns:
        a,b=turns[0];mid=next(i for i in range(len(arcs)-1) if arcs[i+1]>=(a+b)/2)
        p0,p1,p2=points[max(0,mid-1):mid+2]
        sign=1. if (p1[0]-p0[0])*(p2[1]-p1[1])-(p1[1]-p0[1])*(p2[0]-p1[0])>0 else -1.
        metrics.update(raw_start_distance_m=onset(rows,'raw_pp',a,sign),
            final_start_distance_m=onset(rows,'final',a,sign),
            combined_start_distance_m=onset(rows,'raw_with_ff',a,sign))
    else:metrics.update(raw_start_distance_m=None,final_start_distance_m=None,combined_start_distance_m=None)
    return metrics,rows


def run(output):
    output.mkdir(parents=True,exist_ok=True);results=[];traces={}
    for case in cases():
        name,_,turns,speeds,_=case
        for speed in speeds:
            for mode in policies():
                noisy,rows=simulate(case,speed,mode,True);clean,clean_rows=simulate(case,speed,mode,False)
                for k in ('raw_start_distance_m','final_start_distance_m','combined_start_distance_m'):noisy[k]=clean[k]
                results.append(noisy)
                if speed==speeds[1] and name in ('straight','gentle_left','corner_90','s_bend','entry','exit'):
                    key=f'{name}_{speed}_{mode}';traces[key]=clean_rows
                    for suffix,data in (('noisy',rows),('clean',clean_rows)):
                        with (output/f'{key}_{suffix}.csv').open('w') as f:
                            w=csv.DictWriter(f,fieldnames=data[0].keys());w.writeheader();w.writerows(data)
    summary={}
    keys=('path_rms_error_m','apex_correction_rms','apex_rms_error_m','exit_residual_steering','steering_delta_peak','steering_jerk_peak','raw_start_distance_m','final_start_distance_m')
    for mode in policies():
        group=[r for r in results if r['candidate']==mode]
        summary[mode]={k:mean([r[k] for r in group if r[k] is not None]) for k in keys}
        summary[mode].update(failures=sum(bool(r['failure']) or not r['completed'] for r in group),max_steering=max(r['max_steering'] for r in group),max_feedforward=max(r['max_feedforward'] for r in group))
    report=dict(assumptions='30Hz kinematic bicycle, 100ms actuator lag, fixed speed. Local path matches Planning: projection-first, 20m forward, max 2m subdivision preserving vertices. Geometry timing measured with no pose noise; other metrics identical noisy inputs. No ROS or vehicle commands.',
        onset_definition='correct-direction normalized steering >=0.025 sustained 4 frames, positive distance means before curve start',
        runtime_sha256=hashlib.sha256((Path(__file__).resolve().parents[2]/'edgenode_control/steering_dynamics.py').read_bytes()).hexdigest(),
        experiment_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        rejected_feedforward=dict(gain=.08,max_normalized=.04,test_only=True),
        reference_sha256=hashlib.sha256(Path(__file__).with_name('reference_steering_c.py').read_bytes()).hexdigest(),
        configs={k:vars(v) if v is not None else 'frozen current C' for k,v in policies().items()},summary=summary,metrics=results)
    (output/'comparison.json').write_text(json.dumps(report,indent=2))
    with (output/'metrics.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=results[0].keys());w.writeheader();w.writerows(results)
    print(json.dumps(summary,indent=2))
    try:
        import matplotlib;matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,axes=plt.subplots(4,2,figsize=(13,12))
        for col,key in enumerate(('gentle_left_30','corner_90_10')):
            for mode in policies():
                rows=traces[key+'_'+mode];x=[r['distance_to_entry'] for r in rows]
                for row,field in enumerate(('lookahead','raw_pp','final','error_m')):axes[row,col].plot(x,[r[field] for r in rows],label=mode)
            for row,label in enumerate(('lookahead [m]','raw PP steering','final steering','lateral error [m]')):
                axes[row,col].set_ylabel(label);axes[row,col].set_xlim(15,-20);axes[row,col].axvline(0,color='k',linestyle=':');axes[row,col].grid(True)
            axes[0,col].set_title(key);axes[0,col].legend();axes[-1,col].set_xlabel('distance to curve entry [m], driving toward negative')
        fig.suptitle('Noiseless geometry timing; fixed-speed offline model');fig.tight_layout();fig.savefig(output/'corner_approach.png');plt.close(fig)
    except ImportError:pass


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);run(p.parse_args().output)
