#!/usr/bin/env python3
"""Multi-condition offline validation. No ROS nodes or runtime parameter writes.

Engineering comparison tolerances are separate from the unchanged 2m watchdog.
They are fixed before collecting the matrix, not fitted to individual outcomes.
"""
import argparse,json,math
from pathlib import Path
from compare_straight_lookahead import road,simulate

TOLERANCES=dict(corner_peak_m=.005,corner_rms_m=.0025,relative=.05,
                recovery_seconds=.2,saturation_fraction=.01,corner_steering_rms=.005)


def assess(before,after):
    failures=[]
    for key,absolute in [('corner_max_error_m',TOLERANCES['corner_peak_m'])]:
        if after[key]>before[key]+max(absolute,abs(before[key])*TOLERANCES['relative']):failures.append(key)
    b,a=before['corner'],after['corner']
    if a['lateral_rms_m']>b['lateral_rms_m']+max(TOLERANCES['corner_rms_m'],b['lateral_rms_m']*.05):
        failures.append('corner_lateral_rms')
    if a['rms'] is not None and b['rms'] is not None and a['rms']>b['rms']+max(TOLERANCES['corner_steering_rms'],b['rms']*.05):
        failures.append('corner_steering_rms')
    if a['saturation_fraction']>b['saturation_fraction']+TOLERANCES['saturation_fraction']:
        failures.append('corner_saturation')
    if len(before['corner_recovery_seconds'])!=len(after['corner_recovery_seconds']):
        failures.append('missing_curve_recovery')
    else:
        for br,ar in zip(before['corner_recovery_seconds'],after['corner_recovery_seconds']):
            if br is None or ar is None or ar>br+max(TOLERANCES['recovery_seconds'],br*.1):
                failures.append('corner_recovery')
    if after['curve_lookahead_mismatch_steps']!=0:failures.append('curve_lookahead')
    if after['straight_max_error_m']>before['straight_max_error_m']+.005:failures.append('straight_peak')
    br,ar=before['straight']['lateral_rms_m'],after['straight']['lateral_rms_m']
    if ar>br+max(TOLERANCES['corner_rms_m'],br*.05):failures.append('straight_lateral_rms')
    return failures


def s_road():
    p=road(30.,1)[:-200]  # 200m straight, left bend ending north
    end=p[-1]
    p += [[end[0],end[1]+float(i),0.] for i in range(1,151)]
    x,y=p[-1][:2];r=30.;n=48
    p += [[x+r*(1-math.cos(i/n*math.pi/2)),y+r*math.sin(i/n*math.pi/2),0.] for i in range(1,n+1)]
    end=p[-1];p += [[end[0]+float(i),end[1],0.] for i in range(1,201)]
    return p


def run(output,compare_classifier=False,candidate_mode="spatial"):
    output.mkdir(parents=True,exist_ok=False)
    configurations=[('center',.1,.5,0.),('left_offset',.2,2.,1.3),('right_offset',-.2,-2.,2.7)]
    shapes=[('straight',road()),('gentle_left',road(60.,1)),('gentle_right',road(60.,-1)),
            ('sharp_left',road(10.,1)),('sharp_right',road(10.,-1)),('s_bends',s_road())]
    if compare_classifier:
        shapes.append(('mapped_straight_jitter',[[float(i),.005*math.sin(i*math.pi/2),0.] for i in range(501)]))
    results={}
    with (output/'progress.jsonl').open('x') as progress:
        for shape,points in shapes:
            for condition,offset,heading,phase in configurations:
                key=shape+'_'+condition
                kw=dict(offset_m=offset,heading_deg=heading,noise_phase=phase)
                if compare_classifier:
                    if shape=='mapped_straight_jitter':kw['curve_regions']=[]
                    before=simulate(points,True,classification_mode='raw',**kw)
                    after=simulate(points,True,classification_mode=candidate_mode,**kw)
                else:
                    before=simulate(points,False,**kw);after=simulate(points,True,**kw)
                failures=assess(before,after)
                result=dict(before=before,after=after,failures=failures)
                results[key]=result;progress.write(json.dumps(dict(case=key,**result))+'\n');progress.flush()
                print(key,'PASS' if not failures else failures,flush=True)
    convergence={}
    for hz in (30,60,120):
        before=simulate(road(60.,-1),compare_classifier,dt=1/hz,classification_mode='raw')
        after=simulate(road(60.,-1),True,dt=1/hz,classification_mode=candidate_mode if compare_classifier else 'raw')
        convergence[str(hz)]=dict(before_peak=before['corner_max_error_m'],after_peak=after['corner_max_error_m'],
                                  delta_m=after['corner_max_error_m']-before['corner_max_error_m'])
    straight_improved=all(v['after']['straight']['rms']<=v['before']['straight']['rms']
                          for k,v in results.items() if k.startswith(('straight_','mapped_straight_')))
    decision=all(not v['failures'] for v in results.values()) and straight_improved
    report=dict(compare_classifier=compare_classifier,candidate_mode=candidate_mode,tolerances=TOLERANCES,cases=results,time_step_study=convergence,
                cases_passed=sum(not v['failures'] for v in results.values()),case_count=len(results),
                straight_improved=straight_improved,eligible_for_limited_default=decision,
                limitation='Kinematic model with ideal longitudinal response; not MORAI driving validation.')
    (output/'validation.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='cases'},indent=2),flush=True)
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',required=True,type=Path)
    p.add_argument('--compare-classifier',action='store_true')
    p.add_argument('--candidate-mode',choices=['spatial','near'],default='spatial')
    a=p.parse_args();result=run(a.output,a.compare_classifier,a.candidate_mode)
    if not result['eligible_for_limited_default']:raise SystemExit(2)
