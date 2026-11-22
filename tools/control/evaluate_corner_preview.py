#!/usr/bin/env python3
"""Offline, recorded-input counterfactual and optional bicycle comparison.
No ROS nodes, commands or parameter writes. Errors in replay remain observed,
not predictions under the changed commands. Output must be a new directory.
"""
import argparse,json,math,bisect,statistics
from collections import Counter
from pathlib import Path
from edgenode_planning.steering_geometry import preview,sample
from edgenode_control.straight_lookahead import StraightLookahead
from edgenode_control.path_feasibility import assess
from edgenode_control.pure_pursuit import PurePursuit
from analyze_steering import steering_metrics


def ns(h):return h['stamp']['sec']*1_000_000_000+h['stamp']['nanosec']


def metrics(rows):
    return dict(samples=len(rows),steering=steering_metrics([(r['source_s'],r['command']) for r in rows],max_gap=.1),
        saturated_samples=sum(abs(r['command'])>=.69999 for r in rows),
        saturation_seconds=sum(abs(r['command'])>=.69999 for r in rows)/30,
        extended_fraction=sum(r['extended'] for r in rows)/len(rows) if rows else 0.,
        fallback_reasons=dict(Counter(r['reason'] for r in rows)))


def run(directory,output,model=False):
    events=[json.loads(l) for l in (directory/'messages.jsonl').open()]
    paths={v['path_id']:v['points'] for l in (directory/'paths.jsonl').open() for v in [json.loads(l)]}
    global_ids={e['message']['path_id'] for e in events if e['topic']=='/planning/global_path'}
    if len(global_ids)!=1:raise ValueError('Route changes require separate replay sessions')
    points=paths[next(iter(global_ids))]
    local={ns(e['message']['header']):paths[e['message']['path_id']] for e in events if e['topic']=='/planning/local_path'}
    data=[dict(json.loads(e['message']['data']),t=e['t_s']) for e in events if e['topic']=='/control/tracking_diagnostics']
    guard=StraightLookahead();pp=PurePursuit();before=[];after=[];blocked=[];rows=[];cache={};max_replay_diff=0.
    for d in data:
        if d['state']!='TRACKING':guard.reset();continue
        profile=dict(d['profile']);arc=profile['progress_arc_m']
        if arc not in cache:cache[arc]=json.dumps(preview(points,arc),allow_nan=False)
        profile.update(steering_geometry_json=cache[arc],status='VALID')
        local_road=sample(local[d['path_source_stamp_ns']],0.,100.,5.)
        profile['steering_local_curvature_5m']=max(abs(k) for a,k in local_road['samples']) if local_road else None
        now=d['context']['loop_stamp_ns'];receive=d['stamp_ns']-d['receive_ages_s']['profile']*1e9
        base=d['context']['base_lookahead_m'];path=local[d['path_source_stamp_ns']]
        ld=guard.update(base,d['measured_speed_kmh'],profile,receive,now,'map',d['selected']['nearest_distance_m'],
            d['context']['heading_error_deg'],enabled=True,use_near_curvature=True)
        r=pp.compute(path,*d['pose'],lookahead_distance_m=ld)
        old=pp.compute(path,*d['pose'],lookahead_distance_m=d['context']['selected_lookahead_m'])
        if old is None or r is None:raise ValueError('Missing PP target; candidate cannot be approved')
        cmd=max(-.7,min(.7,-r['steering_normalized']))
        max_replay_diff=max(max_replay_diff,abs(max(-.7,min(.7,-old['steering_normalized']))-d['front_steer']))
        before.append(dict(t=d['t'],source_s=(d['stamp_ns']-data[0]['stamp_ns'])/1e9,command=d['front_steer'],extended=False,reason=d['straight_reason']))
        after.append(dict(t=d['t'],source_s=(d['stamp_ns']-data[0]['stamp_ns'])/1e9,command=cmd,extended=ld>base+1e-9,reason=guard.reason))
        f=assess(profile,d['measured_speed_kmh'],2.84,.610865,.7,now_ns=now,receive_ns=receive,frame='map')
        if f['status']=='INFEASIBLE':blocked.append(dict(t=d['t'],progress_arc_m=arc,**f))
        rows.append(dict(t_s=d['t'],arc_m=arc,observed_error_m=d['selected']['nearest_distance_m'],
            observed_speed_kmh=d['measured_speed_kmh'],observed_target_kmh=d['target_speed_kmh'],
            before_command=d['front_steer'],candidate_command=cmd,base_lookahead_m=base,candidate_lookahead_m=ld,
            candidate_reason=guard.reason,feasibility=f['status']))
    report=dict(recording=str(directory),max_replay_command_difference=max_replay_diff,before=metrics(before),
        counterfactual=metrics(after),first_impossible_corner=blocked[0] if blocked else None,
        feasibility_blocked_samples=len(blocked),observed_lateral_rms_m=math.sqrt(statistics.mean(r['observed_error_m']**2 for r in rows)),
        observed_max_error_m=max(r['observed_error_m'] for r in rows),
        limitations=['Counterfactual commands use recorded positions; unchanged observed errors are not candidate performance.',
            'Curvature guard uses configured model dimensions; simulator VehicleSpec remains unverified.',
            'No boundary-certified path relocation was performed.'])
    output.mkdir(parents=True,exist_ok=False)
    import csv
    with (output/'recorded_input_comparison.csv').open('x') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    if model:
        from compare_straight_lookahead import simulate
        from validate_straight_lookahead import assess as assess_performance
        # Recorded initial position and a contiguous original-route slice through
        # the difficult corner. The longitudinal/actuator response is hypothetical.
        arcs=[0.]
        for a,b in zip(points,points[1:]):arcs.append(arcs[-1]+math.dist(a[:2],b[:2]))
        start=max(0,bisect.bisect_right(arcs,80.)-1);end=bisect.bisect_left(arcs,355.)+1
        segment=points[start:end];origin=arcs[start]
        # Physically meaningful turns rather than tiny digitization vertices.
        samples=preview(points,80.,280.)['spatial']['samples'];intervals=[]
        for a,k in samples:
            if abs(k)<.025 or not origin<=a<=arcs[end-1]:continue
            a-=origin
            if intervals and a-intervals[-1][1]<=6.:intervals[-1][1]=a
            else:intervals.append([a,a])
        results={}
        initial=next(d['pose'] for d in data if d['state']=='TRACKING')
        for mode in ['raw','near']:
            try:results[mode]=simulate(segment,True,classification_mode=mode,initial_pose=initial,curve_regions=intervals)
            except AssertionError as ex:results[mode]=dict(failed=str(ex))
        if all('failed' not in v for v in results.values()):
            results['regressions']=assess_performance(results['raw'],results['near'])
        results['limitation']='Same original MGeo route; synthetic pose noise and ideal speed response, not MORAI replay dynamics.'
        report['recorded_map_model']=results
    (output/'comparison.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path)
    p.add_argument('--output',required=True,type=Path);p.add_argument('--model',action='store_true')
    a=p.parse_args();run(a.directory,a.output,a.model)
