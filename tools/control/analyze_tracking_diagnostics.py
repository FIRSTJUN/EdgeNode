#!/usr/bin/env python3
"""Analyze atomic Control snapshots offline; no ROS or runtime parameter writes."""
import argparse,csv,json,math
from collections import Counter
from pathlib import Path
from analyze_steering import number,stats,steering_metrics


def rows_from_events(events):
    rows=[];previous=None
    for event in events:
        if event.get('topic')!='/control/tracking_diagnostics':continue
        try:d=json.loads(event['message']['data'])
        except (ValueError,TypeError,KeyError):continue
        if not isinstance(d,dict):continue
        context=d.get('context') or {};selected=d.get('selected') or {};base=d.get('baseline') or {}
        pose=d.get('pose') or [None,None,None];target=selected.get('target_point') or [None,None,None]
        row=dict(t_s=event['t_s'],stamp_ns=d.get('stamp_ns'),state=d.get('state'),reason=d.get('reason_code'),
            straight_mode=d.get('straight_mode'),straight_reason=d.get('straight_reason'),
            base_lookahead_m=context.get('base_lookahead_m'),selected_lookahead_m=context.get('selected_lookahead_m'),
            front_steer=d.get('front_steer'),baseline_pp=base.get('steering_normalized'),selected_pp=selected.get('steering_normalized'),
            target_speed_kmh=d.get('target_speed_kmh'),measured_speed_kmh=d.get('measured_speed_kmh'),
            path_error_m=selected.get('nearest_distance_m'),heading_error_deg=context.get('heading_error_deg'),
            x_m=pose[0],y_m=pose[1],yaw_rad=pose[2],target_x_m=target[0],target_y_m=target[1],
            path_revision=d.get('path_revision'),max_spacing_m=(d.get('path_geometry') or {}).get('max_spacing_m'),
            max_path_heading_step_deg=(d.get('path_geometry') or {}).get('max_heading_step_deg'))
        if previous and all(number(v) is not None for v in (row['stamp_ns'],previous['stamp_ns'])):
            dt=(row['stamp_ns']-previous['stamp_ns'])/1e9
            if 0<dt<.6:
                if all(number(v) is not None for v in (row['yaw_rad'],previous['yaw_rad'])):
                    delta=row['yaw_rad']-previous['yaw_rad']
                    row['pose_yaw_step_deg']=math.degrees(math.atan2(math.sin(delta),math.cos(delta)))
                if all(number(v) is not None for v in (row['target_x_m'],row['target_y_m'],previous['target_x_m'],previous['target_y_m'])):
                    row['target_point_step_m']=math.hypot(row['target_x_m']-previous['target_x_m'],row['target_y_m']-previous['target_y_m'])
                if all(number(v) is not None for v in (row['front_steer'],previous['front_steer'])):
                    row['command_rate_per_s']=(row['front_steer']-previous['front_steer'])/dt
        rows.append(row);previous=row
    return rows


def summarize(rows):
    tracking=[r for r in rows if r['state']=='TRACKING']
    groups={}
    for mode in sorted({r['straight_mode'] for r in tracking if r['straight_mode'] is not None}):
        selected=[r for r in tracking if r['straight_mode']==mode]
        errors=[float(r['path_error_m']) for r in selected if number(r['path_error_m']) is not None]
        groups[mode]=dict(samples=len(selected),steering=steering_metrics([(r['t_s'],r['front_steer']) for r in selected]),
            path_error=stats(errors),lateral_rms_m=math.sqrt(sum(v*v for v in errors)/len(errors)) if errors else None,
            target_speed=stats([number(r['target_speed_kmh']) for r in selected]),
            measured_speed=stats([number(r['measured_speed_kmh']) for r in selected]))
    return dict(samples=len(rows),tracking_samples=len(tracking),groups=groups,
        fallback_reasons=dict(Counter(r['straight_reason'] for r in tracking)),
        control_states=dict(Counter(r['reason'] for r in rows)),
        conclusion='NO_TRACKING_EVIDENCE' if not tracking else 'OBSERVED_INPUTS_ONLY',
        limitations=['Control callback snapshots remove inter-topic timing ambiguity for controller inputs.',
                     'Pose/yaw steps and target steps can reflect real motion; they are not automatically sensor noise.',
                     'Corner recovery and physical actuator improvement require matched moving runs and actual vehicle telemetry.'])


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    with (a.directory/'messages.jsonl').open() as f:rows=rows_from_events(json.loads(line) for line in f)
    result=summarize(rows);a.output.mkdir(parents=True,exist_ok=False)
    (a.output/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    if rows:
        keys=sorted({k for r in rows for k in r})
        with (a.output/'control_ticks.csv').open('x') as f:
            w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
