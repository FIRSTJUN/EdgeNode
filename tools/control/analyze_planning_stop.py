#!/usr/bin/env python3
"""Offline ROS text-log timeline; no ROS nodes or runtime commands."""
import argparse,csv,json,re
from pathlib import Path


def analyze(lines,duration_sec=None):
    events=[];motion_entry=None;stops=[]
    for line in lines:
        match=re.search(r'\[(\d+)\.(\d+)\].*?\]: (.*)',line)
        if not match:continue
        ns=int(match[1])*1_000_000_000+int(match[2].ljust(9,'0')[:9]);message=match[3]
        event=dict(stamp_ns=ns,message=message);events.append(event)
        transition=re.search(r'FSM transition: (\w+) -> (\w+)',message)
        if transition:
            previous,state=transition.groups()
            if state in ('NORMAL_DRIVE','OBSTACLE_AVOID') and previous not in ('NORMAL_DRIVE','OBSTACLE_AVOID'):
                motion_entry=ns
            if state=='SAFETY_STOP':
                elapsed=(ns-motion_entry)/1e9 if motion_entry is not None else None
                stops.append(dict(stamp_ns=ns,previous_state=previous,
                    motion_entry_ns=motion_entry,seconds_since_motion_entry=elapsed,
                    current_configured_duration_sec=duration_sec,
                    duration_consistent=elapsed is not None and duration_sec is not None and abs(elapsed-duration_sec)<.2))
    for stop in stops:
        ns=stop['stamp_ns']
        stop['window_5s']=[e for e in events if ns-5_000_000_000<=e['stamp_ns']<=ns+5_000_000_000]
        later_ready=next((e for e in events if e['stamp_ns']>ns and re.search(r'FSM transition: .* -> READY',e['message'])),None)
        stop['later_ready_delay_sec']=(later_ready['stamp_ns']-ns)/1e9 if later_ready else None
        last_corner=next((e for e in reversed(events) if e['stamp_ns']<ns and 'CORNER_SPEED_HARD_LIMIT' in e['message']),None)
        stop['seconds_since_last_corner_warning']=(ns-last_corner['stamp_ns'])/1e9 if last_corner else None
        structured=next((e for e in events if abs(e['stamp_ns']-ns)<1_000_000_000 and 'PLANNING_SAFETY_STOP ' in e['message']),None)
        stop['recorded_snapshot']=json.loads(structured['message'].split('PLANNING_SAFETY_STOP ',1)[1]) if structured else None
    return dict(stops=stops,events=events,
        limitation='Text logs cannot recover unrecorded sensor/path/speed topics; elapsed motion-entry time is not a recorded parameter-enable timestamp.')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('log',type=Path)
    p.add_argument('--duration-sec',type=float);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();report=analyze(a.log.read_text().splitlines(),a.duration_sec)
    a.output.mkdir(parents=True,exist_ok=False)
    (a.output/'analysis.json').write_text(json.dumps(report,indent=2)+'\n')
    with (a.output/'stop_windows.csv').open('x') as f:
        writer=csv.DictWriter(f,fieldnames=['stop_stamp_ns','relative_s','message']);writer.writeheader()
        for stop in report['stops']:
            for e in stop['window_5s']:
                writer.writerow(dict(stop_stamp_ns=stop['stamp_ns'],relative_s=(e['stamp_ns']-stop['stamp_ns'])/1e9,message=e['message']))
    print(json.dumps({k:v for k,v in report.items() if k!='events'},indent=2))


if __name__=='__main__':main()
