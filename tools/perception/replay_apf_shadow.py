#!/usr/bin/env python3
"""Offline replay of recorded MORAI inputs, no ROS publication or timestamp rewrite."""
import argparse
import json
from collections import Counter
from pathlib import Path
from edgenode_perception.morai_trial import TrialPolicy


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--events',required=True)
    parser.add_argument('--output',required=True)
    args=parser.parse_args()
    output=Path(args.output);output.mkdir(parents=True,exist_ok=False)
    latest={};rows=[];policy=TrialPolicy()
    for line in Path(args.events).open():
        event=json.loads(line);topic=event['topic']
        if topic in ('/planning/local_path','/localization/odometry'):latest[topic]=event
        if 'fusion' not in topic:continue
        d=event['data']
        path=latest.get('/planning/local_path');odom=latest.get('/localization/odometry')
        if not path or not odom:continue
        points=[(p['pose']['position']['x'],p['pose']['position']['y']) for p in path['data']['poses']]
        pos=odom['data']['pose']['pose']['position']
        fresh=(path['frame_id']==odom['frame_id'] and bool(path['frame_id']) and
               all(abs(d['stamp_s']-v['source_stamp_s'])<=.5 for v in (path,odom)) and
               all(d.get('freshness',{}).get(k,{}).get('fresh') is True for k in ('lidar','camera','odom','path')))
        try:
            r=policy.evaluate(d,points,(pos['x'],pos['y']),d['stamp_s'],fresh)
        except Exception as exc:
            r=dict(candidates={},selected_side=None,selection_status='INVALID_RECORDED_GEOMETRY',
                   target_speed_kmh=0.,actuation_enabled=False,rejection_reasons=[str(exc)])
        r.update(recorded_stamp_s=d['stamp_s'],source='OFFLINE_REAL_MORAI_RECORD_REPLAY')
        rows.append(r)
    (output/'status.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    summary=dict(source='OFFLINE_REAL_MORAI_RECORD_REPLAY',records=len(rows),
                 frames_with_candidates=sum(bool(r['candidates']) for r in rows),
                 frames_with_selected_detour=sum(r.get('selected_side') is not None for r in rows),
                 selection_statuses=dict(Counter(r['selection_status'] for r in rows)),
                 candidate_rejections=dict(Counter(reason for r in rows for c in r['candidates'].values() for reason in c['rejection_reasons'])),
                 reasons=dict(Counter(reason for r in rows for reason in r['rejection_reasons'])),
                 all_actuation_disabled=bool(rows) and all(r['actuation_enabled'] is False for r in rows))
    (output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
