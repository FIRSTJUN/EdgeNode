#!/usr/bin/env python3
"""Closed D identity/position audit including rear views; truth is posthoc only."""
import argparse
import bisect
import collections
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from shapely.geometry import Polygon
from s4_live_trial_report import actor_box_polygon


def owned_observed_tracks(tracks,source_ns,shape,center):
    result=[]
    for track in tracks:
        if track.get('missed') or track.get('observed_ns')!=source_ns:continue
        error=math.dist(track['center_xy'],center)
        if error>4.5:continue
        if any(Polygon(piece).intersects(shape)for piece in track.get('source_footprints_raw',[])):
            result.append((track,error))
    return result


def audit(directory,tag,expect_follow=False):
    output=directory/('whole-view-identity-audit-'+tag+'.json');assert not output.exists()
    summary=json.loads((directory/'summary.json').read_text())
    assert summary.get('restored') and summary.get('final_stop_confirmed') and summary.get('rosbag_metadata_present')
    rows=[json.loads(line)for line in (directory/'samples-finalized.jsonl').open()]
    identifier=summary['obstacle_state']['actor_info']['id']['value'];series=collections.defaultdict(list)
    for row in rows:
        inventory=row.get('all_actor_truth_audit_only')
        if not inventory:continue
        ns=int(inventory['timestamp']);ns=ns*1000 if ns<10**17 else ns
        for actor in inventory['states']:
            name=actor['actor_info']['id']['value']
            if not series[name] or ns>series[name][-1][0]:series[name].append((ns,actor))
    times={name:[ns for ns,_ in data]for name,data in series.items()}
    def at(name,source):
        i=bisect.bisect_left(times.get(name,[]),source);data=series[name]
        if i==0 or i==len(data)or data[i][0]-data[i-1][0]>350_000_000:return None
        lo,a=data[i-1];hi,b=data[i];u=(source-lo)/(hi-lo)
        center=[a['bounding_box']['location'][k]+u*(b['bounding_box']['location'][k]-a['bounding_box']['location'][k])for k in ('x','y')]
        box=dict(a['bounding_box'],location=dict(a['bounding_box']['location'],x=center[0],y=center[1]))
        return center,box
    seen=set();expected=0;matched=0;ids=collections.Counter();duplicates=[];samples=[];rear=[]
    for row in rows:
        value=row['values'].get('/dynamic_tracking/tracks',{});source=value.get('source_stamp_ns')
        if source is None or source in seen or row['t']<2.:continue
        seen.add(source);ego=at('Ego',source);target=at(identifier,source)
        if ego is None or target is None:continue
        distance=math.dist(ego[0],target[0])
        if not 2.5<=distance<=50.:continue
        expected+=1;pose=value.get('ego_source_pose')
        if pose is None:continue
        yaw=pose[0][2];forward=(target[0][0]-ego[0][0])*math.cos(yaw)+(target[0][1]-ego[0][1])*math.sin(yaw)
        shape=Polygon(actor_box_polygon(target[1],row['values']['/localization/grid_convergence_deg'])).buffer(.35)
        candidates=owned_observed_tracks(value.get('tracks',[]),source,shape,target[0])
        if len(candidates)>1:duplicates.append(dict(source_ns=source,t_s=row['t'],ids=[track['id']for track,_ in candidates]))
        if len(candidates)!=1:continue
        track,error=candidates[0];key=value['tracker_session_id']+':'+str(track['id']);ids[key]+=1;matched+=1
        sample=dict(source_ns=source,t_s=row['t'],id=key,position_error_m=error,range_m=distance,rear=forward<0.)
        samples.append(sample)
        if forward<0.:rear.append(sample)
    quantiles=lambda xs:np.percentile(xs,[50,95,100]).tolist()if xs else None
    rear_error=quantiles([x['position_error_m']for x in rear]);all_error=quantiles([x['position_error_m']for x in samples])
    result=dict(scope='INDEPENDENT_POSTHOC_SOURCE_MATCHED_ACTOR_BOXES_FRONT_SIDE_REAR_NO_TRUTH_TO_ALGORITHM',
        minimum_range_m=2.5,maximum_range_m=50.,warmup_s=2.,expected_source_frames=expected,
        matched_unique_observed_frames=matched,match_fraction=matched/max(1,expected),ids=dict(ids),
        duplicate_vehicle_identity_epochs=duplicates,rear_unique_observed_frames=len(rear),
        all_view_position_error_p50_p95_max_m=all_error,rear_position_error_p50_p95_max_m=rear_error,
        expect_follow=expect_follow,summary_sha256=hashlib.sha256((directory/'summary.json').read_bytes()).hexdigest(),
        actor_api_called=False,rows=samples)
    result['success']=bool(expected>=30 and matched/max(1,expected)>=.90 and len(ids)==1 and not duplicates
        and all_error is not None and all_error[1]<=1.
        and (expect_follow or len(rear)>=5 and rear_error[1]<=1.))
    output.write_text(json.dumps(result,indent=2));return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('trial',type=Path);p.add_argument('--tag',required=True);p.add_argument('--expect-follow',action='store_true');a=p.parse_args()
    result=audit(a.trial,a.tag,a.expect_follow);print(json.dumps({k:v for k,v in result.items()if k!='rows'},indent=2));return 0 if result['success']else 1


if __name__=='__main__':raise SystemExit(main())
