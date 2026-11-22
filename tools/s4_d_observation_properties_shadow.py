#!/usr/bin/env python3
"""종료된 센서 원본에서 D 관측 메모리의 도형·상태·계산 시간을 비교한다."""
import argparse,json,time,statistics
from pathlib import Path
from edgenode_dynamic_overtake.scene_memory import SceneMemory
from edgenode_dynamic_overtake.observation_properties import CachedObservationProperties
from edgenode_dynamic_overtake.geometry_bounds import BASIS
from edgenode_planning.lane_geometry import PolylineIndex
from s4_failure_forensics import messages


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('trial',type=Path)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--warmup-seconds',type=float,default=40.)
    a=p.parse_args();assert not a.output.exists();summary=json.loads((a.trial/'summary.json').read_text())
    assert summary.get('restored')and summary.get('rosbag_metadata_present')
    reference=json.loads((a.trial/'global-path.json').read_text());index=PolylineIndex(reference)
    value={};old=SceneMemory(lambda:value);new=SceneMemory(lambda:value);new.static=CachedObservationProperties()
    seen=set();rows=[];start=summary['drive_started_ros_ns']-round(a.warmup_seconds*1e9)
    for topic,receipt,message in messages(a.trial,['/dynamic_tracking/tracks'],start,summary['supervisor_stop_requested_ros_ns']):
        v=json.loads(message.data);stamp=v.get('source_stamp_ns');scene=v.get('observation_scene',{})
        if not v.get('ready')or stamp in seen or not scene.get('points')or not v.get('ego_source_pose'):continue
        seen.add(stamp);value=v;pose=v['ego_source_pose'][0];points=scene['points']
        observed=[points[i:i+8]for i in range(0,len(points),8)];ego=index.project(pose[:2]);times={}
        variants=[('original',old),('candidate',new)]
        if len(rows)%2:variants.reverse()
        for name,memory in variants:
            began=time.perf_counter();memory.update(observed,index,ego,1.12,.1,
                pose=pose,stamp=stamp,now=stamp/1e9);times[name]=(time.perf_counter()-began)*1000
        state_equal=(old.debug==new.debug and len(old.static.tracks)==len(new.static.tracks)
            and old.static.stamp==new.static.stamp and old.static.sequence==new.static.sequence)
        shapes_equal=(old.geometry.wkb==new.geometry.wkb and old.static.geometry.wkb==new.static.geometry.wkb)
        if state_equal:
            for first,second in zip(old.static.tracks,new.static.tracks):
                state_equal=state_equal and {k:x for k,x in first.items()if k!='shape'}=={k:x for k,x in second.items()if k!='shape'}
                shapes_equal=shapes_equal and first['shape'].wkb==second['shape'].wkb
        row=dict(source_ns=stamp,milliseconds=times,observed=len(observed),memory_tracks=len(old.static.tracks),
                 metadata_and_source_history_equal=state_equal,exact_geometry_wkb_equal=shapes_equal,
                 cached_shapes=len(getattr(new.static,'_shape_properties',{})))
        rows.append(row)
        if not state_equal or not shapes_equal:break
        if len(rows)%100==0:print('종료 원본 동일성 비교',len(rows),flush=True)
    result=dict(scope='센서 원본의 관측 메모리 구성요소 비교만 수행. 실제 callback 전체 재현·주행 자격·최종 안전 감사 아님.',
        trial=str(a.trial),backend=BASIS,source_clocks_and_retirement_limits_unchanged=True,rows=rows,
        all_wkb_and_state_equal=bool(len(rows)>=30 and all(x['metadata_and_source_history_equal']and x['exact_geometry_wkb_equal']for x in rows)),
        median_ms={name:statistics.median(x['milliseconds'][name]for x in rows)for name in ['original','candidate']})
    a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2));print({k:v for k,v in result.items()if k!='rows'},flush=True)
    return 0 if result['all_wkb_and_state_equal']else 1
if __name__=='__main__':raise SystemExit(main())
