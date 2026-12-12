#!/usr/bin/env python3
"""종료된 실제 원본으로 D 지면 seed 검색의 기하·성능만 비교한다."""
import argparse
from dataclasses import fields
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import statistics
import time
import numpy as np
import yaml
from shapely.geometry import Polygon
from edgenode_perception.lidar_obstacle_node import pointcloud_xyz
from edgenode_perception import lidar_obstacles as original
from edgenode_dynamic_overtake.throughput_roof import detect_clusters as roof_detector
from edgenode_dynamic_overtake.native_support_bounds import detector_variant
from edgenode_dynamic_overtake.ground_neighbors import detector_variant as ground_variant
from s4_failure_forensics import messages


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial',type=Path);parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--start-seconds',type=float,default=5.)
    parser.add_argument('--duration',type=float,default=2.)
    parser.add_argument('--maximum-frames-per-view',type=int,default=3)
    parser.add_argument('--repeats',type=int,default=3)
    args=parser.parse_args();assert not args.output.exists()
    if (args.maximum_frames_per_view<1 or args.repeats<1 or not math.isfinite(args.duration)
            or args.duration<=0):raise ValueError('양의 관측 범위와 반복 수가 필요합니다.')
    summary=json.loads((args.trial/'summary.json').read_text())
    start=summary['drive_started_ros_ns']+round(args.start_seconds*1e9);end=start+round(args.duration*1e9)
    views={k:{} for k in ['main','rear','roof_front']};clouds={k:{}for k in ['main','roof']};imus=[]
    diagnostic_names={'/perception/lidar_diagnostics':'main','/perception/rear_lidar_diagnostics':'rear',
        '/perception/roof_front_lidar_diagnostics':'roof_front'}
    topics=[*diagnostic_names,'/lidar/points','/lidar_rear/points','/Imu']
    for topic,receipt,message in messages(args.trial,topics,start-100_000_000,end+100_000_000):
        if topic in diagnostic_names:
            value=json.loads(message.data);views[diagnostic_names[topic]][value['source_stamp_ns']]=value
        else:
            source=message.header.stamp.sec*10**9+message.header.stamp.nanosec
            if topic=='/Imu':imus.append((source,message))
            else:clouds['main'if topic=='/lidar/points'else'roof'][source]=message
    results=[]
    for kind,diagnostics in views.items():
        cloud_set=clouds['main'if kind=='main'else'roof']
        available=sorted(set(diagnostics)&set(cloud_set))
        eligible=[s for s in available if start<=s<=end]
        indices=np.linspace(0,len(eligible)-1,min(len(eligible),args.maximum_frames_per_view),dtype=int)
        profile=Path('/workspace/config/s4_d')/('perception.yaml'if kind=='main'else'perception_rear.yaml'if kind=='rear'else'perception_roof_front.yaml')
        params=next(iter(yaml.safe_load(profile.read_text()).values()))['ros__parameters']
        config=original.LidarObstacleConfig(**{f.name:params[f.name]for f in fields(original.LidarObstacleConfig)if f.name in params})
        old=detector_variant(original.detect_clusters if kind=='main'else roof_detector);new=ground_variant(old)
        for index in indices:
            source=eligible[index];cloud=cloud_set[source];raw_hash=hashlib.sha256(bytes(cloud.data)).hexdigest()
            imu_stamp,imu=min(imus,key=lambda pair:abs(pair[0]-source));assert abs(imu_stamp-source)<=50_000_000
            q=imu.orientation;norm=math.hypot(q.x,q.y,q.z,q.w);assert norm>1e-12
            x,y,z,w=[v/norm for v in [q.x,q.y,q.z,q.w]]
            roll=math.atan2(2*(w*x+y*z),1-2*(x*x+y*y));pitch=math.asin(max(-1.,min(1.,2*(w*y-z*x))))
            points=original.gravity_ground_heights(pointcloud_xyz(cloud),roll,pitch)
            point_hash=hashlib.sha256(points.tobytes()).hexdigest();pose=diagnostics[source]['world_pose_xy_yaw']
            timings={'original':[],'native':[]};values={};statistics_by_backend={}
            for repeat in range(args.repeats):
                order=[('original',old),('native',new)]if repeat%2==0 else[('native',new),('original',old)]
                for name,detector in order:
                    stats={};debug=[]if params['publish_debug_clouds']else None;began=time.perf_counter()
                    values[name]=detector(points,config,diagnostics=stats,cluster_points=debug,footprint_tile_pose=pose)
                    timings[name].append((time.perf_counter()-began)*1000);statistics_by_backend[name]=stats
            a,b=values['original'],values['native'];same_fields=len(a)==len(b)and all(
                (u.center_xyz,u.point_count,u.component_id,u.min_xy,u.max_xy,u.oriented_corners_xy)==
                (v.center_xyz,v.point_count,v.component_id,v.min_xy,v.max_xy,v.oriented_corners_xy)for u,v in zip(a,b))
            difference=max((Polygon(u.footprint_xy()).hausdorff_distance(Polygon(v.footprint_xy()))
                for u,v in zip(a,b)),default=0.)if len(a)==len(b)else None
            unchanged=raw_hash==hashlib.sha256(bytes(cloud.data)).hexdigest()and point_hash==hashlib.sha256(points.tobytes()).hexdigest()
            row=dict(view=kind,source_ns=source,source_imu_delta_ms=abs(imu_stamp-source)/1e6,
                original_raw_data_sha256=raw_hash,all_levelled_points_sha256=point_hash,all_points=len(points),
                original_raw_and_all_points_unchanged=unchanged,clusters=len(a),metadata_and_winning_boxes_equal=same_fields,
                ground_statistics_equal=statistics_by_backend['original']==statistics_by_backend['native'],
                maximum_polygon_hausdorff_difference_m=difference,milliseconds=timings,
                medians_ms={k:statistics.median(v)for k,v in timings.items()})
            row['passed']=bool(unchanged and same_fields and row['ground_statistics_equal']and difference is not None and difference<=1e-10)
            results.append(row)
    spec=importlib.util.find_spec('edgenode_dynamic_overtake._ground_native')
    report=dict(scope='종료된 실제 원본의 검출 계산 비교만 수행; 새 실제 주행·충돌 안전 감사·추월 허가가 아님',
        trial=str(args.trial),start_seconds=args.start_seconds,duration_seconds=args.duration,
        backend_binary=spec.origin,backend_binary_sha256=hashlib.sha256(Path(spec.origin).read_bytes()).hexdigest(),
        command_arguments=vars(args)|dict(trial=str(args.trial),output=str(args.output)),results=results,
        passed=all(any(x['view']==kind for x in results)for kind in views)and all(x['passed']for x in results))
    args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print('원본 기하·전 포인트 보존 비교',report['passed'],'검토 시각',len(results),flush=True)
    for kind in views:
        rows=[x for x in results if x['view']==kind]
        print(kind,{name:statistics.median(x['medians_ms'][name]for x in rows)for name in ['original','native']}if rows else '자료 없음',flush=True)
    return 0 if report['passed']else 1


if __name__=='__main__':raise SystemExit(main())
