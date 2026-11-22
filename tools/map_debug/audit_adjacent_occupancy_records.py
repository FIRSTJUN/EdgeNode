#!/usr/bin/env python3
"""Audit real UNKNOWN decisions without changing runtime gates or measurements.

PASS/FAIL refer to a specific evidence check, never universal physical truth.
UNAVAILABLE differs from NOT_EVALUABLE (no valid region in which to test).
Exact later-scan associations are retrospective and never backdated.
"""
import argparse
from collections import Counter,defaultdict
import copy
import csv
from decimal import Decimal
import hashlib
import json
import math
from pathlib import Path
import re
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'ros2_ws/src/edgenode_planning'))
from edgenode_planning.map_matcher import MapMatcher
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.lane_structure import LaneStructureAnalyzer
from edgenode_planning.adjacent_candidates import AdjacentCandidateAnalyzer
from edgenode_planning.lane_policy import LanePolicyStore,map_fingerprint

TF_REQUEST=re.compile(r'Requested time ([0-9.]+).*latest data is at time ([0-9.]+)')


def finite(x):return type(x) in (int,float) and math.isfinite(x)


def scan_key(x):
    # Error messages explicitly record microsecond resolution; require exact
    # agreement at that resolution, not a generic nearest-time association.
    return int(Decimal(str(x))*1_000_000) if finite(x) and x>0 else None


def request_info(packet):
    for reason in packet.get('rejection_reasons',[]):
        match=TF_REQUEST.search(reason)
        if match:
            requested,latest=map(float,match.groups())
            return dict(requested_stamp_s=requested,latest_tf_stamp_s=latest,tf_lag_s=requested-latest,raw_reason=reason)
    return None


def later_exact_scan(records,index):
    request=request_info(records[index])
    if request is None:return None
    original=records[index]['generated_stamp_s'];candidates=[]
    for other,p in enumerate(records):
        if p.get('tf_status')!='EXACT_STAMP' or scan_key(p.get('stamp_s'))!=scan_key(request['requested_stamp_s']):continue
        available=p.get('generated_stamp_s')
        if finite(available) and original<available<=original+.5:candidates.append((available,other))
    if not candidates:return dict(request,available=False)
    available,other=min(candidates)
    return dict(request,available=True,source_record_index=other,available_at_s=available,delay_s=available-original,
                can_apply_at_original_time=False,association='EXACT_REQUESTED_SCAN_ID_AT_RECORDED_MICROSECOND_PRECISION')


def same_packet_sizes(packet,tolerance_m=1e-6):
    pose=packet.get('ego_map');objects=packet.get('objects_base',[]);tracks=packet.get('tracks',[])
    result=[]
    if packet.get('frame_id')!='map' or not isinstance(pose,list) or len(pose)!=3 or not all(finite(v) for v in pose):return result
    x,y,h=pose;c,s=math.cos(h),math.sin(h)
    for track_index,t in enumerate(tracks):
        xy=t.get('observed_map_xy_m',[])
        if len(xy)!=2 or not all(finite(v) for v in xy):continue
        candidates=[]
        for object_index,o in enumerate(objects):
            center=o.get('center',[]);size=o.get('size',[])
            if len(center)!=3 or len(size)!=3 or not all(finite(v) for v in center+size) or min(size)<=0:continue
            bx,by=center[:2];mapped=[x+c*bx-s*by,y+s*bx+c*by]
            d=math.hypot(xy[0]-mapped[0],xy[1]-mapped[1])
            if d<=tolerance_m:candidates.append((d,object_index,size))
        if len(candidates)!=1:continue
        residual,obj,size=candidates[0]
        result.append(dict(track_index=track_index,track_id=t.get('id'),objects_base_index=obj,observed_size_m=size,
            map_residual_m=residual,method='SAME_PACKET_RECORDED_EGO_PLANAR_TRANSFORM; ONE_TO_ONE',
            measurement_valid_after=t.get('measurement_valid'),velocity_valid_after=t.get('velocity_valid'),
            uncertainty_bound_verified=False))
    counts=Counter(r['objects_base_index'] for r in result)
    return [r for r in result if counts[r['objects_base_index']]==1]


def check(status,reason,**evidence):return dict(status=status,reason=reason,evidence=evidence)


def row_stamp(row):
    d=row.get('data',{});d=d if isinstance(d,dict) else {}
    if type(row.get('source_stamp_ns')) is int and row['source_stamp_ns']>0:return row['source_stamp_ns']*1e-9
    if finite(d.get('stamp_s')) and d['stamp_s']>0:return d['stamp_s']
    stamp=d.get('header',{}).get('stamp',{})
    if finite(stamp.get('sec')) and finite(stamp.get('nanosec')):
        t=stamp['sec']+stamp['nanosec']*1e-9
        if t>0:return t
    transforms=d.get('transforms',[])
    times=[t.get('header',{}).get('stamp',{}) for t in transforms]
    values=[t['sec']+t['nanosec']*1e-9 for t in times if finite(t.get('sec')) and finite(t.get('nanosec'))]
    return max(values) if values and max(values)>0 else None


def inventory_archives(root,start,end):
    aliases=dict(odom='/localization/odometry',local_path='/planning/local_path',global_path='/planning/global_path')
    topics={'/localization/odometry','/planning/local_path','/planning/global_path','/planning/lane_structure','/tf','/tf_static','/perception/lane_occupancy'}
    nearest={};files=[]
    for path in sorted(set(root.rglob('events.jsonl'))|set(root.rglob('snapshots.jsonl'))):
        if any(part.startswith(('install','build','stage','synthetic')) for part in path.parts):continue
        rows=0
        with path.open() as stream:
            for line_number,line in enumerate(stream,1):
                try:row=json.loads(line)
                except ValueError:continue
                rows+=1
                source=[]
                if isinstance(row.get('latest'),dict):
                    source=[dict(key=k,data=d) for k,d in row['latest'].items() if isinstance(d,dict)]
                else:source=[row]
                for item in source:
                    topic=item.get('topic',item.get('key'));topic=aliases.get(topic,topic)
                    if topic not in topics:continue
                    stamp=row_stamp(item)
                    if stamp is None:continue
                    gap=max(start-stamp,stamp-end,0.)
                    value=dict(file=str(path),line_number=line_number,topic=topic,stamp_s=stamp,
                        gap_to_capture_window_s=gap,within_point_one_s_of_capture=gap<=.1,
                        used_as_synchronous_input=False,source_kind='OTHER_ARCHIVED_SESSION_REQUIRES_IDENTITY_AND_TIME_BINDING')
                    if topic not in nearest or gap<nearest[topic]['gap_to_capture_window_s']:nearest[topic]=value
        files.append(dict(file=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),row_count=rows))
    return dict(files=files,nearest_by_topic=nearest,
        any_temporally_overlapping_input=any(x['within_point_one_s_of_capture'] for x in nearest.values()),
        limitation='Nearest archive records are inventory only; never merged across time/session by vehicle-position similarity')


def audit(args):
    from edgenode_planning.adjacent_occupancy import AdjacentOccupancyAnalyzer
    from edgenode_perception.lane_maneuver_shadow import connect
    from edgenode_perception.lidar_visibility import in_sensor_view
    from edgenode_perception.apf_shadow import inside_polygon
    records=json.loads(args.record.read_text());original=copy.deepcopy(records)
    m=MapMatcher(args.map_dir);p=DijkstraPlanner(args.map_dir);a=LaneStructureAnalyzer(m,p)
    identity=map_fingerprint(args.map_dir);policy=LanePolicyStore(args.policy,args.map_dir,a)
    source_hash=hashlib.sha256(args.record.read_bytes()).hexdigest();matches={};profile_ids=set()
    baseline=json.loads(args.baseline.read_text())
    if baseline.get('source_sha256')!=source_hash:raise ValueError('BASELINE_SOURCE_HASH_MISMATCH')
    old_results={(r['record_index'],s['direction']):s for r in baseline['rows'] for s in r['result']['candidates']}
    if len(old_results)!=len(records)*2:raise ValueError('BASELINE_JUDGMENT_COVERAGE_MISMATCH')
    core=AdjacentOccupancyAnalyzer(a.geometry,identity['digest'],identity['files']['link_set.json'],{}, {},
        connector=connect,sensor_view=in_sensor_view,inside_polygon=inside_polygon,
        qualification_errors=['NO_QUALIFIED_CORRIDOR_OR_SENSOR_EVIDENCE_IN_RECORD'])
    for i,packet in enumerate(records):
        pose=packet.get('ego_map')
        if packet.get('tf_status')=='EXACT_STAMP' and isinstance(pose,list) and len(pose)==3 and all(finite(v) for v in pose):
            m.previous_link_id=None;match=m.match(pose[0],pose[1],math.degrees(pose[2]))
            matches[i]=match
            if match:profile_ids.add(match['link_id'])
    profiles=AdjacentCandidateAnalyzer(a,sorted(profile_ids));judgments=[];integration=[]
    for i,packet in enumerate(records):
        match=matches.get(i);pose=packet.get('ego_map');time=packet.get('generated_stamp_s');stamp=packet.get('stamp_s')
        late=later_exact_scan(records,i);associations=same_packet_sizes(packet)
        reconstructed=copy.deepcopy(packet)
        for item in associations:
            reconstructed['tracks'][item['track_index']]['observed_size_m']=copy.deepcopy(item['observed_size_m'])
        if reconstructed.get('tracks'):
            for old,new in zip(packet['tracks'],reconstructed['tracks']):
                for field in ('measurement_valid','velocity_valid','uncertainty_m','age_s'):
                    if old.get(field)!=new.get(field):raise ValueError('QUALIFICATION_OR_MEASUREMENT_CHANGED')
        integration.append(dict(record_index=i,same_packet_sizes=associations,late_exact_scan=late,
            enriched_packet=reconstructed,source_packet_retained=True))
        derived=None;center=None
        if match:
            center=a.geometry.project(match['link_id'],pose[:2]);derived=profiles.query(match['link_id'],center['station'])
        # Derived map relation is useful evidence, but cannot stand in for a
        # recorded, fresh, ordered-route-validated planning diagnostic.
        lane_input=dict(current_link_id=None if match is None else match['link_id'],map_match_status='UNKNOWN',fresh=False,
            evidence_origin='OFFLINE_RECORDED_POSE_GEOMETRY; NO_SYNCHRONOUS_ROUTE_OR_POSE_STAMP',lane_change_permission=dict(left='UNKNOWN',right='UNKNOWN'))
        if derived:
            for side in ('left','right'):lane_input['adjacent_candidate_'+side]=derived[side]
        replay=core.evaluate(lane_input,reconstructed,time,lane_receive_age=None,occupancy_receive_age=None,source_exclusive=False)
        if late and late.get('available'):
            future_index=late['source_record_index'];future=copy.deepcopy(records[future_index]);future_match=matches.get(future_index)
            future_lane=dict(current_link_id=None if future_match is None else future_match['link_id'],map_match_status='UNKNOWN',fresh=False,
                evidence_origin='LATER_AVAILABLE_SAME_SCAN; NO_BACKDATING',lane_change_permission=dict(left='UNKNOWN',right='UNKNOWN'))
            if future_match:
                future_center=a.geometry.project(future_match['link_id'],future['ego_map'][:2])
                future_sides=profiles.query(future_match['link_id'],future_center['station'])
                for side in ('left','right'):future_lane['adjacent_candidate_'+side]=future_sides[side]
            for association in same_packet_sizes(future):future['tracks'][association['track_index']]['observed_size_m']=copy.deepcopy(association['observed_size_m'])
            integration[-1]['late_available_reassessment']=core.evaluate(future_lane,future,late['available_at_s'],
                lane_receive_age=None,occupancy_receive_age=None,source_exclusive=False)
        source_tf_fail=request_info(packet)
        policy_scopes=[dict(policy_id=e['policy_id'],verification=e['verification']['status'],
            lane_count=e['same_direction_lane_count']) for e in policy.entries if match and e['link_id']==match['link_id'] and e['s_start_m']<=center['station']<e['s_end_m']]
        for side in ('left','right'):
            gates={}
            gates['current_link_match']=check('PASS' if match else 'UNAVAILABLE' if pose is None else 'FAIL',
                'OFFLINE_POINT_HEADING_MATCH_ONLY; ORDERED_ROUTE_TIME_UNVERIFIED' if match else 'RECORDED_ALIGNED_POSE_MISSING' if pose is None else 'MAP_MATCH_REJECTED',
                match=match,station_m=None if center is None else center['station'],recorded_link_id=packet.get('lanes',{}).get('current',{}).get('lane_id'))
            candidate=derived[side] if derived else None
            gates['adjacent_candidate']=check('PASS' if candidate and candidate['status']=='ADJACENT_CANDIDATE' else 'UNAVAILABLE' if candidate is None else 'FAIL',
                'SUPPORTED_OFFLINE_GEOMETRIC_ADJACENCY' if candidate and candidate['status']=='ADJACENT_CANDIDATE' else 'NO_SUPPORTED_SAME_DIRECTION_ADJACENCY_AT_RECORDED_POSE' if candidate and candidate['status']=='NO_ADJACENT_EVIDENCE' else 'CANDIDATE_RELATION_AMBIGUOUS_OR_MISSING',
                candidate=candidate,scope='OFFLINE_EXISTING_ALGORITHM; NOT_RECORDED_LANE_STRUCTURE')
            gates['lane_width']=check('UNAVAILABLE','NO_INDEPENDENTLY_VERIFIED_WIDTH_OR_DRIVABLE_CORRIDOR',current_policy_lookup=policy_scopes,
                policy_lookup_is_historical=False,centerline_spacing_is_width=False)
            gates['lidar_observation_range']=check('NOT_EVALUABLE','FULL_REGION_AND_QUALIFIED_VISIBILITY_REQUIRED',
                raw_ground_cell_count=len(packet.get('observed_ground_cells_base',[])),cell_size_m=packet.get('observed_cell_size_m'),
                qualified_cell_count=len(packet.get('simple_observed_cells_base',[])),source_verified=packet.get('verified'),
                source_rejection='OCCUPANCY_VISIBILITY_MODEL_UNVERIFIED' in packet.get('rejection_reasons',[]))
            gates['sensor_time_alignment']=check('UNAVAILABLE','NO_ODOMETRY_STAMP_BRACKET_OR_SAME_TIME_LOCAL_PATH',
                source_age_at_generation_s=time-stamp if finite(stamp) and stamp>0 and finite(time) else None,
                lidar_source_stamps_agree=packet.get('source_stamp_s')==stamp if stamp and packet.get('source_stamp_s') else None,
                odometry_alignment=packet.get('odometry_alignment'),local_path_stamp=None)
            gates['coordinate_transform']=check('FAIL' if source_tf_fail else 'PASS' if packet.get('tf_status')=='EXACT_STAMP' else 'UNAVAILABLE',
                'TF_NOT_YET_AVAILABLE_AT_ORIGINAL_DECISION' if source_tf_fail else 'EXACT_STAMP_REPORTED_BUT_FULL_CHAIN_NOT_ARCHIVED',
                reported_tf_status=packet.get('tf_status'),error=source_tf_fail,
                matrix_base_from_lidar_available='matrix_base_from_lidar' in packet,late_association=late)
            tracks=packet.get('tracks',[])
            gates['tracked_obstacles']=check('FAIL' if tracks else 'UNAVAILABLE','MEASUREMENT_AND_VELOCITY_NOT_QUALIFIED' if tracks else 'NO_PROCESSED_TRACK_RESULT_AT_ORIGINAL_TIME',
                track_count=len(tracks),measurement_valid_count=sum(t.get('measurement_valid') is True for t in tracks),
                velocity_valid_count=sum(t.get('velocity_valid') is True for t in tracks),
                valid_motion_fit_count=sum(t.get('motion_candidate',{}).get('valid') is True for t in tracks),
                original_observed_size_count=sum('observed_size_m' in t for t in tracks),recovered_observed_size_count=len(associations),
                same_packet_association_is_calibration=False)
            gates['lidar_occlusion']=check('NOT_EVALUABLE','NO_QUALIFIED_OCCLUSION_MASK_OR_REQUIRED_CORRIDOR',
                explicit_occlusion_status=packet.get('occlusion_status'),empty_detections_are_clear=False)
            gates['other']=check('UNAVAILABLE','LEGACY_SCHEMA_AND_MISSING_SYNCHRONOUS_ROUTE_PROVENANCE',
                missing_fields=[k for k in ('odometry_alignment','matrix_base_from_lidar','simple_verified','simple_qualification_sha256','simple_observed_cells_base') if k not in packet],
                runtime_profile_scope_mismatch=match['link_id'] not in ('A219BS010404','A219BS010403','A219BS010405') if match else None,
                recorded_lane_structure_available=False,recorded_local_path_available=False)
            old=old_results[i,side];new=next(x for x in replay['candidates'] if x['direction']==side)
            judgments.append(dict(record_index=i,direction=side,source_file_sha256=source_hash,source_json_pointer=f'/{i}',
                baseline_status=old['occupied_status'],baseline_reason=old['reason'],baseline_first_executed_blocker=old['reason'][0],
                original_evidence_primary_blocker='COORDINATE_TRANSFORM_UNAVAILABLE' if source_tf_fail else 'NO_SUPPORTED_GEOMETRIC_ADJACENCY' if candidate and candidate['status']=='NO_ADJACENT_EVIDENCE' else 'INPUT_UNAVAILABLE',
                gates=gates,status_after_integration=new['occupied_status'],integrated_result=new,
                status_change=old['occupied_status']!=new['occupied_status'],threshold_relaxation=False,
                measurement_available_at_original_time=packet.get('tf_status')=='EXACT_STAMP',
                late_measurement_can_be_backdated=False))
    valid=[r for r in records if r.get('tf_status')=='EXACT_STAMP' and finite(r.get('stamp_s')) and r['stamp_s']>0]
    all_generated=[r['generated_stamp_s'] for r in records if finite(r.get('generated_stamp_s'))]
    archives=inventory_archives(args.archive_root,min(all_generated),max(all_generated))
    category_counts={key:dict(Counter(j['gates'][key]['status'] for j in judgments)) for key in judgments[0]['gates']}
    summary=dict(kind='REAL_RECORD_EVIDENCE_AUDIT; GATES_UNCHANGED; NO_AREA_OR_OBSERVATIONS_FABRICATED',
        source_file=str(args.record),source_sha256=source_hash,map_fingerprint=identity,
        baseline_file=str(args.baseline),baseline_sha256=hashlib.sha256(args.baseline.read_bytes()).hexdigest(),
        packets=len(records),judgments=len(judgments),valid_measurement_packets=len(valid),unique_valid_scans=len({scan_key(r['stamp_s']) for r in valid}),
        repeated_valid_scan_packets=len(valid)-len({scan_key(r['stamp_s']) for r in valid}),
        baseline=dict(Counter(j['baseline_status'] for j in judgments)),after=dict(Counter(j['status_after_integration'] for j in judgments)),
        status_changes=sum(j['status_change'] for j in judgments),changes_from_relaxed_thresholds=0,
        generated_corridors=sum('corridor_geometry' in j['integrated_result'] for j in judgments),
        source_checksums_unchanged=hashlib.sha256(args.record.read_bytes()).hexdigest()==source_hash,
        baseline_executed_blocker_counts=dict(Counter(j['baseline_first_executed_blocker'] for j in judgments)),
        evidence_primary_blocker_counts=dict(Counter(j['original_evidence_primary_blocker'] for j in judgments)),
        category_counts=category_counts,derived_current_links=dict(Counter(m['link_id'] for m in matches.values() if m)),
        tf_pending_packets=sum(request_info(r) is not None for r in records),
        tf_pending_with_later_exact_scan=sum(bool(x['late_exact_scan'] and x['late_exact_scan'].get('available')) for x in integration),
        late_available_states=dict(Counter(r['occupied_status'] for x in integration for r in x.get('late_available_reassessment',{}).get('candidates',[]))),
        same_packet_track_sizes_recovered=sum(len(x['same_packet_sizes']) for x in integration),
        max_size_association_residual_m=max((s['map_residual_m'] for x in integration for s in x['same_packet_sizes']),default=None),
        max_valid_source_age_s=max(r['generated_stamp_s']-r['stamp_s'] for r in valid),
        archives_nearest=archives['nearest_by_topic'],archived_sources_scanned=len(archives['files']),
        raw_input_unchanged=records==original,runtime_profile_scope_unchanged=True,
        important='Counts overlap. FAIL means a named criterion was not met, not physical proof of no lane/occlusion. TF recovery uses later availability, never past decisions.')
    args.output.mkdir(parents=True,exist_ok=True)
    if not summary['source_checksums_unchanged'] or not summary['raw_input_unchanged']:raise ValueError('RAW_SOURCE_CHANGED_DURING_AUDIT')
    for name,data in (('summary.json',summary),('integration.json',integration),('archive_inventory.json',archives)):
        (args.output/name).write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')
    (args.output/'judgments.jsonl').write_text(''.join(json.dumps(j,allow_nan=False)+'\n' for j in judgments))
    columns=['record_index','direction','baseline_status','status_after_integration','baseline_first_executed_blocker','original_evidence_primary_blocker']+list(category_counts)
    with (args.output/'judgments.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=columns);writer.writeheader()
        for j in judgments:writer.writerow({**{k:j[k] for k in columns if k not in category_counts},**{k:j['gates'][k]['status']+': '+j['gates'][k]['reason'] for k in category_counts}})
    with (args.output/'tf_recovery_timeline.csv').open('w',newline='') as stream:
        columns=('record_index','requested_stamp_s','latest_tf_stamp_s','tf_lag_s','source_record_index','available_at_s','delay_s','can_apply_at_original_time')
        writer=csv.DictWriter(stream,fieldnames=columns);writer.writeheader()
        for item in integration:
            late=item['late_exact_scan']
            if late and late.get('available'):writer.writerow(dict(record_index=item['record_index'],**{k:late[k] for k in columns if k!='record_index'}))
    print(json.dumps(summary,indent=2))


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--record',type=Path,default=ROOT/'local_data/apf_input_audit/occupancy_live_fixed.json')
    p.add_argument('--map-dir',type=Path,default=ROOT/'local_data/kcity_mgeo')
    p.add_argument('--policy',type=Path,default=ROOT/'ros2_ws/src/edgenode_planning/config/lane_policy.kcity_route.json')
    p.add_argument('--baseline',type=Path,default=ROOT/'local_data/adjacent_occupancy_20261111/real_replay.json')
    p.add_argument('--archive-root',type=Path,default=ROOT/'local_data');p.add_argument('--output',type=Path,required=True)
    audit(p.parse_args())


if __name__=='__main__':main()
