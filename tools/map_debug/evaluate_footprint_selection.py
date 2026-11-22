#!/usr/bin/env python3
"""Reuse immutable existing candidates; compare clearances against fresh capture.

No generation, no vehicle commands. Fresh observations are checked against the
cached stationary context. All recommendations remain diagnostic STOP_REQUIRED.
"""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import sys
from time import monotonic,perf_counter
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(Path(__file__).resolve().parent),str(ROOT/'tools/perception'),str(ROOT/'ros2_ws/src/edgenode_planning'),str(ROOT/'ros2_ws/src/edgenode_perception')]
from evaluate_offline_avoidance import context
from evaluate_current_direct_overtake import points
from review_optical_candidates import matrix,read_cloud
from edgenode_planning.footprint_selection import measure_candidate,select_for_clearance
from edgenode_planning.apf_path_selection import path_hash
from edgenode_planning.lane_geometry import LaneGeometry
from edgenode_planning.route_reconstruction import RouteReconstructor
from edgenode_planning.continuous_adjacent import explore
from edgenode_planning.lane_policy import map_fingerprint
from edgenode_planning.offline_avoidance import boxes
from edgenode_planning.current_path_occupancy import map_to_base
from edgenode_planning.spatial_occupancy import intersect_voxels
from edgenode_perception.occupancy_tracking import aligned_pose
from edgenode_perception.lane_occupancy import OccupancyMeasurements
from nav_msgs.msg import Odometry
from rosidl_runtime_py.set_message import set_message_fields


def assess(candidates,capture,output,map_dir,preferred_gap):
    output.mkdir(parents=True,exist_ok=True)
    files=sorted(candidates.glob('candidate_*m.json'),key=lambda p:float(p.stem[10:-1]))
    if len(files)!=33:raise ValueError('EXPECTED_EXISTING_33_CANDIDATES')
    before={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in files}
    original=json.loads((candidates/'summary.json').read_text())
    source_inputs=json.loads((candidates/'inputs/summary.json').read_text())
    manifest=json.loads((capture/'manifest.json').read_text());pairs=[r for r in manifest['pairs'] if r['paired']]
    if not pairs:raise ValueError('NO_NEW_CAPTURE_PAIRS')
    planner,a=context(map_dir);recover=RouteReconstructor(planner)
    core=OccupancyMeasurements();records=[]
    geometry_reference=LaneGeometry({'route':dict(points=source_inputs['global_points_xyz'])},{'route'})
    for pair in pairs:
        stamp=pair['lidar_stamp_ns']//10**9+(pair['lidar_stamp_ns']%10**9)*1e-9
        entries=[]
        for value in pair['odometry_bracket']:
            msg=Odometry();set_message_fields(msg,value);entries.append((msg,monotonic()))
        ego,_,alignment=aligned_pose(entries,stamp)
        npc_list=pair['context']['npc']['npc_list']
        if len(npc_list)!=1:raise ValueError('NPC_CONTEXT_AMBIGUOUS')
        npc=npc_list[0];old=original['npc']
        if (math.dist(ego[:2],original['ego_map'][:2])>.001 or abs(ego[2]-original['ego_map'][2])>.001
                or npc['unique_id']!=old['unique_id']
                or math.dist([npc['position'][k] for k in 'xy'],[old['position'][k] for k in 'xy'])>.001
                or abs(math.radians(npc['heading']-old['heading']))>.001
                or max(abs(npc['size'][k]-old['size'][k]) for k in 'xy')>.001):
            raise ValueError('STATIONARY_GEOMETRY_CONTEXT_CHANGED_REGENERATION_REQUIRED')
        global_points=points(pair['context']['global'])
        recovered=recover.recover(global_points)
        if (recovered['status']!='EXACT_UNIQUE' or global_points!=source_inputs['global_points_xyz']
                or recovered['link_ids']!=source_inputs['selected_snapshot']['route_reconstruction']['link_ids']):
            raise ValueError('GLOBAL_ROUTE_IDENTITY_CHANGED')
        local=a.projector.extract(global_points,*ego[:2],horizon_m=20.,resample_spacing_m=2.)
        observed=points(pair['context']['local'])
        if np.shape(observed)!=np.shape(local['points']) or not np.allclose(observed,local['points'],atol=.05,rtol=0):
            raise ValueError('LOCAL_REFERENCE_CONTEXT_MISMATCH')
        if abs(local['progress_arc_m']-source_inputs['selected_snapshot']['route_progress_m'])>.001:
            raise ValueError('ROUTE_PROGRESS_CHANGED')
        tf=matrix(pair['tf']['base_link__lidar']);base=read_cloud(capture,pair)@tf[:3,:3].T+tf[:3,3]
        began=perf_counter();error=None;tracked={}
        try:tracked=core.process(base,ego,stamp,alignment,tf)
        except ValueError as exc:error=str(exc)
        if core.spatial_occupancy is None:raise ValueError('NO_CURRENT_SPATIAL_OCCUPANCY')
        records.append(dict(stamp_s=stamp,ego_map=ego,npc=npc,alignment=alignment,
            spatial_occupancy=dict(core.spatial_occupancy,tf_status='EXACT_STAMP',raw_payload_sha256=pair['lidar_layout']['sha256']),
            occupancy_ms=(perf_counter()-began)*1000,error=error,audit=core.audit,
            qualified_velocity_count=sum(t.get('velocity_valid') is True for t in tracked.get('tracks',[]))))
    row=records[-1];ego=row['ego_map'];npc=row['npc'];stamp=row['stamp_s']
    current=dict(points=source_inputs['global_points_xyz'],link_ids=source_inputs['selected_snapshot']['route_reconstruction']['link_ids'])
    source=current['link_ids'][source_inputs['selected_snapshot']['current_route_link_index']]
    seed=source_inputs['continuous_corridor']['target_link_ids'][0]
    target,corridor=explore(a,current,local,'left',seed)
    if (target is None or np.shape(target)!=np.shape(source_inputs['left_target_points'])
            or not np.allclose(target,source_inputs['left_target_points'],atol=.001,rtol=0)):
        raise ValueError('CURRENT_ADJACENT_GEOMETRY_CHANGED')
    obstacle=dict(center_xy_m=[npc['position'][k] for k in 'xy'],size_m=[npc['size'][k] for k in 'xy'],yaw_rad=math.radians(npc['heading']))
    measured=[];observations={};raw_checks={}
    for f in files:
        path=json.loads(f.read_text());key=f.stem
        result=measure_candidate(path,key,obstacle=obstacle)
        result.update(entry_parameter_m=float(f.stem[10:-1]),candidate_sha256=before[str(f)],
            original_generation_elapsed_ms=next(c['elapsed_ms'] for c in original['cases'] if c['entry_parameter_m']==float(f.stem[10:-1])),
            generation_rejections=[x.get('reason',x['status']) for x in path.get('attempts',[])])
        if result['status']=='GEOMETRY_VALID':
            if path.get('original_global_path_hash')!=path_hash(current['points']):raise ValueError('CACHED_PATH_ROUTE_HASH_CHANGED')
            return_projection=geometry_reference.project('route',result['return_to_route_xy'])
            result['return_context_verified']=(return_projection['distance']<=.03+1e-9 and
                abs(return_projection['station']-result['returned_global_station_m'])<=.05)
            checked=[];began=perf_counter()
            for record in records:
                sp=record['spatial_occupancy'];pose=record['ego_map'];cells=np.array(sp['occupied_voxels'],dtype=int).reshape(-1,3)
                fp=boxes(map_to_base(path['points_xyz'],pose),np.array(path['headings_rad'])-pose[2],
                         path['design_model']['vehicle'],path['metrics']['footprint_inflation_m'])
                phases=[];unique=set()
                for phase in path['phases']:
                    ids=intersect_voxels(cells,sp['voxel_size_m'],fp[phase['start_index']:phase['end_index']+1])
                    hit=cells[ids].tolist();unique.update(tuple(c) for c in hit)
                    phases.append(dict(name=phase['name'],cell_ids=hit))
                nb=dict(front_m=obstacle['size_m'][0]/2,rear_m=obstacle['size_m'][0]/2,left_m=obstacle['size_m'][1]/2,right_m=obstacle['size_m'][1]/2)
                npcbox=boxes(map_to_base([obstacle['center_xy_m']],pose),np.array([obstacle['yaw_rad']-pose[2]]),nb,0.)
                npcids=intersect_voxels(cells,sp['voxel_size_m'],npcbox)
                checked.append(dict(stamp_s=record['stamp_s'],phases=phases,unique_cell_ids=[list(v) for v in sorted(unique)],npc_region_cell_ids=cells[npcids].tolist()))
            result['latest_lidar_intersections']=checked[-1]
            result['spatial_all_scans_ms']=(perf_counter()-began)*1000
            raw_checks[key]=checked
            observations[key]=dict(stamp_s=stamp,context_valid=True,unique_intersection_count=len(checked[-1]['unique_cell_ids']),
                collision_status='UNKNOWN',coverage_status='UNKNOWN',actual_vehicle_shapes_verified=False,
                time_prediction_verified=False,stationary_vehicle_verified=False,time_basis='RECORDED_SNAPSHOT')
        measured.append(result)
    policies=[select_for_clearance(measured,value,now_s=stamp,context_valid=True,observations=observations) for value in (.4,.6,.8,1.)]
    preferred=select_for_clearance(measured,preferred_gap,now_s=stamp,context_valid=True,observations=observations)
    summary=dict(scope='IMMUTABLE_33_GEOMETRIES_NEW_LIDAR_CAPTURE_MODEL_CLEARANCE_TRIALS',
        original_source_stamp_s=original['source_stamp_s'],latest_source_stamp_s=stamp,
        manifest_sha256=hashlib.sha256((capture/'manifest.json').read_bytes()).hexdigest(),
        map_identity=map_fingerprint(map_dir),capture_counts=manifest['counts'],paired_scans=len(pairs),
        unique_point_payloads=len({r['spatial_occupancy']['raw_payload_sha256'] for r in records}),
        ego_map=ego,npc=npc,current_route_link_id=source,adjacent_corridor=corridor,
        measurements=measured,observations=observations,clearance_comparisons=policies,
        preferred_trial_clearance_m=preferred_gap,preferred=preferred,
        baseline_candidate_id='candidate_18.5m',original_geometry_source=candidates.as_posix(),
        actual_minimum_clearance_m=None,stop_required=True,execution_status='EXECUTION_NOT_AUTHORIZED')
    (output/'summary.json').write_text(json.dumps(summary,indent=2))
    (output/'spatial_checks.json').write_text(json.dumps(raw_checks,indent=2))
    (output/'current_records.json').write_text(json.dumps(records,indent=2))
    assert all(hashlib.sha256(Path(f).read_bytes()).hexdigest()==h for f,h in before.items())
    (output/'source_hashes.json').write_text(json.dumps(before,indent=2))
    print(json.dumps(dict(source_stamp_s=stamp,paired_scans=len(pairs),
        geometry_valid=sum(x['status']=='GEOMETRY_VALID' for x in measured),
        comparisons=[dict(target=p['target_model_clearance_m'],count=p['clearance_eligible_count'],
            comparison_eligible=p['comparison_eligible_count'],selected=p['selected_diagnostic_candidate_id']) for p in policies],
        preferred=preferred['selected_diagnostic_candidate_id']),indent=2))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('candidates','capture','output','map-dir'):parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--preferred-gap',type=float,required=True)
    a=parser.parse_args();assess(a.candidates,a.capture,a.output,a.map_dir,a.preferred_gap)


if __name__=='__main__':main()
