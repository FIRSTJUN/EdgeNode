#!/usr/bin/env python3
"""Read-only direct-entry assessment from an explicitly supplied NEW MORAI capture.

No old obstacle/occupancy result is read. Entry-only components beyond the
available distance are counterfactual diagnostics, never full-path candidates.
"""
import argparse
from collections import Counter
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
from time import perf_counter, monotonic
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'ros2_ws/src/edgenode_planning'),str(ROOT/'ros2_ws/src/edgenode_perception'),str(ROOT/'tools/perception'),str(Path(__file__).resolve().parent)]
from evaluate_offline_avoidance import context, ContinuousReference
from review_optical_candidates import read_cloud, matrix
from edgenode_planning.direct_overtake import DirectEntryDiagnosticGenerator
from edgenode_planning.offline_avoidance import Reference, slice_xyz, quintic, curvature, boxes
from edgenode_planning.apf_path_selection import path_geometry, path_hash
from edgenode_planning.route_reconstruction import RouteReconstructor
from edgenode_planning.lane_geometry import LaneGeometry
from edgenode_planning.continuous_adjacent import explore
from edgenode_planning.avoidance_speed import constant_speed_metrics
from edgenode_planning.current_path_occupancy import map_to_base
from edgenode_planning.spatial_occupancy import intersect_voxels
from edgenode_perception.lane_occupancy import OccupancyMeasurements
from edgenode_perception.occupancy_tracking import aligned_pose
from nav_msgs.msg import Odometry
from rosidl_runtime_py.set_message import set_message_fields


def points(message):
    return [[p['pose']['position'][k] for k in 'xyz'] for p in message['poses']]


def entry_component(source, target, geometry, ego, length, wheelbase, start_curvature=0.):
    """Same quintic ENTRY geometry in isolation, without obstacle clearance claim."""
    if (not isinstance(length,(int,float)) or not math.isfinite(length) or not 1 < length <= source.length
            or len(ego)!=3 or not np.isfinite(ego).all() or not math.isfinite(wheelbase) or wheelbase<=0):
        raise ValueError('ENTRY_COMPONENT_INPUT_OUTSIDE_BOUNDED_REFERENCE')
    point=source.eval([length])[0]
    end_station=geometry.project('target',point)['station']
    end=target.parameter(end_station)
    v=np.array([math.cos(ego[2]),math.sin(ego[2])]); n=np.array([-v[1],v[0]])
    curve=quintic([np.array(ego[:2]),v,start_curvature*n],target.jet(end),length)
    grid=np.linspace(0,length,math.ceil(length/.025)+1)
    q=curve(grid); first=curve(grid,nu=1); second=curve(grid,nu=2)
    k=curvature(first,second); ds=np.linalg.norm(np.diff(q,axis=0),axis=1)
    rate=float(np.max(abs(np.diff(k)/ds))); steering=float(np.max(abs(np.diff(np.arctan(wheelbase*k))/ds)))
    metrics=dict(maximum_curvature_1pm=float(np.max(abs(k))), maximum_curvature_gradient_1pm2=rate,
        maximum_steering_gradient_rad_per_m=steering,maximum_curvature_jump_1pm=float(np.max(abs(np.diff(k)))),
        measurement_scope='PARAMETRIC_DERIVATIVES_SAMPLED_0.025M_PLUS_EXISTING_GUARD',
        entry_arc_m=float(ds.sum()), entry_end_xy=q[-1].tolist(), route_progress_m=float(source.raw(length)))
    reason=None
    try:
        _,sampled=path_geometry(q.tolist());metrics['maximum_curvature_1pm']=max(sampled,metrics['maximum_curvature_1pm'])
        if metrics['maximum_curvature_1pm']>.125:raise ValueError('DESIGN_MINIMUM_TURN_RADIUS_OR_EXISTING_CURVATURE_LIMIT')
        if rate>.4 or steering>.3 or metrics['maximum_curvature_jump_1pm']>.04:
            raise ValueError('EXISTING_CURVATURE_OR_STEERING_GRADIENT_LIMIT')
    except ValueError as exc:reason=str(exc)
    return dict(scope='ENTRY_COMPONENT_ONLY_NOT_AN_ADMISSIBLE_OVERTAKE_PATH',length_parameter_m=length,
        status='ENTRY_GEOMETRY_PASS' if reason is None else 'REJECTED',reason=reason,metrics=metrics),q


def assess(capture,output,map_dir,design_path):
    output.mkdir(parents=True,exist_ok=True)
    manifest=json.loads((capture/'manifest.json').read_text())
    pairs=[p for p in manifest['pairs'] if p['paired']]
    if not pairs:raise ValueError('NO_FRESH_CAPTURE_PAIRS')
    planner,a=context(map_dir)
    reconstructor=RouteReconstructor(planner)
    core=OccupancyMeasurements()
    records=[]; snapshots=[]
    for pair in pairs:
        stamp=pair['lidar_stamp_ns']//10**9+(pair['lidar_stamp_ns']%10**9)*1e-9
        entries=[]
        for value in pair['odometry_bracket']:
            msg=Odometry();set_message_fields(msg,value);entries.append((msg,monotonic()))
        ego,_,alignment=aligned_pose(entries,stamp)
        transform=matrix(pair['tf']['base_link__lidar'])
        raw=read_cloud(capture,pair); base=raw@transform[:3,:3].T+transform[:3,3]
        began=perf_counter(); error=None; packet={}
        try:packet=core.process(base,ego,stamp,alignment,transform)
        except ValueError as exc:error=str(exc)
        occupancy_ms=(perf_counter()-began)*1000
        spatial=core.spatial_occupancy
        if spatial is None:raise ValueError('NO_CURRENT_SPATIAL_OCCUPANCY:'+str(error))
        spatial=dict(spatial,tf_status='EXACT_STAMP',raw_payload_sha256=pair['lidar_layout']['sha256'])
        actors=pair['context']['npc']['npc_list']
        if len(actors)!=1:raise ValueError('CURRENT_NPC_IDENTITY_AMBIGUOUS')
        route_points=points(pair['context']['global'])
        route_result=reconstructor.recover(route_points)
        if route_result['status']!='EXACT_UNIQUE':raise ValueError('CURRENT_ORDERED_ROUTE_UNKNOWN')
        local=a.projector.extract(route_points,*ego[:2],horizon_m=20.,resample_spacing_m=2.)
        observed=points(pair['context']['local'])
        if local is None or np.shape(observed)!=np.shape(local['points']) or not np.allclose(observed,local['points'],atol=.05,rtol=0):
            raise ValueError('CURRENT_LOCAL_PATH_MISMATCH')
        route=dict(points=route_points,link_ids=route_result['link_ids'])
        owner,error_owner=a._route_owner(route,local)
        match=a.matcher.match(*ego[:2],math.degrees(ego[2]))
        if error_owner or not match or owner[0]!=match['link_id']:raise ValueError('CURRENT_ROUTE_MATCH_OCCURRENCE_UNKNOWN')
        reference=LaneGeometry({'route':dict(points=route_points)},{'route'})
        actor=actors[0]; center=[actor['position'][k] for k in 'xy']
        npc_station=reference.project('route',center)
        record=dict(stamp_s=stamp,ego_map=ego,alignment=alignment,raw_map_match=match,
            current_route_link_id=owner[0],current_route_link_index=owner[1],
            route_progress_m=local['progress_arc_m'],route_segment_index=local['progress_segment_index'],
            route_reconstruction=route_result,npc=actor,npc_path_station_m=npc_station['station'],
            npc_path_lateral_distance_m=npc_station['distance'],ahead_m=npc_station['station']-local['progress_arc_m'],
            sensor_skew_ms={k:v['skew_ns']/1e6 for k,v in pair['inputs'].items()},
            occupancy_error=error,occupancy_ms=occupancy_ms,input_and_map_context_ms=(perf_counter()-began)*1000,
            spatial_occupancy=spatial,tracks=packet.get('tracks',[]),track_count=len(packet.get('tracks',[])),
            qualified_velocity_count=sum(t.get('velocity_valid') is True for t in packet.get('tracks',[])),
            audit=core.audit)
        records.append(record);snapshots.append((route,local,ego,actor,owner,record))
    route,local,ego,npc,owner,row=snapshots[-1]
    design=json.loads(design_path.read_text()); protected=copy.deepcopy((route,local,ego,npc,design))
    candidates=a.geometry.local(owner[0],ego[:2])
    seed=a.links[owner[0]].get('left_lane_change_dst_link_idx') or candidates['neighbors'].get('left')
    if not seed:raise ValueError('CURRENT_LEFT_CANDIDATE_MISSING')
    target_points,corridor=explore(a,route,local,'left',seed)
    if target_points is None:raise ValueError('CURRENT_CONTINUOUS_CORRIDOR_UNKNOWN:'+corridor['reason'])
    body=design['vehicle']; guard=math.hypot(max(body['front_m'],body['rear_m']),max(body['left_m'],body['right_m']))+math.hypot(npc['size']['x'],npc['size']['y'])/2+design['pass_clearance_m']
    available=row['ahead_m']-guard
    obstacle=dict(center_xy_m=[npc['position'][k] for k in 'xy'],size_m=[npc['size'][k] for k in 'xy'],
        yaw_rad=math.radians(npc['heading']),route_station_m=row['npc_path_station_m'],pass_clearance_m=design['pass_clearance_m'])
    full=[]
    for speed in (2.,5.,10.):
        g=DirectEntryDiagnosticGenerator(a,ContinuousReference,start_curvature_1pm=0.,fixed_return_length_m=28.)
        d=copy.deepcopy(design)
        if available>1:d['transition_lengths_m']=sorted(set(d['transition_lengths_m']+[available]))
        began=perf_counter()
        path=g.generate(route,local,ego,owner[0],obstacle,d,continuous_seed=('left',seed),align_start=True,
            speed_trial=dict(speed_kmh=speed,change_time_s=3.,test_model_lateral_accel_limit_mps2=1.5,processing_budget_s=.8))
        (output/f'full_path_{speed:g}kmh.json').write_text(json.dumps(path,indent=2))
        full.append(dict(speed_kmh=speed,generation_status=path['generation_status'],reason=path['reason'],
            elapsed_ms=(perf_counter()-began)*1000,attempt_reasons=dict(Counter(x.get('reason',x['status']) for x in path['attempts'])),
            metrics=path.get('metrics'),phases=path.get('phases')))
    # Recompute necessary ENTRY geometry in the NEW scene, with its own source clipping.
    horizon=row['ahead_m']+guard+28.+design['tail_m']
    source=Reference(slice_xyz(route['points'],local['progress_arc_m'],local['progress_arc_m']+horizon),ContinuousReference)
    tg=LaneGeometry({'target':dict(points=target_points)},{'target'})
    at=tg.project('target',ego[:2])['station'];offset=max(0.,at-10.)
    last=min(tg.curves['target'][1][-1],at+horizon+10.)
    target=Reference(slice_xyz(target_points,offset,last),ContinuousReference)
    # Target parameter conversion above requires the same trimmed origin used by the full generator.
    if offset!=0:raise ValueError('ENTRY_COMPONENT_OFFSET_REQUIRES_EXPLICIT_PARAMETER_ADJUSTMENT')
    entry_records=[]; components={}
    for length in sorted(set(np.arange(2.,24.001,.25).tolist()+[available])):
        rec,q=entry_component(source,target,tg,ego,length,body['wheelbase_m'])
        entry_records.append(rec);components[length]=q
    passes=[r for r in entry_records if r['status']=='ENTRY_GEOMETRY_PASS']
    minimum=min(passes,key=lambda r:r['length_parameter_m']) if passes else None
    bracket=None
    if minimum:
        upper=minimum['length_parameter_m'];lower=max(r['length_parameter_m'] for r in entry_records if r['length_parameter_m']<upper and r['status']=='REJECTED')
        while upper-lower>.025:
            mid=(upper+lower)/2;rec,q=entry_component(source,target,tg,ego,mid,body['wheelbase_m'])
            entry_records.append(rec);components[mid]=q
            if rec['status']=='ENTRY_GEOMETRY_PASS':upper=mid;minimum=rec
            else:lower=mid
        bracket=[lower,upper]
    # Test actual spatial occupancy against failed available-space ENTRY component.
    # This is not an executable full path; pass/return checks stay NOT_GENERATED.
    q=components[available]; h=np.unwrap(np.arctan2(np.gradient(q,axis=0)[:,1],np.gradient(q,axis=0)[:,0]))
    ds=np.linalg.norm(np.diff(q,axis=0),axis=1)
    radius=math.hypot(body['front_m'],body['left_m'])
    inflation=design['tracking_margin_m']+float(ds.max())+radius*float(np.abs(np.diff(h)).max())
    footprint=boxes(map_to_base(q,ego),h-ego[2],body,inflation)
    spatial_checks=[]
    for (_,_,pose,actor,_,r) in snapshots:
        if (math.dist(pose[:2],ego[:2])>.001 or abs(pose[2]-ego[2])>.001 or actor['unique_id']!=npc['unique_id']
            or math.dist([actor['position'][k] for k in 'xy'],obstacle['center_xy_m'])>.001):continue
        spatial=r['spatial_occupancy'];cells=np.array(spatial['occupied_voxels'],dtype=int).reshape(-1,3)
        actual_fp=boxes(map_to_base(q,pose),h-pose[2],body,inflation)
        ids=intersect_voxels(cells,spatial['voxel_size_m'],actual_fp)
        npcbase=map_to_base([obstacle['center_xy_m']],pose)
        nb=dict(front_m=obstacle['size_m'][0]/2,rear_m=obstacle['size_m'][0]/2,left_m=obstacle['size_m'][1]/2,right_m=obstacle['size_m'][1]/2)
        npcbox=boxes(npcbase,np.array([obstacle['yaw_rad']-pose[2]]),nb,0.)
        npcids=intersect_voxels(cells,spatial['voxel_size_m'],npcbox)
        spatial_checks.append(dict(stamp_s=r['stamp_s'],failed_entry_cell_ids=cells[ids].tolist(),
            npc_region_cell_ids=cells[npcids].tolist(),scope='FAILED_ENTRY_COMPONENT_ONLY',collision_status='UNKNOWN'))
    fwd=np.array([math.cos(ego[2]),math.sin(ego[2])]);rel=np.array(obstacle['center_xy_m'])-ego[:2]
    relative_angle=obstacle['yaw_rad']-ego[2]
    npc_rear=abs(math.cos(relative_angle))*obstacle['size_m'][0]/2+abs(math.sin(relative_angle))*obstacle['size_m'][1]/2
    np.savez_compressed(output/'entry_components.npz',available_xy=q,minimum_xy=components[minimum['length_parameter_m']] if minimum else np.empty((0,2)),footprints_map=boxes(q,h,body,inflation))
    (output/'records.json').write_text(json.dumps(records,indent=2))
    summary=dict(scope='NEW_CAPTURE_CURRENT_MORAI_POSITION_NOT_OLD_REPLAY',manifest_sha256=hashlib.sha256((capture/'manifest.json').read_bytes()).hexdigest(),
        capture_counts=manifest['counts'],paired_count=len(pairs),start_stamp_s=records[0]['stamp_s'],end_stamp_s=row['stamp_s'],
        selected_snapshot=row,global_points_xyz=route['points'],local_points_xyz=points(pairs[-1]['context']['local']),
        left_target_points=target_points,continuous_corridor=corridor,
        design_sha256=hashlib.sha256(design_path.read_bytes()).hexdigest(),design_model=design,
        model_guard_m=guard,model_entry_available_m=available,actual_entry_available_m=None,
        model_bumper_gap_along_ego_heading_m=float(rel@fwd)-body['front_m']-npc_rear,
        actual_bumper_gap_m=None,full_paths=full,entry_records=entry_records,
        necessary_entry_bracket_m=bracket,necessary_entry_component=minimum,
        model_entry_shortfall_m=max(0.,minimum['metrics']['route_progress_m']-available) if minimum else None,
        current_available_entry=next(r for r in entry_records if r['length_parameter_m']==available),
        speed_metrics_at_available_entry=[dict(speed_kmh=s,**constant_speed_metrics(next(r for r in entry_records if r['length_parameter_m']==available)['metrics'],body['wheelbase_m'],s)) for s in (2.,5.,10.)],
        spatial_checks=spatial_checks,full_path_collision_status='UNKNOWN_NOT_GENERATED',
        actual_minimum_npc_clearance_m=None,return_to_route_status='NO_FULL_PATH_GENERATED',
        actual_stationary_vehicle_status='UNKNOWN',stop_required=True,execution_status='EXECUTION_NOT_AUTHORIZED')
    assert protected==(route,local,ego,npc,design)
    (output/'summary.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps({k:summary[k] for k in ['paired_count','end_stamp_s','model_guard_m','model_entry_available_m',
        'model_bumper_gap_along_ego_heading_m','necessary_entry_bracket_m','model_entry_shortfall_m','full_paths','current_available_entry']},indent=2))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--map-dir',required=True,type=Path)
    parser.add_argument('--design',required=True,type=Path)
    args=parser.parse_args();assess(args.capture,args.output,args.map_dir,args.design)


if __name__=='__main__':main()
