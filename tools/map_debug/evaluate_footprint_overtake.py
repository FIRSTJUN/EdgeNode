#!/usr/bin/env python3
"""Fresh-capture partial-lane-change assessment; no publishers or actuation."""
import argparse
from collections import Counter
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
from time import perf_counter
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(Path(__file__).resolve().parent),str(ROOT/'ros2_ws/src/edgenode_planning'),str(ROOT/'ros2_ws/src/edgenode_perception')]
from evaluate_current_direct_overtake import assess
from evaluate_offline_avoidance import context, ContinuousReference
from edgenode_planning.footprint_overtake import FootprintOvertakeDiagnosticGenerator
from edgenode_planning.avoidance_speed import constant_speed_metrics
from edgenode_planning.lane_policy import map_fingerprint
from edgenode_planning.avoidance_collision import AvoidanceCollisionValidator
from edgenode_planning.current_path_occupancy import map_to_base
from edgenode_planning.offline_avoidance import boxes
from edgenode_planning.spatial_occupancy import intersect_voxels
from edgenode_perception.lidar_visibility import in_sensor_view
from edgenode_perception.apf_simple_evidence import load_simple_evidence,runtime_evidence_errors


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('capture','output','map-dir','design'):parser.add_argument('--'+key,type=Path,required=True)
    args=parser.parse_args();out=args.output;out.mkdir(parents=True,exist_ok=True)
    assess(args.capture,out/'inputs',args.map_dir,args.design)
    current=json.loads((out/'inputs/summary.json').read_text());row=current['selected_snapshot']
    _,a=context(args.map_dir)
    route=dict(points=current['global_points_xyz'],link_ids=row['route_reconstruction']['link_ids'])
    pose=row['ego_map'];local=a.projector.extract(route['points'],*pose[:2],horizon_m=20.,resample_spacing_m=2.)
    npc=row['npc'];obstacle=dict(center_xy_m=[npc['position'][k] for k in 'xy'],size_m=[npc['size'][k] for k in 'xy'],
        yaw_rad=math.radians(npc['heading']),route_station_m=row['npc_path_station_m'],pass_clearance_m=current['design_model']['pass_clearance_m'])
    seed=current['continuous_corridor']['target_link_ids'][0]
    design=current['design_model'];original=copy.deepcopy([route,local,pose,obstacle,design])
    cases=[];passed=[]
    for entry in np.arange(10.,26.01,.5):
        d=copy.deepcopy(design);d['transition_lengths_m']=[float(entry)]
        generator=FootprintOvertakeDiagnosticGenerator(a,ContinuousReference,start_curvature_1pm=0.,fixed_return_length_m=28.)
        began=perf_counter()
        path=generator.generate(route,local,pose,row['current_route_link_id'],obstacle,d,
            continuous_seed=('left',seed),align_start=True)
        case=dict(entry_parameter_m=float(entry),return_parameter_m=28.,generation_status=path['generation_status'],
            reason=path['reason'],elapsed_ms=(perf_counter()-began)*1000,
            attempt_reasons=dict(Counter(x.get('reason',x['status']) for x in path['attempts'])),metrics=path.get('metrics'),
            rejected_metrics=generator.last_attempt_metrics if not path['points_xyz'] else None,
            model_minimum_rectangle_gap_m=path.get('model_minimum_rectangle_gap_m'),
            first_longitudinal_overlap=path.get('first_longitudinal_overlap'))
        cases.append(case)
        (out/f'candidate_{entry:g}m.json').write_text(json.dumps(path,indent=2))
        if path['points_xyz']:passed.append((path,case))
    assert [route,local,pose,obstacle,design]==original
    summary=dict(scope='NEW_MORAI_CAPTURE_TEST_MODEL_NOT_RUNTIME_COLLIDER_VALIDATION',
        source_manifest_sha256=hashlib.sha256((args.capture/'manifest.json').read_bytes()).hexdigest(),
        source_stamp_s=row['stamp_s'],ego_map=pose,npc=npc,npc_ahead_m=row['ahead_m'],
        baseline_paths=current['full_paths'],early_model_entry_available_m=current['model_entry_available_m'],
        cases=cases,successful_geometry_candidates=len(passed),actual_minimum_clearance_m=None,
        lane_change_permission='UNKNOWN',road_boundary_status='UNKNOWN',stationary_vehicle_status='UNKNOWN',
        collision_status='UNKNOWN',stop_required=True,execution_status='EXECUTION_NOT_AUTHORIZED')
    if passed:
        path,chosen=min(passed,key=lambda item:(item[0]['metrics']['maximum_curvature_1pm'],-item[0]['model_minimum_rectangle_gap_m']))
        (out/'selected_path.json').write_text(json.dumps(path,indent=2))
        summary.update(selected=chosen,phases=path['phases'],joins=path['joins'],
            lane_change_complete_xy=path['direct_entry_completed_xy'],npc_passing_xy=path['npc_passing_xy'],
            return_to_route_xy=path['points_xyz'][path['phases'][2]['end_index']][:2],
            returned_global_station_m=path['returned_global_station_m'],
            total_arc_m=path['phases'][-1]['path_end_arc_m'],
            model_minimum_rectangle_gap_m=path['model_minimum_rectangle_gap_m'])
        summary['speed_trials']=[]
        for speed in (2.,5.,10.):
            metrics=constant_speed_metrics(path['metrics'],design['vehicle']['wheelbase_m'],speed)
            summary['speed_trials'].append(dict(speed_kmh=speed,geometry_status=path['geometry_status'],
                lateral_acceleration_test_limit_mps2=1.5,
                within_test_lateral_acceleration=metrics['maximum_lateral_acceleration_mps2']<=1.5,
                actual_steering_and_jerk_limits='UNKNOWN',**metrics))
        spatial=[]
        records=json.loads((out/'inputs/records.json').read_text())
        for record in records:
            frame=record['spatial_occupancy'];ego=record['ego_map'];actor=record['npc']
            if math.dist(ego[:2],pose[:2])>.001 or abs(ego[2]-pose[2])>.001 or actor['unique_id']!=npc['unique_id']:
                continue
            q=map_to_base(path['points_xyz'],ego);heading=np.array(path['headings_rad'])-ego[2]
            fp=boxes(q,heading,design['vehicle'],path['metrics']['footprint_inflation_m'])
            cells=np.array(frame['occupied_voxels'],dtype=int).reshape(-1,3)
            phases=[]
            for phase in path['phases']:
                subset=fp[phase['start_index']:phase['end_index']+1]
                ids=intersect_voxels(cells,frame['voxel_size_m'],subset)
                phases.append(dict(name=phase['name'],cell_ids=cells[ids].tolist()))
            spatial.append(dict(stamp_s=record['stamp_s'],phases=phases,
                scope='FULL_PATH_TEST_FOOTPRINT_POSITIVE_OCCUPANCY_ONLY',collision_status='UNKNOWN'))
        summary['spatial_checks']=spatial
        validator=AvoidanceCollisionValidator(sensor_view=in_sensor_view,qualification_loader=load_simple_evidence,runtime_errors=runtime_evidence_errors)
        # No invented qualification, tracks, clock, receive age or time profile.
        identity=map_fingerprint(args.map_dir)['digest']
        packet=dict(map_hash=identity,stamp_s=row['stamp_s'],frame_id='map',tf_status='EXACT_STAMP',ego_map=pose,tracks=row.get('tracks',[]),odometry_alignment=row['alignment'])
        summary['strict_collision_validation']=validator.evaluate(path,packet,dict(scope='REAL_RECORD',map_hash=identity),row['stamp_s'])
        summary['strict_validation_clock_basis']='FROZEN_RECORDED_SNAPSHOT_NOT_CURRENT_INPUT_FRESHNESS'
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps({k:v for k,v in summary.items() if k not in ('cases','spatial_checks','baseline_paths')},indent=2))


if __name__=='__main__':main()
