#!/usr/bin/env python3
"""Raw-return rays/voxel poses and prepared motion comparison. No ROS writes."""
import argparse,csv,hashlib,json,math
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'ros2_ws/src/edgenode_perception')]
from edgenode_perception.near_return_diagnostics import (RISK_CELLS,transform_points,voxel_corners,rays,
    first_mesh_hit,hypothesis_regions,compare_hypotheses,symmetric_residual,saved_collider_membership)


def tf_matrix(message):
    d=message['transform'];m=np.eye(4)
    quat=np.array([d['rotation'][k] for k in 'xyzw'])
    if not np.isfinite(quat).all() or abs(float(quat@quat)-1)>.01:raise ValueError('INVALID_TF_QUATERNION')
    m[:3,:3]=Rotation.from_quat(quat).as_matrix()
    m[:3,3]=[d['translation'][k] for k in 'xyz'];return m


def localization_agreement(pair,map_from_base):
    t=pair['lidar_stamp_ns'];a,b=pair['odometry_bracket'];ta,tb=pair['odometry_bracket_ns']
    if not ta<=t<=tb or tb-ta>100_000_000:raise ValueError('LOCALIZATION_BRACKET_INVALID')
    if any(v['header']['frame_id'].lstrip('/')!='map' or v['child_frame_id'].lstrip('/')!='base_link' for v in (a,b)):
        raise ValueError('LOCALIZATION_FRAME_MISMATCH')
    fraction=0. if ta==tb else (t-ta)/(tb-ta)
    positions=[np.array([v['pose']['pose']['position'][k] for k in 'xy']) for v in (a,b)]
    point=positions[0]+fraction*(positions[1]-positions[0])
    error=float(np.linalg.norm(point-map_from_base[:2,3]))
    if not np.isfinite(error) or error>.05:raise ValueError('LOCALIZATION_TF_NOT_SETTLED_WITHIN_EXISTING_5CM_ENVELOPE')
    return error


def read_pair(capture,pair):
    layout=pair['lidar_layout'];data=np.load(capture/(str(pair['lidar_stamp_ns'])+'.npz'),allow_pickle=False)['data']
    if hashlib.sha256(data.tobytes()).hexdigest()!=layout['sha256']:raise ValueError('RAW_SCAN_HASH_MISMATCH')
    codes={1:'i1',2:'u1',3:'i2',4:'u2',5:'i4',6:'u4',7:'f4',8:'f8'};endian='>' if layout['is_bigendian'] else '<'
    dtype=np.dtype(dict(names=[f['name'] for f in layout['fields']],formats=[endian+codes[f['datatype']] for f in layout['fields']],
        offsets=[f['offset'] for f in layout['fields']],itemsize=layout['point_step']))
    if any(f['count']!=1 for f in layout['fields']):raise ValueError('UNSUPPORTED_ARRAY_FIELD')
    values=np.ndarray((layout['height'],layout['width']),dtype=dtype,buffer=data,
        strides=(layout['row_step'],layout['point_step'])).reshape(-1)
    raw=np.c_[values['x'],values['y'],values['z']].astype(float)
    if not np.isfinite(raw).all():raise ValueError('RAW_SCAN_HAS_NONFINITE_POINTS')
    lb=tf_matrix(pair['tf']['base_link__lidar']);mb=tf_matrix(pair['tf']['map__base_link'])
    if pair.get('tf_status')!='EXACT_REQUESTED_TIMES':raise ValueError('EXACT_STAMP_TF_REQUIRED')
    for key,target,child in [('base_link__lidar','base_link','lidar'),('map__base_link','map','base_link')]:
        msg=pair['tf'][key]
        if msg['header']['frame_id'].lstrip('/')!=target or msg['child_frame_id'].lstrip('/')!=child:
            raise ValueError('TF_FRAME_ID_MISMATCH')
        stamp=msg['header']['stamp'];ns=stamp['sec']*10**9+stamp['nanosec']
        if ns!=pair['lidar_stamp_ns']:raise ValueError('TF_SOURCE_TIME_MISMATCH')
    localization_agreement(pair,mb)
    return raw,transform_points(raw,lb),lb,mb,values


def summarize(capture,output,mesh_dir=None):
    output.mkdir(parents=True,exist_ok=True)
    manifest=json.loads((capture/'manifest.json').read_text());pairs=[p for p in manifest['pairs'] if p['paired']]
    if not pairs:raise ValueError('NO_PAIRED_CAPTURE')
    records=[];point_rows=[];last=None
    for pair in pairs:
        raw,base,lb,mb,values=read_pair(capture,pair);bins=np.floor(base/.35).astype(int)
        map_points=transform_points(base,mb);stamp=pair['lidar_stamp_ns']/1e9
        all_selected=np.any(np.all(bins[:,None,:]==np.array(RISK_CELLS)[None,:,:],axis=2),axis=1)
        selected=np.flatnonzero(all_selected);ray=rays(base[selected],lb[:3,3])
        cells=[]
        for cell in RISK_CELLS:
            ids=np.flatnonzero(np.all(bins==cell,axis=1));v=base[ids];world=map_points[ids]
            center=(np.array(cell)+.5)*.35
            intensity=values['intensity'][ids].astype(float) if 'intensity' in values.dtype.names else np.array([])
            cells.append(dict(cell_id=list(cell),center_base_m=center.tolist(),center_map_tf_m=transform_points([center],mb)[0].tolist(),
                corners_base_m=voxel_corners(cell).tolist(),corners_map_tf_m=transform_points(voxel_corners(cell),mb).tolist(),
                point_count=len(ids),point_centroid_base_m=v.mean(0).tolist() if len(v) else None,
                point_centroid_map_tf_m=world.mean(0).tolist() if len(v) else None,
                raw_min_base_m=v.min(0).tolist() if len(v) else None,raw_max_base_m=v.max(0).tolist() if len(v) else None,
                intensity_min=float(intensity.min()) if len(intensity) else None,intensity_max=float(intensity.max()) if len(intensity) else None))
        for j,idx in enumerate(selected):
            point_rows.append(dict(stamp_ns=pair['lidar_stamp_ns'],raw_index=int(idx),voxel_id=','.join(map(str,bins[idx])),
                lidar_x=raw[idx,0],lidar_y=raw[idx,1],lidar_z=raw[idx,2],base_x=base[idx,0],base_y=base[idx,1],base_z=base[idx,2],
                map_tf_x=map_points[idx,0],map_tf_y=map_points[idx,1],map_tf_z=map_points[idx,2],
                origin_base_x=lb[0,3],origin_base_y=lb[1,3],origin_base_z=lb[2,3],
                direction_base_x=ray['direction'][j,0],direction_base_y=ray['direction'][j,1],direction_base_z=ray['direction'][j,2],
                range_m=ray['range_m'][j],azimuth_deg=math.degrees(ray['azimuth_rad'][j]),elevation_deg=math.degrees(ray['elevation_rad'][j]),
                intensity=float(values['intensity'][idx]) if 'intensity' in values.dtype.names else None))
        records.append(dict(stamp_s=stamp,raw_sha256=pair['lidar_layout']['sha256'],map_from_base=mb.tolist(),base_from_lidar=lb.tolist(),
            ray_origin_base_m=lb[:3,3].tolist(),ray_origin_map_tf_m=transform_points([lb[:3,3]],mb)[0].tolist(),cells=cells,
            localization_xy_tf_error_m=localization_agreement(pair,mb),ego_reported=pair['context']['ego'],npc_reported=pair['context']['npc']))
        last=(pair,base,lb,mb,base[selected],selected,ray)
    if point_rows:
        with (output/'raw_returns.csv').open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=point_rows[0].keys());writer.writeheader();writer.writerows(point_rows)
    first_pair=pairs[0];_,first_base,_,first_mb,_=read_pair(capture,first_pair)
    first_mask=np.any(np.all(np.floor(first_base/.35).astype(int)[:,None,:]==np.array(RISK_CELLS)[None,:,:],axis=2),axis=1)
    current_motion=compare_hypotheses(first_base[first_mask],last[4],first_mb,last[3],
        full_payload_unchanged=records[0]['raw_sha256']==records[-1]['raw_sha256'])
    summaries=[]
    for n,cell in enumerate(RISK_CELLS):
        entries=[r['cells'][n] for r in records if r['cells'][n]['point_count']]
        b=np.array([r['point_centroid_base_m'] for r in entries]);w=np.array([r['point_centroid_map_tf_m'] for r in entries])
        summaries.append(dict(cell_id=list(cell),observed_scans=len(entries),point_counts=[r['point_count'] for r in entries],
            maximum_base_centroid_change_m=float(np.linalg.norm(b-b[0],axis=1).max()) if len(b) else None,
            maximum_map_centroid_change_m=float(np.linalg.norm(w-w[0],axis=1).max()) if len(w) else None))
    result=dict(scope='RAW_RETURNS_NO_OBJECT_IDENTITY_OR_FILTER_QUALIFICATION',capture=capture.as_posix(),
        manifest_sha256=hashlib.sha256((capture/'manifest.json').read_bytes()).hexdigest(),scan_count=len(records),
        unique_raw_payloads=len({r['raw_sha256'] for r in records}),records=records,temporal_cells=summaries,
        motion_hypothesis_diagnostic=current_motion,intensity_units='UNQUALIFIED_RAW_SIMULATOR_CHANNEL',
        map_coordinates_basis='FULL_MAP_FROM_BASE_TF_AT_RAW_SCAN_TIME_NOT_MGEO_ALTITUDE',
        self_reflection_confirmed=False,fixed_object_confirmed=False,filter_change_allowed=False,
        stop_required=True,execution_status='EXECUTION_NOT_AUTHORIZED')
    if mesh_dir:
        saved=np.load(mesh_dir/'saved_sonata_mesh.npz',allow_pickle=False)
        metadata=json.loads((mesh_dir/'saved_mesh_metadata.json').read_text())
        # Saved enabled renderer union remains conditional, never runtime mesh proof.
        selected_mesh=saved['triangles'][saved['stored_enabled']];labels=saved['part_ids'][saved['stored_enabled']]
        mesh_reports=[]
        for label,offset in [('saved_root_equals_base',[0.,0.,0.]),('saved_centered_bounds_equals_base',[-1.3410429954528809,0.,0.])]:
            triangles=selected_mesh+offset
            measured=last[6]['range_m']
            distance,idx,near,near_idx=first_mesh_hit(last[2][:3,3],last[6]['direction'],triangles,target_ranges=measured)
            valid=np.isfinite(distance);residual=np.full(len(measured),np.nan);residual[valid]=measured[valid]-distance[valid]
            hits=[dict(raw_index=int(raw_id),measured_range_m=float(measured[j]),
                first_saved_mesh_range_m=float(distance[j]) if valid[j] else None,
                residual_m=float(residual[j]) if valid[j] else None,
                saved_mesh_part=metadata['parts'][int(labels[idx[j]])]['name'] if valid[j] else None,
                nearest_saved_surface_range_m=float(near[j]) if np.isfinite(near[j]) else None,
                nearest_surface_residual_m=float(measured[j]-near[j]) if np.isfinite(near[j]) else None,
                nearest_surface_part=metadata['parts'][int(labels[near_idx[j]])]['name'] if np.isfinite(near[j]) else None)
                for j,raw_id in enumerate(last[5])]
            mesh_reports.append(dict(frame_hypothesis=label,offset_m=offset,rays=len(hits),first_hit_count=int(valid.sum()),
                median_absolute_first_hit_residual_m=float(np.median(abs(residual[valid]))) if valid.any() else None,
                minimum_absolute_first_hit_residual_m=float(np.min(abs(residual[valid]))) if valid.any() else None,
                rays_within_1cm_trial=int(np.sum(abs(residual[valid])<=.01)),
                nearest_surface_median_absolute_residual_m=float(np.nanmedian(abs(measured-near))),
                nearest_surface_within_1cm_trial=int(np.sum(abs(measured-near)<=.01)),
                nearest_surface_warning='CLOSEST_SURFACE_IS_NOT_FIRST_HIT; MATERIAL/LAYER/RUNTIME_PARTICIPATION_UNKNOWN',runtime_model_or_renderer_state_verified=False,hits=hits))
        result['mesh_comparisons']=mesh_reports;result['mesh_source_metadata']=metadata
        result['saved_collider_membership']=[dict(frame_hypothesis=label,
            **saved_collider_membership(last[4],saved['collider_vertices'],saved['collider_offsets'],
                metadata['collider_parts'],offset))
            for label,offset in [('saved_root_equals_base',[0.,0.,0.]),
                ('saved_centered_bounds_equals_base',[-1.3410429954528809,0.,0.])]]
    np.savez_compressed(output/'last_patch.npz',base_points=last[4],map_from_base=last[3],base_from_lidar=last[2],all_base_points=last[1])
    (output/'summary.json').write_text(json.dumps(result,indent=2));return result


def compare_captures(before,after,output):
    output.mkdir(parents=True,exist_ok=True)
    ma=json.loads((before/'manifest.json').read_text());mb=json.loads((after/'manifest.json').read_text())
    a=[p for p in ma['pairs'] if p['paired']][-1];b=[p for p in mb['pairs'] if p['paired']][-1]
    if a['lidar_stamp_ns']>=b['lidar_stamp_ns']:raise ValueError('AFTER_CAPTURE_MUST_HAVE_NEWER_SOURCE_TIME')
    _,pa,la,wa,_=read_pair(before,a);_,pb,lb,wb,_=read_pair(after,b)
    if not np.allclose(la,lb,atol=1e-6,rtol=0):raise ValueError('SENSOR_MOUNT_CHANGED')
    def global_points(pair):
        return [[v['pose']['position'][k] for k in 'xyz'] for v in pair['context']['global']['poses']]
    if global_points(a)!=global_points(b):raise ValueError('GLOBAL_ROUTE_OR_MAP_CONTEXT_CHANGED')
    na=a['context']['npc']['npc_list'];nb=b['context']['npc']['npc_list']
    if len(na)!=1 or len(nb)!=1:raise ValueError('NPC_CONTEXT_AMBIGUOUS')
    na,nb=na[0],nb[0]
    if (na['unique_id']!=nb['unique_id'] or na['name']!=nb['name']
            or np.linalg.norm(np.array([na['position'][k]-nb['position'][k] for k in 'xyz']))>.01
            or abs(na['heading']-nb['heading'])>.1
            or max(abs(na['size'][k]-nb['size'][k]) for k in 'xyz')>.01):raise ValueError('NPC_SCENE_CHANGED')
    ids=np.any(np.all(np.floor(pa/.35).astype(int)[:,None,:]==np.array(RISK_CELLS)[None,:,:],axis=2),axis=1)
    union,body,fixed=hypothesis_regions(pb,wa,wb)
    result=compare_hypotheses(pa[ids],pb[union],wa,wb,
        full_payload_unchanged=a['lidar_layout']['sha256']==b['lidar_layout']['sha256'])
    result.update(before_source_stamp_ns=a['lidar_stamp_ns'],after_source_stamp_ns=b['lidar_stamp_ns'],
        after_union_points=int(union.sum()),after_body_region_points=int(body.sum()),after_fixed_region_points=int(fixed.sum()),
        association_warning='UNION_ROI_RETAINS_BOTH_PREDICTIONS; SAMPLING/OCCLUSION/MIXED_OBJECTS_CAN_BE_AMBIGUOUS')
    (output/'motion_comparison.json').write_text(json.dumps(result,indent=2));return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--capture',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--mesh-dir',type=Path);p.add_argument('--after',type=Path)
    args=p.parse_args()
    result=compare_captures(args.capture,args.after,args.output) if args.after else summarize(args.capture,args.output,args.mesh_dir)
    print(json.dumps({k:v for k,v in result.items() if k in ('scan_count','unique_raw_payloads','motion_hypothesis_diagnostic','temporal_cells','pattern_support','reason')},indent=2))


if __name__=='__main__':main()
