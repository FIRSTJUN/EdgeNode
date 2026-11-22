#!/usr/bin/env python3
"""Per-cell trace of existing ground support and 2-D occlusion candidates.

Read-only replay. A ray missing an observed partial box never proves free space.
"""
import argparse,csv,hashlib,json,math
from pathlib import Path
import numpy as np
from edgenode_planning.driving_path_safety import swept_footprints
from edgenode_perception.lane_occupancy import simple_observed_cells


def segment_box_hits(origin,ends,lower,upper):
    """Diagnostic segment/AABB intersection; boxes are NOT full object extents."""
    ends=np.asarray(ends,float).reshape(-1,3);origin=np.asarray(origin,float)
    lower=np.asarray(lower,float);upper=np.asarray(upper,float)
    direction=ends-origin;entry=np.zeros(len(ends));exit=np.ones(len(ends));eligible=np.ones(len(ends),bool)
    for axis in range(3):
        parallel=np.abs(direction[:,axis])<1e-12
        eligible &= ~parallel | ((origin[axis]>=lower[axis])&(origin[axis]<=upper[axis]))
        moving=~parallel
        first=(lower[axis]-origin[axis])/direction[moving,axis]
        last=(upper[axis]-origin[axis])/direction[moving,axis]
        entry[moving]=np.maximum(entry[moving],np.minimum(first,last))
        exit[moving]=np.minimum(exit[moving],np.maximum(first,last))
    return eligible&(entry<=exit)


def read_capture(directory):
    c=json.loads((directory/'selected.json').read_text());layout=c['raw_metadata']['layout']
    data=np.load(directory/'raw.npz',allow_pickle=False)['data']
    if hashlib.sha256(data.tobytes()).hexdigest()!=c['raw_metadata']['raw_sha256']:
        raise ValueError('RAW_HASH_MISMATCH')
    if c['raw_metadata']['raw_sha256']!=c['source']['spatial_occupancy']['raw_payload_sha256']:
        raise ValueError('RAW_OCCUPANCY_IDENTITY_MISMATCH')
    if any(f['datatype']!=7 or f['count']!=1 for f in layout['fields']):raise ValueError('UNSUPPORTED_RAW_LAYOUT')
    dtype=np.dtype(dict(names=[f['name'] for f in layout['fields']],
        formats=[('>' if layout['is_bigendian'] else '<')+'f4']*len(layout['fields']),
        offsets=[f['offset'] for f in layout['fields']],itemsize=layout['point_step']))
    values=np.ndarray((layout['height'],layout['width']),dtype=dtype,buffer=data,
        strides=(layout['row_step'],layout['point_step'])).reshape(-1)
    return c,np.c_[values['x'],values['y'],values['z']].astype(float)


def audit(capture,raw_points,body):
    p=capture['packet'];s=capture['source'];matrix=np.asarray(p['matrix_base_from_lidar'],float)
    base=np.asarray(raw_points,float)@matrix[:3,:3].T+matrix[:3,3]
    if not np.isfinite(base).all():raise ValueError('NONFINITE_RAW_SOURCE')
    plane=p['ground_plane'];normal=np.asarray(plane['normal']);residual=base@normal+plane['offset_m']
    ground=base[abs(residual)<=.10];ground_bins=np.floor(ground[:,:2]/.5).astype(int)
    model=dict(base_from_lidar=matrix.tolist())
    # A missing qualified sensor model stays missing: no invented FOV limits.
    if p.get('simple_visibility_model'):model['lidar_model']=p['simple_visibility_model']
    trace=simple_observed_cells(ground,p['objects_base'],model,plane,return_audit=True)
    default=simple_observed_cells(ground,p['objects_base'],model,plane)
    if default!=trace['observed_cells']:raise ValueError('TRACE_CHANGED_PRODUCTION_CELL_SELECTION')
    path,envelope=swept_footprints(s['local_points_xyz'],s['ego_map'],body);required=set()
    for rect in envelope:
        lo=np.floor(rect.min(axis=0)/.5).astype(int);hi=np.floor(rect.max(axis=0)/.5).astype(int)
        required.update((x,y) for x in range(lo[0],hi[0]+1) for y in range(lo[1],hi[1]+1))
    if len(required)>100000:raise ValueError('REQUIRED_CELL_BUDGET')
    supported=set(map(tuple,trace['support_cells']));observed=set(map(tuple,trace['observed_cells']))
    blocked={w['index']:set(map(tuple,w['blocked_support_cells'])) for w in trace['obstacle_wedges']}
    fov_rejected=set(map(tuple,trace['fov_rejected_cells']));origin=matrix[:3,3]
    stamp=p['stamp_s'];inputs=s['inputs'];age=capture['captured_ros_s']-stamp
    fresh=(0<=age<=.5 and all(0<=capture['captured_monotonic_s']-v['receipt_monotonic_s']<=.5
        and 0<=capture['captured_ros_s']-v['stamp_s']<=.5 and abs(v['stamp_s']-stamp)<=.1
        for k,v in inputs.items() if k in ('lidar','global','local')))
    tf_ok=p.get('tf_status')=='EXACT_STAMP' and len(s.get('tf',[]))==2 and all(t['requested_stamp_s']==stamp for t in s['tf'])
    rows=[]
    for cell in sorted(required):
        mask=np.all(ground_bins==cell,axis=1);ends=ground[mask];indices=[i for i,cells in blocked.items() if cell in cells]
        ray_details=[]
        for i in indices:
            obj=p['objects_base'][i];center=np.asarray(obj['center']);half=np.asarray(obj['size'])/2
            hit=segment_box_hits(origin,ends,center-half,center+half)
            ray_details.append(dict(obstacle_index=i,ground_returns=len(ends),observed_partial_box_hit_returns=int(hit.sum()),
                observed_partial_box_miss_returns=int((~hit).sum()),physical_occlusion_verified=False))
        reason=('SOURCE_TIME_INVALID' if not fresh else 'TF_INVALID' if not tf_ok
            else 'PATH_CONTEXT_INVALID' if s.get('spatial_context_aligned') is not True
            else 'NO_GROUND_RETURN' if len(ends)==0 else 'GROUND_SUPPORT_LT4' if len(ends)<4
            else 'MODEL_SHADOW_CANDIDATE' if indices else 'MODEL_FOV_REJECTED' if cell in fov_rejected
            else 'RETAINED_SUPPORT_UNQUALIFIED')
        rows.append(dict(source_stamp_s=stamp,raw_sha256=capture['raw_metadata']['raw_sha256'],cell_size_m=.5,cell_xy=list(cell),center_base_xy_m=[(cell[0]+.5)*.5,(cell[1]+.5)*.5],
            ground_count=len(ends),primary_reason=reason,model_blocker_indices=indices,ray_observed_bbox=ray_details,
            fov_status=('MODEL_FOV_CHECKED_NOT_INDEPENDENTLY_QUALIFIED' if trace['sensor_view_applied']
                else 'HAS_RETURN_SENSOR_LIMITS_UNKNOWN' if len(ends) else 'SENSOR_LIMITS_UNKNOWN'),
            tf_exact_requested=tf_ok,source_fresh_at_capture=fresh,physical_occlusion_status='UNKNOWN'))
    from collections import Counter
    counts=dict(Counter(r['primary_reason'] for r in rows))
    objects=[]
    for w in trace['obstacle_wedges']:
        index=w['index'];record=dict(w);record['required_supported_excluded']=len(required&blocked[index])
        record['required_newly_excluded']=len(required&set(map(tuple,w['newly_blocked_support_cells'])))
        record['half_angle_deg']=math.degrees(w['half_angle_rad'])
        tested=[r for r in rows if index in r['model_blocker_indices']]
        record['excluded_cells_with_all_ground_rays_missing_observed_box']=sum(
            next(x for x in r['ray_observed_bbox'] if x['obstacle_index']==index)['observed_partial_box_hit_returns']==0 for r in tested)
        objects.append(record)
    recorded=set(map(tuple,p['simple_observed_cells_base']))
    return dict(scope='CELL_AND_RAY_DIAGNOSTIC_ONLY_NOT_SAFETY_EVIDENCE',source_stamp_s=stamp,
        raw_sha256=capture['raw_metadata']['raw_sha256'],safety_producer=False,clearance_qualified=False,
        execution_status='EXECUTION_NOT_AUTHORIZED',required_cell_count=len(required),reason_counts=counts,
        support_required_count=len(required&supported),retained_required_count=len(required&observed),
        recorded_vs_recomputed_cells_identical=recorded==observed,
        production_vs_audit_mode_identical=default==trace['observed_cells'],
        qualified_fov_model_available=bool(p.get('simple_visibility_model')),
        ground_plane=plane,sensor_base_from_lidar=matrix.tolist(),objects=objects,cells=rows,
        required_cells=[list(c) for c in sorted(required)],observed_cells=trace['observed_cells'],
        original_occupied_voxels=s['spatial_occupied_voxels'],path_base_xy=path.tolist(),footprints_base=envelope.tolist(),
        partial_boxes_are_not_full_colliders=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--capture-dir',type=Path,required=True)
    parser.add_argument('--design',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    c,raw=read_capture(args.capture_dir);design=json.loads(args.design.read_text())
    if design.get('scope')!='OFFLINE_TEST_MODEL_NOT_ACTIVE_VEHICLE_APPROVAL':raise ValueError('EXPLICIT_TRIAL_MODEL_REQUIRED')
    result=audit(c,raw,design['vehicle']);args.output.mkdir(parents=True,exist_ok=True)
    (args.output/'cell_audit.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    with (args.output/'cells.csv').open('w') as f:
        fields=['source_stamp_s','raw_sha256','cell_size_m','cell_xy','center_base_xy_m','ground_count','primary_reason','model_blocker_indices','fov_status','tf_exact_requested','source_fresh_at_capture']
        writer=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');writer.writeheader();writer.writerows(result['cells'])
    print(json.dumps({k:v for k,v in result.items() if k not in ['cells','required_cells','observed_cells','objects','original_occupied_voxels','path_base_xy','footprints_base']},indent=2))
    for obj in result['objects']:print('obstacle',obj['index'],'distance',obj['sensor_center_distance_m'],'inflated_radius',obj['effective_radius_m'],'half_angle_deg',obj['half_angle_deg'],'required_excluded',obj['required_supported_excluded'],'all_measured_box_rays_miss_cells',obj['excluded_cells_with_all_ground_rays_missing_observed_box'])


if __name__=='__main__':main()
