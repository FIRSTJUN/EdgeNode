"""Actual recorded-pose direct-entry trial; no runtime publishers."""
from collections import Counter
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
from time import perf_counter

import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent))
from evaluate_offline_avoidance import context, ContinuousReference
from edgenode_planning.direct_overtake import DirectEntryDiagnosticGenerator
from edgenode_planning.offline_avoidance import OfflineAvoidanceGenerator, boxes
from edgenode_planning.avoidance_speed import constant_speed_metrics
from edgenode_planning.current_path_occupancy import map_to_base
from edgenode_planning.spatial_occupancy import intersect_voxels

import argparse
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--root',type=Path,default=Path('/workspace'))
args=parser.parse_args()
root=args.root.resolve(); out=root/'local_data/direct_overtake'
out.mkdir(parents=True,exist_ok=True)
source=root/'local_data/obstacle_scenario_trials/current'
reports=[json.loads(line) for line in (source/'shadow.log').open() if line.startswith('{')]
row=next(r['source'] for r in reports if r['source'].get('shadow_npc') and r['source'].get('generation_reason'))
_,a=context(root/'local_data/kcity_mgeo')
r=dict(points=row['global_points_xyz'],link_ids=row['route_reconstruction']['link_ids'])
e=row['ego_map']; current=row['diagnostic_map_match']['link_id']
l=a.projector.extract(r['points'],*e[:2],horizon_m=20.,resample_spacing_m=2.)
npc=row['shadow_npc']; d=json.loads((root/'local_data/shadow_live_avoidance/design.json').read_text())
o=dict(center_xy_m=npc['center_xy_m'],size_m=npc['size_m'],yaw_rad=npc['yaw_rad'],route_station_m=npc['station_m'],pass_clearance_m=d['pass_clearance_m'])
protected=copy.deepcopy([r,l,e,o,d]); seed=('left','A219BS010401')
base=OfflineAvoidanceGenerator(a,ContinuousReference)
basepath=base.generate(r,l,e,current,o,d,continuous_seed=seed,align_start=True,
    speed_trial=dict(speed_kmh=10.,change_time_s=3.,test_model_lateral_accel_limit_mps2=1.5))
(out/'baseline.json').write_text(json.dumps(basepath,indent=2))
records=[]; paths={}
def run(length, k=0.):
    g=DirectEntryDiagnosticGenerator(a,ContinuousReference,start_curvature_1pm=k,fixed_return_length_m=28.)
    design=copy.deepcopy(d); design['transition_lengths_m']=[float(length)]
    started=perf_counter()
    p=g.generate(r,l,e,current,o,design,continuous_seed=seed,align_start=True)
    rec=dict(entry_parameter_m=length,return_parameter_m=28.,start_curvature_trial_1pm=k,
        status=p['generation_status'],reason=p['reason'],elapsed_ms=(perf_counter()-started)*1000,
        attempt_reasons=dict(Counter(x.get('reason',x['status']) for x in p['attempts'])),
        rejected_metrics=g.last_attempt_metrics if not p['points_xyz'] else None,
        metrics=p.get('metrics'),phases=p.get('phases'),entry_end_xy=p.get('direct_entry_completed_xy'),
        entry_end_route_station_m=p.get('direct_entry_completed_route_station_m'),
        returned_global_station_m=p.get('returned_global_station_m'))
    if p['points_xyz']:
        rec['speed_trials']=[dict(speed_kmh=s,**constant_speed_metrics(p['metrics'],d['vehicle']['wheelbase_m'],s)) for s in (2.,5.,10.)]
    records.append(rec); paths[(length,k)]=p
    return p
for length in np.arange(2.,20.51,.25).tolist():
    run(length)
passing=[x['entry_parameter_m'] for x in records if x['status']=='PATH_GENERATED']
if passing:
    upper=min(passing); lower=max(x['entry_parameter_m'] for x in records if x['entry_parameter_m']<upper and x['status']!='PATH_GENERATED')
    while upper-lower>.025:
        mid=(upper+lower)/2
        p=run(mid)
        if p['points_xyz']:upper=mid
        else:lower=mid
    minimum_bracket=[lower,upper]
    chosen=min((x for x in records if x['status']=='PATH_GENERATED'),key=lambda x:x['entry_parameter_m'])
    minimum_path=paths[(chosen['entry_parameter_m'],0.)]
    (out/'minimum_path.json').write_text(json.dumps(minimum_path,indent=2))
    selected=paths[(12.5,0.)]
    primary=next(x for x in records if x['entry_parameter_m']==12.5 and x['start_curvature_trial_1pm']==0.)
    (out/'selected_path.json').write_text(json.dumps(selected,indent=2))
    # Starting curvature is unmeasured. Sensitivity trials are not telemetry.
    for k in (-.02,.02):
        run(chosen['entry_parameter_m'],k)
        run(12.5,k)
else:
    minimum_bracket=None; selected=None; chosen=None; primary=None
packets=[json.loads(line) for line in (source/'occupancy.log').open() if line.startswith('{')]
scan=row['inputs']['lidar']['stamp_s']
packet=next((p for p in packets if p.get('spatial_occupancy',{}).get('stamp_s')==scan),None)
occupancy=[]
if selected and packet:
    spatial=packet['spatial_occupancy']
    assert spatial['tf_status']=='EXACT_STAMP' and spatial['frame_id']=='base_link'
    assert packet['frame_id']=='map' and packet['tf_status']=='EXACT_STAMP'
    assert np.allclose(packet['ego_map'],e,atol=.05,rtol=0)
    cells=np.asarray(spatial['occupied_voxels'],dtype=int).reshape(-1,3)
    footprints=boxes(map_to_base(selected['points_xyz'],e),np.asarray(selected['headings_rad'])-e[2],d['vehicle'],selected['metrics']['footprint_inflation_m'])
    for phase in selected['phases']:
        idx=intersect_voxels(cells,spatial['voxel_size_m'],footprints[phase['start_index']:phase['end_index']+1])
        occupancy.append(dict(phase=phase['name'],cell_ids=cells[idx].tolist()))
    (out/'spatial_source.json').write_text(json.dumps(dict(stamp_s=scan,ego_map=e,spatial_occupancy=spatial),indent=2))
raw=npc['station_m']-l['progress_arc_m']; body=d['vehicle']
radius=math.hypot(body['front_m'],body['left_m']); nr=math.hypot(*npc['size_m'])/2
# Model directional extent in route tangent, distinct from a verified collider.
yaw=l.get('heading_rad',math.radians(row['diagnostic_map_match']['link_heading']))
angle=npc['yaw_rad']-yaw
npc_long=abs(math.cos(angle))*npc['size_m'][0]/2+abs(math.sin(angle))*npc['size_m'][1]/2
summary=dict(scope='RECORDED_REAL_POSE_UNVERIFIED_START_CURVATURE_TRIAL',source_stamp_s=scan,ego_map=e,
    original_link_ids=r['link_ids'],adjacent_link_ids=['A219BS010401','A219BS010403','A219BS010468'],npc=npc,
    breakdown=dict(anchor_distance_m=raw,test_ego_front_m=body['front_m'],test_ego_rear_m=body['rear_m'],test_ego_half_width_m=body['left_m'],
        ego_circumradius_m=radius,npc_half_length_m=npc['size_m'][0]/2,npc_half_width_m=npc['size_m'][1]/2,
        npc_circumradius_m=nr,clearance_m=d['pass_clearance_m'],guard_m=radius+nr+d['pass_clearance_m'],
        raw_start_connector_m=8.,old_entry_available_m=raw-radius-nr-d['pass_clearance_m']-8.,
        direct_entry_available_m=raw-radius-nr-d['pass_clearance_m'],npc_directional_rear_projection_trial_m=npc_long,
        tracking_margin_m=d['tracking_margin_m'],tail_m=d['tail_m']),
    baseline_status=basepath['generation_status'],baseline_alignment=basepath.get('start_alignment'),
    minimum_passing_search_bracket_m=minimum_bracket,minimum_candidate=chosen,selected=primary,records=records,
    source_pair_found=packet is not None,spatial_comparison=occupancy,
    collision_status='UNKNOWN',actual_minimum_obstacle_clearance_m=None,
    stop_required=True,execution_status='EXECUTION_NOT_AUTHORIZED',start_steering_status='UNKNOWN',
    coverage_status='UNKNOWN',lane_change_permission='UNKNOWN')
assert protected==[r,l,e,o,d]
(out/'summary.json').write_text(json.dumps(summary,indent=2))
print(json.dumps({k:summary[k] for k in ['breakdown','minimum_passing_search_bracket_m','selected','spatial_comparison']},indent=2))
