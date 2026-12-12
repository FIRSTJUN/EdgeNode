#!/usr/bin/env python3
"""CLOSED stationary calibration scoring; Actor truth is POSTHOC only."""
import argparse,json,math
from pathlib import Path
import numpy as np
from shapely.geometry import Polygon
from shapely.ops import unary_union
from s4_failure_forensics import messages
from s4_live_trial_report import actor_box_polygon
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.lane_geometry import sample

def audit(directory,tag):
 output=directory/f'sensor-alignment-audit-{tag}.json';assert not output.exists();s=json.loads((directory/'summary.json').read_text());assert s.get('success') and s['rosbag_exit_code']==0 and s['runtime_files_unchanged']
 assert s['ego_motion_enabled_by_tool'] is False and s['sensor_mutation_by_tool'] is False and s['ego_relocation_by_tool'] is False
 truth=Polygon(actor_box_polygon(s['npc_state']['bounding_box'],s['grid_convergence_deg']));network=DijkstraPlanner('/workspace/local_data/kcity_mgeo');p,tangent=sample(network.links_by_id[s['placement']['native_link']]['points'],s['placement']['npc_station_m']);forward=np.array(tangent);left=np.array((-forward[1],forward[0]));center=np.array((truth.centroid.x,truth.centroid.y));truth_front=float((np.asarray(truth.exterior.coords)[:,:2]@forward).max())
 frames={'main':[],'rear':[]};diagnostics={'main':{},'rear':{}};start=s['record_start_ros_ns'];stop=s['record_stop_ros_ns']
 topics=('/perception/lidar_frame','/perception/rear_lidar_frame','/perception/lidar_diagnostics','/perception/rear_lidar_diagnostics')
 for topic,received,msg in messages(directory,topics,0,2**63-1):
  value=json.loads(msg.data);kind='rear' if '/rear_' in topic else 'main'
  if topic.endswith('_diagnostics'):
   diagnostics[kind][value['source_stamp_ns']]=value;continue
  status=value['status'];ns=status['source_stamp_ns']
  if type(ns)is not int or not start<=ns<=stop or not status['state'].startswith('READY_'):continue
  matches=[];points=value['points']
  for obj in value['objects']:
   pieces=[Polygon(points[i*8:i*8+8]) for i in obj['footprint_indices']]
   geom=unary_union(pieces)
   if geom.centroid.distance(truth)<=.35 and geom.intersects(truth.buffer(.35)):
    matches.extend(points[i*8:i*8+8] for i in obj['footprint_indices'])
  if matches:
   xy=np.array([v for part in matches for v in part]);along=xy@forward;across=xy@left
   frames[kind].append(dict(source_ns=ns,matched=True,observed_front_m=float(np.percentile(along,95)),observed_front_max_m=float(along.max()),lateral_min_m=float(across.min()),lateral_max_m=float(across.max()),source_frame_world_points=xy.tolist()))
  else:frames[kind].append(dict(source_ns=ns,matched=False))
 matched={k:[x for x in rows if x['matched']] for k,rows in frames.items()};pairs=[]
 for rear in matched['rear']:
  main=min(matched['main'],key=lambda row:abs(row['source_ns']-rear['source_ns']),default=None)
  if main is None or abs(main['source_ns']-rear['source_ns'])>150_000_000:continue
  diag=diagnostics['rear'].get(rear['source_ns'])
  if diag is None:continue
  yaw=diag['world_pose_xy_yaw'][2];legacy_projection_error=.431*float(np.array((math.cos(yaw),math.sin(yaw)))@forward)
  delta=rear['observed_front_m']-main['observed_front_m'];overlap=min(main['lateral_max_m'],rear['lateral_max_m'])-max(main['lateral_min_m'],rear['lateral_min_m'])
  pairs.append(dict(main_source_ns=main['source_ns'],rear_source_ns=rear['source_ns'],source_delta_s=abs(main['source_ns']-rear['source_ns'])/1e9,corrected_rear_minus_main_front_m=delta,legacy_x0_rear_minus_main_front_m=delta-legacy_projection_error,lateral_surface_overlap_m=overlap,rear_front_to_sdk_box_m=rear['observed_front_m']-truth_front,main_front_to_sdk_box_m=main['observed_front_m']-truth_front,rear_reported_offset_xy_m=diag['lidar_offset_xy_m']))
 def q(v):return np.percentile(v,[50,95,100]).tolist() if v else None
 result=dict(scope='POSTHOC_SAME_PAUSED_NPC_WORLD_SURFACE_REGISTRATION_NOT_DRIVING_PERMISSION',sensor_snapshot_sha256=s['sensor_snapshot_sha256'],implementation_sha256=s['implementation_sha256'],placement=s['placement'],original_ego_position_error_m=s['original_ego_position_error_m'],sources={k:dict(ready_frames=len(frames[k]),matched_frames=len(matched[k]),match_fraction=len(matched[k])/max(1,len(frames[k]))) for k in frames},paired_frames=len(pairs),absolute_corrected_front_difference_p50_p95_max_m=q([abs(x['corrected_rear_minus_main_front_m']) for x in pairs]),absolute_legacy_x0_front_difference_p50_p95_max_m=q([abs(x['legacy_x0_rear_minus_main_front_m']) for x in pairs]),minimum_lateral_surface_overlap_m=min((x['lateral_surface_overlap_m'] for x in pairs),default=None),required_front_agreement_p95_m=.15,notes=['The rectangular SDK box supports identity selection only; observed physical surface may lie inside that box.','Legacy x0 counterfactual changes coordinates only; no MORAI sensor was moved.'],pairs=pairs,frames=frames)
 result['success']=bool(len(pairs)>=30 and all(len(matched[k])>=30 and result['sources'][k]['match_fraction']>=.9 for k in frames) and result['absolute_corrected_front_difference_p50_p95_max_m'][1]<=.15 and result['minimum_lateral_surface_overlap_m']>.3 and all(abs(x['rear_reported_offset_xy_m'][0]-.431)<1e-9 and abs(x['rear_reported_offset_xy_m'][1])<1e-9 for x in pairs) and s['original_ego_position_error_m']<.05)
 output.write_text(json.dumps(result,indent=2));return result

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('trial',type=Path);p.add_argument('--tag',default='v1');a=p.parse_args();r=audit(a.trial,a.tag);print(json.dumps({k:v for k,v in r.items() if k not in ('pairs','frames')},indent=2));return 0 if r['success'] else 1
if __name__=='__main__':raise SystemExit(main())
