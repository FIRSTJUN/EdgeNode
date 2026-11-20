#!/usr/bin/env python3
"""CLOSED fixed-sensor shared-surface audit; never a motion permission source."""
import sys,json,math,argparse
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from matplotlib.path import Path as PolyPath
sys.path.insert(0,'/workspace/tools')
from s4_failure_forensics import messages
from s4_live_trial_report import actor_box_polygon
from edgenode_perception.lidar_obstacle_node import pointcloud_xyz
from edgenode_perception.lidar_obstacles import gravity_ground_heights
from edgenode_dynamic_tracking.ego_history import EgoHistory
from edgenode_dynamic_overtake.fixed_sensor_calibration import sensor_profiles
parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('trial',type=Path);parser.add_argument('--tag',default='v1');args=parser.parse_args();directory=args.trial.resolve();output=directory/('shared-raw-3d-surface-audit-'+args.tag+'.json');assert not output.exists();s=json.loads((directory/'summary.json').read_text());assert s['success'];start=s['record_start_ros_ns']+1000000000;stop=s['record_stop_ros_ns'];polygon=np.array(actor_box_polygon(s['npc_state']['bounding_box'],s['grid_convergence_deg']));mask=PolyPath(polygon);att=[];poses=[];clouds={'main':[],'roof':[]};config=sensor_profiles()
for topic,received,msg in messages(directory,('/lidar/points','/lidar_rear/points','/Imu','/localization/odometry'),0,2**63-1):
 ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
 if topic=='/Imu':
  q=msg.orientation;norm=math.hypot(q.x,q.y,q.z,q.w);x,y,z,w=(v/norm for v in (q.x,q.y,q.z,q.w));att.append((ns,math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),math.asin(max(-1.,min(1.,2*(w*y-z*x))))))
 elif topic.endswith('/odometry'):
  p=msg.pose.pose;q=p.orientation;poses.append((ns,p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))))
 elif start<=ns<=stop:
  key='main' if topic=='/lidar/points' else 'roof'
  if ns not in [v[0] for v in clouds[key]]:clouds[key].append((ns,msg))
result={};points={};yaw_values=[];pairing=[]
for name,data in clouds.items():
 samples=[];meta=config[name]
 for ns,cloud in data:
  a=min(att,key=lambda x:abs(x[0]-ns));pose=min(poses,key=lambda x:abs(x[0]-ns));assert abs(a[0]-ns)<=50e6 and abs(pose[0]-ns)<=50e6
  assert cloud.header.frame_id==meta['expected_frame_id'];xyz=gravity_ground_heights(pointcloud_xyz(cloud),a[1],a[2]);c=math.cos(pose[3]);sn=math.sin(pose[3]);vx=xyz[:,0]+meta['offset_x_m'];vy=xyz[:,1]+meta['offset_y_m'];world=np.c_[pose[1]+c*vx-sn*vy,pose[2]+sn*vx+c*vy,xyz[:,2]+meta['offset_z_m']];world=world[np.isfinite(world).all(axis=1)];world=world[mask.contains_points(world[:,:2],radius=.5)&(world[:,2]>.11)&(world[:,2]<1.41)];samples.append(world);yaw_values.append(pose[3]);pairing.append(dict(sensor=name,source_ns=ns,imu_delta_s=abs(a[0]-ns)/1e9,pose_delta_s=abs(pose[0]-ns)/1e9,npc_returns=len(world)))
 xyz=np.concatenate(samples);_,indices=np.unique(np.round(xyz,4),axis=0,return_index=True);points[name]=xyz[indices];result[name]=dict(source_frames=len(data),measured_return_count=len(xyz),distinct_measured_points=len(indices),ego_relative_height_p05_p50_p95_m=np.percentile(xyz[:,2],[5,50,95]).tolist())
main=points['main'];rear=points['roof'];dist=cKDTree(rear).query(main)[0];yaw=float(np.mean(yaw_values));old=rear+np.array((-.431*math.cos(yaw),-.431*math.sin(yaw),2.2-1.078));legacy=cKDTree(old).query(main)[0]
result.update(scope='ACTUAL_STATIONARY_SPARSE_MAIN_TO_DENSE_REAR_COMMON_3D_SURFACE_NOT_FRONT_FACE_EQUIVALENCE',sensor_snapshot_sha256=s['sensor_snapshot_sha256'],main_to_rear_nearest_surface_p50_p95_max_m=np.percentile(dist,[50,95,100]).tolist(),legacy_d29_extrinsic_nearest_surface_p50_p95_max_m=np.percentile(legacy,[50,95,100]).tolist(),source_pairing=pairing,points={k:v.tolist() for k,v in points.items()});result.update(implementation_sha256=s['implementation_sha256'],required_common_surface_p95_m=.15,all_unique_recorded_sources_after_one_second_warmup=True,nominal_extrinsics=config,ego_relocation_by_tool=s['ego_relocation_by_tool'],sensor_mutation_by_tool=s['sensor_mutation_by_tool']);result['success']=bool(all(result[k]['source_frames']>=30 for k in ('main','roof')) and len(main)>=15 and len(rear)>=60 and result['main_to_rear_nearest_surface_p50_p95_max_m'][1]<=.15 and s['original_ego_position_error_m']<.05 and s['runtime_files_unchanged'] and s['ego_motion_enabled_by_tool'] is False and s['sensor_mutation_by_tool'] is False and s['ego_relocation_by_tool'] is False);output.write_text(json.dumps(result,indent=2));print(json.dumps({k:v for k,v in result.items() if k not in ('points','source_pairing')},indent=2));raise SystemExit(0 if result['success'] else 1)
