#!/usr/bin/env python3
"""Record a shared stationary NPC with fixed sensors; NEVER enable Ego motion.

Actor API is used only to place/remove this tool's paused NPC and to save truth
for later independent scoring. Sensor settings and Ego transform are untouched.
"""
import argparse,hashlib,json,math,os,signal,subprocess,sys,time
from pathlib import Path
sys.path[:0]=['/workspace/tools','/tmp','/tmp/edgenode_morai_grpc']
from edgenode_morai_grpc_client import call
from morai_drive import Monitor,rclpy
from std_msgs.msg import Float32,String
from rclpy.qos import qos_profile_sensor_data
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.lane_geometry import PolylineIndex,sample
from edgenode_dynamic_overtake.fixed_sensor_calibration import SNAPSHOT,SNAPSHOT_SHA256
from edgenode_dynamic_overtake.provenance import implementation_sha256,manifest
from s4_live_trial_report import actor_box_polygon
from shapely.geometry import Polygon

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--relative-station-m',type=float,required=True);p.add_argument('--seconds',type=float,default=12.);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 assert not a.output.exists() and a.seconds>=10. and 10.<=abs(a.relative_station_m)<=40.;a.output.mkdir()
 assert hashlib.sha256(SNAPSHOT.read_bytes()).hexdigest()==SNAPSHOT_SHA256
 rclpy.init();n=Monitor(reliable_supervision=True)
 for topic,kind in [('/localization/grid_convergence_deg',Float32),('/planning/phase_d_runtime',String),('/dynamic_tracking/tracks',String)]:n.create_subscription(kind,topic,lambda m,t=topic:n.receive(t,m),qos_profile_sensor_data)
 summary=dict(scope='STATIONARY_EXTRINSIC_DATA_COLLECTION_NOT_DRIVING_QUALIFICATION',argv=sys.argv,sensor_snapshot_sha256=SNAPSHOT_SHA256,implementation_sha256=implementation_sha256(),files_before=manifest(),ego_motion_enabled_by_tool=False,sensor_mutation_by_tool=False,ego_relocation_by_tool=False);rows=[];actor=None;bag=None;log=None;code=1
 try:
  n.spin(3.);assert n.stop() and n.parameters()['enable_drive'] is False and n.count_publishers('/ctrl_cmd')==1
  runtime=n.values['/planning/phase_d_runtime'];assert runtime['implementation_sha256']==implementation_sha256()
  assert runtime['rear_sensing']['fixed_sensor_snapshot_sha256']==SNAPSHOT_SHA256 and not runtime['rear_sensing']['fixed_sensor_faults']
  summary['initial_runtime']=n.snapshot();summary['parameters']=n.parameters();summary['actors_before']=call('actor.Actor','GetAllActorsState',dict(vehicle=True,pedestrian=True,obstacle=True));before={v['actor_info']['id']['value']:v for v in summary['actors_before']['states']};assert 'Ego' in before
  ego=before['Ego'];link=n.values['/planning/current_link'];network=DijkstraPlanner('/workspace/local_data/kcity_mgeo');points=network.links_by_id[link]['points'];index=PolylineIndex(points)
  origin=index.project((n.values['/ego_vehicle_status']['x'],n.values['/ego_vehicle_status']['y']));station=origin+a.relative_station_m;assert 4.<station<index.lengths[-1]-4.
  xyz,tangent=sample(points,station);target=dict(location=dict(x=xyz[0],y=xyz[1],z=xyz[2]+.35),rotation=dict(z=math.degrees(math.atan2(tangent[1],tangent[0]))))
  assert all(math.hypot(target['location']['x']-v['transform']['location']['x'],target['location']['y']-v['transform']['location']['y'])>8. for v in before.values())
  summary['placement']=dict(native_link=link,ego_station_m=origin,npc_station_m=station,relative_station_m=a.relative_station_m,transform=target)
  topics=['/perception/roof_front_lidar_frame','/perception/roof_front_lidar_diagnostics','/planning/roof_front_obstacles','/dynamic_overtake/rear_ray_evidence','/dynamic_overtake/rear_scene','/dynamic_overtake/rear_raw_cloud','/dynamic_overtake/rear_raw_transport_status','/lidar/points','/lidar_rear/points','/Imu','/gps','/localization/odometry','/ego_vehicle_status','/ctrl_cmd','/perception/lidar_frame','/perception/rear_lidar_frame','/perception/lidar_diagnostics','/perception/rear_lidar_diagnostics','/dynamic_tracking/tracks','/planning/phase_d_runtime','/planning/s4_sensor_state','/planning/avoidance_debug','/collision_data']
  log=(a.output/'rosbag-console.log').open('x');bag=subprocess.Popen(['ros2','bag','record','-o',str(a.output/'bag'),*topics],stdout=log,stderr=subprocess.STDOUT,start_new_session=True);n.spin(2.);assert bag.poll() is None
  actor=dict(id={'value':'d_fixed_calib_'+str(time.time_ns())},object_type='OBJECT_TYPE_VEHICLE');reply=call('actor.Actor','SpawnVehicle',dict(spawn_info=dict(actor_info=actor,transform=target,model_name='2014_Kia_K7',label='D fixed-sensor stationary calibration'),velocity=0.,pause=True));assert reply.get('status')=='STATUS_CODE_SUCCESS';summary['spawn']=reply
  reply=call('actor.Actor','SetScale',dict(actor_info=actor,scale=dict(x=1.,y=1.,z=1.)));assert reply.get('status')=='STATUS_CODE_SUCCESS';n.spin(.5)
  truth=call('actor.Actor','GetActorState',actor);summary['npc_state']=truth;box=truth['bounding_box'];assert 1.8<2*box['extent']['x']<2.4 and 4.<2*box['extent']['y']<6.
  convergence=n.values['/localization/grid_convergence_deg'];ego_poly=Polygon(actor_box_polygon(ego['bounding_box'],convergence));npc_poly=Polygon(actor_box_polygon(box,convergence));assert ego_poly.distance(npc_poly)>7.
  summary['posthoc_placement_clearance_m']=ego_poly.distance(npc_poly);summary['grid_convergence_deg']=convergence;summary['record_start_ros_ns']=n.get_clock().now().nanoseconds
  began=time.monotonic()
  while time.monotonic()-began<a.seconds:
   n.spin(.1);v=n.values
   assert n.count_publishers('/ctrl_cmd')==1 and v['/ego_vehicle_status']['speed_kmh']<.15 and v['/ctrl_cmd']['accel']==0. and v['/ctrl_cmd']['brake']>=.6 and v.get('/collision_data',0)==0
   assert n.parameters()['enable_drive'] is False
   lo=time.time_ns();inventory=call('actor.Actor','GetAllActorsState',dict(vehicle=True,pedestrian=True,obstacle=True));hi=time.time_ns();rows.append(dict(t=time.monotonic()-began,ros_ns=n.get_clock().now().nanoseconds,supervision=n.snapshot(),truth_rpc_interval_ns=[lo,hi],posthoc_actor_truth_only=inventory))
   assert bag.poll() is None
  summary['data_collection_success']=True;code=0
 except BaseException as error:summary['error']=str(error) or type(error).__name__
 finally:
  summary['record_stop_ros_ns']=n.get_clock().now().nanoseconds
  try:summary['stop_confirmed']=n.stop()
  except Exception as error:summary['stop_error']=str(error)
  if actor is not None:
   summary['destroy_owned_npc']=call('actor.Actor','DestroyActor',actor)
  summary['actors_after']=call('actor.Actor','GetAllActorsState',dict(vehicle=True,pedestrian=True,obstacle=True));after={v['actor_info']['id']['value']:v for v in summary['actors_after']['states']}
  if 'actors_before' in summary:
   old={v['actor_info']['id']['value']:v for v in summary['actors_before']['states']};summary['original_inventory_restored']=set(old)==set(after);summary['original_ego_position_error_m']=math.dist(tuple(old['Ego']['transform']['location'][k] for k in ('x','y')),tuple(after['Ego']['transform']['location'][k] for k in ('x','y')))
  summary['files_after']=manifest();summary['runtime_files_unchanged']=summary['files_before']==summary['files_after'];summary['final_runtime']=n.snapshot();summary['final_parameters']=n.parameters()
  if bag is not None:
   if bag.poll() is None:os.killpg(bag.pid,signal.SIGINT)
   bag.wait(timeout=20.);summary['rosbag_exit_code']=bag.returncode;summary['rosbag_metadata_present']=(a.output/'bag/metadata.yaml').exists()
  if log is not None:log.close()
  summary['success']=bool(code==0 and summary.get('stop_confirmed') and summary.get('original_inventory_restored') and summary.get('original_ego_position_error_m',1.)<.05 and summary['runtime_files_unchanged'] and summary.get('rosbag_exit_code')==0)
  (a.output/'summary.json').write_text(json.dumps(summary,indent=2));(a.output/'samples.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in rows));print(json.dumps({k:v for k,v in summary.items() if k in ('success','error','data_collection_success','stop_confirmed','original_inventory_restored','original_ego_position_error_m','rosbag_exit_code','runtime_files_unchanged')},indent=2));n.destroy_node();rclpy.shutdown()
 return 0 if summary['success'] else 1
if __name__=='__main__':raise SystemExit(main())
