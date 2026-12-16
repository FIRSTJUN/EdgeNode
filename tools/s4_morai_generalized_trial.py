"""Reuse the checkpoint's stopped, isolated MORAI trial and restore its state.

Run from the sourced Dev Container with the existing stack. No nodes or Docker
containers are launched. Only the temporary actor is removed after the trial.
"""
import argparse,hashlib,json,math,signal,sys,time,subprocess,os,tarfile
from pathlib import Path
sys.path[:0]=['/workspace/tools','/tmp','/tmp/edgenode_morai_grpc']
from edgenode_morai_grpc_client import call
from morai_drive import Monitor,rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import (qos_profile_sensor_data, QoSProfile,
    ReliabilityPolicy, DurabilityPolicy)
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Path as NavPath,Odometry
from geometry_msgs.msg import PoseArray
from morai_ros2_msgs.msg import CtrlCmd,MultiEgoSetting
from std_srvs.srv import Trigger
from std_msgs.msg import String,Float32
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.lane_geometry import sample,PolylineIndex
from edgenode_planning.route_resume import mission_suffix
from edgenode_planning.planning_provenance import implementation_sha256
import yaml
from pyproj import Proj,Transformer
from edgenode_localization.map_heading import grid_convergence
from s4_async_jsonl import JsonlWriter
from s4_d_actuator_ack import (ActuatorAcknowledgement,
    neutral_stopped_with_brake, neutral_stop_command_acknowledged)
from s4_d_actual_stop import stop_with_actual_ack

def available_parameters(node, client, names):
 """Read a mixed required/optional parameter set without dropping valid values."""
 response=node.call(client,GetParameters.Request(names=names)).values
 if len(response)==len(names):
  return dict(zip(names,map(parameter_value_to_python,response)))
 values={}
 for name in names:
  response=node.call(client,GetParameters.Request(names=[name])).values
  if len(response)==1:values[name]=parameter_value_to_python(response[0])
 return values

ACTUATOR_COMMAND_DEPTH = 64
p=argparse.ArgumentParser();p.add_argument('--link',required=True);p.add_argument('--start',type=float,required=True);p.add_argument('--obstacle',type=float);p.add_argument('--obstacle-yaw-deg',type=float,default=0.);p.add_argument('--output',type=Path,required=True)
p.add_argument('--follow-distance-m',type=float,help='Follow this saved-route distance without spawning an obstacle')
p.add_argument('--autonomous-goal',action='store_true',help='Require production GOAL_REACHED and five seconds of measured stop; supervisor never commands approach deceleration')
p.add_argument('--expect-safe-stop',action='store_true',help='Observe an armed autonomous safety stop and two seconds of physical stop before supervisor cleanup')
p.add_argument('--interrupt-perception',action='store_true',help='With expected safe stop, reversibly pause the sole LiDAR producer after three seconds; always resume during cleanup')
p.add_argument('--obstacle-link',help='Place the primary obstacle on this link instead of the start link')
p.add_argument('--obstacle-model',default='2014_Kia_K7',
 choices=('2014_Kia_K7','2016_Hyundai_Universe'),
 help='MORAI model for the primary independently spawned static obstacle')
p.add_argument('--obstacle-lateral-m',type=float,default=0.,help='Signed map-tangent lateral displacement, left positive')
p.add_argument('--obstacle-scale',type=float,default=1.,help='Independent XY Actor scale; uniform unless height is overridden; never supplied to Planning')
p.add_argument('--obstacle-height-scale',type=float,help='Independent height scale for tall narrow static test objects')
p.add_argument('--minimum-progress-m',type=float,default=0.,help='Keep supervising through NORMAL resumes until this route distance is travelled')
p.add_argument('--alternate-goal-node',help='Temporary directed MGeo route from the trial link to this goal; saved mission file is preserved')
p.add_argument('--tracking-only-seconds',type=float,help='Keep Ego disarmed while measuring a moving temporary NPC')
p.add_argument('--actor-motion-kmh',type=float,default=0.)
p.add_argument('--additional-obstacle',action='append',default=[],metavar='LINK:STATION:YAW_DEG[:LATERAL_M[:SCALE]]',
 help='Additional independent actors; used only for placement and post-run audit')
p.add_argument('--approach-speed-kmh',type=float,default=10.)
p.add_argument('--seconds',type=float,default=100.)
p.add_argument('--record-bag',action='store_true')
p.add_argument('--verify-actual-actuator',action='store_true',
 help='Compare ROS commands with read-only MORAI actual inputs and disarm on mismatch')
p.add_argument('--minimal-evidence',action='store_true',
 help='Keep compact samples and summary only; do not archive source snapshots')
p.add_argument('--prepare-before-spawn',action='store_true',
 help='Record the ready native candidate bank at the start pose before placing the obstacle')
a=p.parse_args()
if a.follow_distance_m is None and a.obstacle is None and not a.autonomous_goal:p.error('--obstacle, --follow-distance-m or --autonomous-goal required')
if a.autonomous_goal and a.follow_distance_m is not None:p.error('autonomous goal cannot use supervisor distance completion')
if a.expect_safe_stop and a.autonomous_goal:p.error('safe stop and goal arrival are distinct trials')
if a.interrupt_perception and (not a.expect_safe_stop or a.obstacle is not None or a.approach_speed_kmh>10.):p.error('sensor interruption requires an expected stop without actors and speed at most 10 km/h')
if a.follow_distance_m is not None and (a.obstacle is not None or not math.isfinite(a.follow_distance_m) or a.follow_distance_m<=0):p.error('positive follow distance without obstacle required')
if not all(math.isfinite(v) for v in (a.start,a.obstacle_yaw_deg,a.obstacle_lateral_m) if v is not None):p.error('finite station, offset and yaw required')
if a.obstacle is not None and not math.isfinite(a.obstacle):p.error('finite obstacle station required')
if not math.isfinite(a.obstacle_scale) or not .4<=a.obstacle_scale<=2.:p.error('obstacle scale must be in [0.4, 2]')
if a.obstacle_height_scale is not None and (not math.isfinite(a.obstacle_height_scale) or not .4<=a.obstacle_height_scale<=2.):p.error('obstacle height scale must be in [0.4, 2]')
if not math.isfinite(a.minimum_progress_m) or a.minimum_progress_m<0:p.error('nonnegative finite minimum progress required')
if a.tracking_only_seconds is not None and (a.obstacle is None or not math.isfinite(a.tracking_only_seconds) or a.tracking_only_seconds<=0 or not math.isfinite(a.actor_motion_kmh) or a.actor_motion_kmh<=0):p.error('tracking requires an obstacle, positive duration and NPC speed')
if a.actor_motion_kmh and a.tracking_only_seconds is None:p.error('moving NPC currently requires --tracking-only-seconds')
if not all(math.isfinite(v) and v>0 for v in (a.approach_speed_kmh,a.seconds)):p.error('positive finite speed and duration required')
a.output.mkdir(exist_ok=False)
writer=JsonlWriter(a.output)
def evidence_row(row):
 if not a.minimal_evidence:return row
 topics=('/ego_vehicle_status','/ctrl_cmd','/planning/target_speed',
  '/planning/fsm_state','/planning/drive_status','/planning/map_match_status',
  '/behavior/selected_module',
  '/dynamic_tracking/tracks',
  '/planning/s4_sensor_state',
  '/planning/normal_speed_debug','/planning/goal_state',
  '/control/path_error','/collision_data','pose')
 result=dict(t=row.get('t'),values={key:row.get('values',{})[key]
  for key in topics if key in row.get('values',{})})
 debug=row.get('values',{}).get('/planning/avoidance_debug',{})
 if isinstance(debug,dict):
  dynamic=debug.get('dynamic_debug',{})
  dynamic=dynamic if isinstance(dynamic,dict) else {}
  safety=dynamic.get('normal_follow_safety',{})
  safety=safety if isinstance(safety,dict) else {}
  memory=safety.get('observation_memory',{})
  memory=memory if isinstance(memory,dict) else {}
  compact_memory={key:memory.get(key) for key in (
   'tracked_vehicle_solids','current_raw_solids','memory_cells',
   'retained_vehicle_evidence','stale_vehicle_tracks_retired',
   'derived_vehicle_freshness_limit_s') if key in memory}
  compact_safety={key:safety.get(key) for key in (
   'first_conflict_distance_m','visible_distance_m','speed_cap_kmh')
   if key in safety}
  if compact_memory:compact_safety['observation_memory']=compact_memory
  compact_dynamic={key:dynamic.get(key) for key in (
   'decision','reason','kinematic_time_ready',
   'normal_follow_distance_context','normal_follow_failure_context')
   if key in dynamic}
  timing_fields={
   'normal_scene_memory_timing_ms':(
    'provider','mapped_decode','static_retirement','static_partition',
    'static_update','static_memory','identity_association',
    'vehicle_geometry','retirement_and_index','collision_solids_all',
    'collision_solids_indexed','same_source_collision_reused',
    'pose_retirement_deferred_conservatively','total'),
   'normal_safety_timing_ms':(
    'input_and_map','occupancy','measured_body','path_conflict',
    'visibility','total'),
   'mapped_filter_timing_ms':(
    'decode_current','raw_islands','runs','tracks','proof',
    'initial_filter_and_setup','historical_record_count','total')}
  for name,fields in timing_fields.items():
   timing=dynamic.get(name)
   if isinstance(timing,dict):
    compact_dynamic[name]={key:timing.get(key) for key in fields
     if key in timing}
  if compact_safety:compact_dynamic['normal_follow_safety']=compact_safety
  compact={key:debug.get(key) for key in (
   'state','stage','blocked','reason','active','speed_cap_kmh',
   'selected_strategy','selected_mode','selected_side','selected_lane',
   'boundary_contact_reason','boundary_check_mode','failure_context',
   'detected_object_count','path_obstacle_count',
   'remembered_object_count','entry_commits','return_commits',
   'natural_rejoins','validation_elapsed_ms','work_timing_ms',
   'candidate_set_id','candidate_count','candidate_rejection_counts')
   if key in debug}
  if compact_dynamic:compact['dynamic_debug']=compact_dynamic
  result['values']['/planning/avoidance_debug']=compact
 for key in ('observer_inbox_refresh','actual_actuator','supervision_phase',
             'actor_truth_audit_only'):
  if key in row:result[key]=row[key]
 return result
def trial_route(planner,saved):
 if a.alternate_goal_node:
  route=planner.plan_route(a.link,[a.alternate_goal_node])
  if not route:raise RuntimeError('alternate trial requires a connected directed MGeo route')
  return dict(route,remaining_waypoints=[a.alternate_goal_node])
 full=yaml.safe_load(saved.read_text())
 return mission_suffix(planner,full.get('start_link_id') or 'A219BS010380',full['waypoint_node_ids'],a.link)
def relocate_ego_ros(monitor,transform):
 """Place Ego without replacing MORAI's active ROS control session."""
 deadline=time.monotonic()+3.
 while (monitor.native_ego_setting_pub.get_subscription_count()<2
        and time.monotonic()<deadline):
  monitor.spin(.05)
 if monitor.native_ego_setting_pub.get_subscription_count()<2:
  raise RuntimeError('ROS MultiEgoSetting placement subscribers unavailable')
 ego_id=monitor.ego_unique_id
 if type(ego_id)is not int or ego_id<0:
  raise RuntimeError('ROS MultiEgoSetting Ego ID unavailable')
 location=transform['location'];rotation=transform['rotation']
 angle=lambda value:float((float(value)+180.)%360.-180.)
 message=MultiEgoSetting();message.header.stamp=monitor.get_clock().now().to_msg()
 message.number_of_ego_vehicle=1;message.camera_index=ego_id
 message.ego_index=[ego_id]
 message.global_position_x=[float(location['x'])]
 message.global_position_y=[float(location['y'])]
 message.global_position_z=[float(location['z'])]
 message.global_roll=[angle(rotation.get('x',0.))]
 message.global_pitch=[angle(rotation.get('y',0.))]
 message.global_yaw=[angle(rotation.get('z',0.))]
 message.velocity=[0.];message.gear=[4];message.ctrl_mode=[16]
 monitor.native_ego_setting_pub.publish(message)
 return dict(status='ROS_MULTI_EGO_SETTING_PUBLISHED',ego_id=ego_id,
  gear=4,ctrl_mode=16,topic='/multi_ego_setting')
def relocate_stationary(monitor,actor_info,transform,verify_actual,attempts=3):
 records=[];reply=None
 for _ in range(attempts if verify_actual else 1):
  reply=relocate_ego_ros(monitor,transform)
  monitor.spin(.8)
  actual=call('actor.Actor','GetActorState',actor_info)
  desired=transform['location'];location=actual['transform']['location']
  position_error=math.hypot(location['x']-desired['x'],location['y']-desired['y'])
  stopped=(not verify_actual or neutral_stopped_with_brake(actual))
  mode=(call('actor.Actor','GetVehicleControlMode',actor_info)
      if verify_actual else None)
  records.append(dict(reply=reply,position_error_m=position_error,
      actual=actual,actual_stopped=stopped,mode=mode,
      ego_control='ROS2_CTRL_CMD_AND_MULTI_EGO_SETTING_PLACEMENT'))
  if (position_error<.4 and stopped and (not verify_actual or
      actual.get('vehicle_state',{}).get('gear_mode')=='GEAR_MODE_D'
      and mode.get('mode')=='VEHICLE_CONTROL_AUTO_MODE')):
   return reply,records
 raise RuntimeError('Ego relocation not confirmed while stationary in ROS AUTO mode')
class Recorder(Monitor):
 def __init__(self):
  super().__init__(reliable_supervision=True);self.paths={};self.solids=[]
  self.ego_unique_id=None
  self.tracking_focus_xy=None
  self.native_ego_setting_pub=self.create_publisher(
      MultiEgoSetting,'/multi_ego_setting',1)
  self.actuator_observer=None
  if a.verify_actual_actuator:
   self.actuator_observer=rclpy.create_node('a_actuator_command_history')
   self.actuator_history=self.actuator_observer.create_subscription(
       CtrlCmd,'/ctrl_cmd',lambda _:None,
       QoSProfile(depth=ACTUATOR_COMMAND_DEPTH,
                  reliability=ReliabilityPolicy.RELIABLE))
  self._candidate_key=None;self._candidate_ref=None;self._candidate_serial=0;self._candidate_counts={}
  self.create_subscription(Float32,'/localization/grid_convergence_deg',lambda m:self.receive('/localization/grid_convergence_deg',m),qos_profile_sensor_data)
  self.create_subscription(String,'/perception/lidar_diagnostics',lambda m:self.receive('/perception/lidar_diagnostics',m),qos_profile_sensor_data)
  for topic,kind in [('/planning/goal_state',String),('/planning/normal_speed_debug',String),('/planning/diagnostics',String),
                     ('/planning/lane_candidates',String),
                     ('/planning/traffic_tracks',String),
                     ('/control/lookahead_distance',Float32),('/control/pure_pursuit_steering',Float32)]:
   self.create_subscription(kind,topic,lambda m,t=topic:self.receive(t,m),qos_profile_sensor_data)
  self.create_subscription(
      String,'/behavior/selected_module',
      lambda m:self.receive('/behavior/selected_module',m),
      QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                 durability=DurabilityPolicy.TRANSIENT_LOCAL))
  self.create_subscription(
      String,'/dynamic_tracking/tracks',
      lambda m:self.receive('/dynamic_tracking/tracks',m),
      qos_profile_sensor_data)
  for key in ('global_path','avoidance_selected_path','avoidance_return_path'):
   self.create_subscription(NavPath,'/planning/'+key,lambda m,k=key:self.path(k,m),qos_profile_sensor_data)
  self.create_subscription(Odometry,'/localization/odometry',self.odom,qos_profile_sensor_data)
  self.create_subscription(PoseArray,'/planning/obstacles',self.solid,qos_profile_sensor_data)
 def receive(self,topic,m):
  if topic=='/dynamic_tracking/tracks':
   try:payload=json.loads(m.data)
   except (TypeError,ValueError):return
   tracks=payload.get('tracks',[])
   motions={}
   for track in tracks:
    motion=str(track.get('motion','UNKNOWN'))
    motions[motion]=motions.get(motion,0)+1
   nearest=None
   if self.tracking_focus_xy is not None:
    usable=[]
    for track in tracks:
     center=track.get('center_xy')
     if (isinstance(center,list) and len(center)>=2 and
         all(isinstance(value,(int,float)) and math.isfinite(value)
             for value in center[:2])):
      usable.append((math.dist(center[:2],self.tracking_focus_xy),track))
    if usable:
     distance,track=min(usable,key=lambda item:item[0])
     nearest={key:track.get(key) for key in (
         'id','center_xy','motion','usable','velocity_valid','missed','frames',
         'speed_mps','motion_sigma_mps','observed_ns','state_source_ns','lane',
         'source_object_keys','source_high_body_keys',
         'stationary_partial_view_hypothesis')}
     nearest['distance_to_obstacle_m']=distance
   self.values[topic]={
       'ready':payload.get('ready'),'reason':payload.get('reason'),
       'source_stamp_ns':payload.get('source_stamp_ns'),
       'source_age_s':payload.get('source_age_s'),
       'track_count':len(tracks),'motion_counts':motions,
       'stationary_hypothesis_rejections':sum(
           bool(row.get('stationary_hypothesis_rejected'))
           for row in payload.get('observation_models',[])),
       'nearest_obstacle_track':nearest}
   self.received[topic]=time.monotonic()
   return
  super().receive(topic,m)
  if topic=='/ego_vehicle_status':
   self.ego_unique_id=m.unique_id
   self.values[topic]['front_steer_deg']=m.front_steer_angle
   self.values[topic]['source_stamp_ns']=m.header.stamp.sec*1_000_000_000+m.header.stamp.nanosec
  if topic=='/planning/local_path':self.path('control_local_path',m)
 def path(self,k,m):self.paths[k]=[[p.pose.position.x,p.pose.position.y,p.pose.position.z] for p in m.poses]
 def solid(self,m):self.solids=[[[p.position.x,p.position.y] for p in m.poses[i:i+8]] for i in range(0,len(m.poses),8)]
 def odom(self,m):
  q=m.pose.pose.orientation;p=m.pose.pose.position;self.values['pose']=[p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))];self.received['pose']=time.monotonic()
 def wait(self,condition,seconds=12.):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   self.spin(.05)
   if condition():return
  raise RuntimeError('readiness condition timeout')
 def reset(self):
  assert not self.parameters()['enable_drive'] and self.stopped()
  self.wait(lambda:self.values.get('/planning/s4_sensor_state',{}).get('ready'))
  r=self.call(self.create_client(Trigger,'/planning/reset_avoidance'),Trigger.Request())
  if not r.success:raise RuntimeError(r.message)
 def take_actuator_commands(self):
  commands=[]
  sub=self.actuator_history
  for _ in range(ACTUATOR_COMMAND_DEPTH):
   with sub.handle:taken=sub.handle.take_message(sub.msg_type,sub.raw)
   if taken is None:break
   message,info=taken
   stamp=(info.get('source_timestamp',0) if isinstance(info,dict)
          else getattr(info,'source_timestamp',0))
   if type(stamp) is not int or stamp<=0:
    raise RuntimeError('DDS actuator command source timestamp missing')
   commands.append((stamp,dict(accel=message.accel,brake=message.brake,
                               steer=message.front_steer)))
  return commands
 def admit_latest_supervision(self):
  essential={'/ego_vehicle_status','/ctrl_cmd','/collision_data','/planning/target_speed',
      '/planning/s4_sensor_state','/planning/fsm_state','/planning/goal_state',
      '/planning/avoidance_debug','/behavior/selected_module',
      '/dynamic_tracking/tracks'}
  for sub in self.subscriptions:
   if sub.topic_name not in essential:continue
   latest=None
   for _ in range(8):
    with sub.handle:taken=sub.handle.take_message(sub.msg_type,sub.raw)
    if taken is None:break
    if sub.topic_name=='/collision_data' and taken[0].collision_object:self._collision_seen=True
    latest=taken
   if latest is not None:
    msg,info=latest;self.receive(sub.topic_name,msg)
    stamp=info.get('source_timestamp',0) if isinstance(info,dict) else getattr(info,'source_timestamp',0)
    if stamp:
     delivery=max(0.,(self.get_clock().now().nanoseconds-stamp)/1e9)
     self.received[sub.topic_name]=time.monotonic()-delivery
 def finish_follow_segment(self,trial_started,rows):
  # A successful distance trial ends inside an otherwise continuing route.
  # Disarming at speed straightens the wheels in the existing Control STOP
  # policy. Retain ordinary path following while requesting a crawl target,
  # then use the unchanged immediate stop once kinetic travel is negligible.
  # Faults/failed trials never use this orderly completion procedure.
  if self.count_publishers('/ctrl_cmd')!=1:raise RuntimeError('planned stop requires one controller')
  self.set_parameters_remote(dict(cruise_speed_kmh=1.,sharp_curve_speed_kmh=1.))
  started=time.monotonic();trace=[]
  self.planned_follow_stop=dict(crawl_target_kmh=1.,trace=trace)
  while time.monotonic()-started<15.:
   self.spin(.05);v=self.values;debug=v.get('/planning/avoidance_debug',{})
   row=self.record(trial_started);row['supervision_phase']='PLANNED_DECELERATION'
   stored=evidence_row(row);rows.append(stored)
   writer.emit('samples',stored)
   if (not self.fresh() or v.get('/collision_data') or
       not v.get('/planning/s4_sensor_state',{}).get('ready') or
       v.get('/planning/fsm_state')!='NORMAL_DRIVE' or debug.get('blocked')):
    self.planned_follow_stop['interrupted_state']=self.snapshot()
    raise RuntimeError('planned stop interrupted by safety gate')
   ego=v['/ego_vehicle_status']
   trace.append(dict(t_s=time.monotonic()-started,ego=dict(ego),
       target_kmh=v.get('/planning/target_speed'),command=dict(v.get('/ctrl_cmd',{})),
       control_error_m=v.get('/control/path_error')))
   if ego['speed_kmh']<=1.5:
    self.planned_follow_stop['duration_s']=time.monotonic()-started
    return self.planned_follow_stop
  raise RuntimeError('planned stop crawl threshold not reached')
 def record(self,start):
  snapshot=self.snapshot();values=snapshot['values'];debug=dict(values.get('/planning/avoidance_debug',{}))
  production_candidate_count=debug.get('candidate_count')
  production_rejection_counts=debug.get('candidate_rejection_counts')
  candidates=debug.pop('candidates',[])
  key=(debug.get('generated_transition_count'),debug.get('candidate_lane_batches'),
       debug.get('entry_commits'),debug.get('return_commits'),len(candidates),
       debug.get('entry_context',{}).get('current_link_id'),
       tuple((c.get('side'),c.get('rejection'),c.get('entry_end_s'),c.get('return_start_s'),
              c.get('return_end_s'),c.get('transition_length_m')) for c in candidates))
  if key!=self._candidate_key:
   from collections import Counter
   self._candidate_key=key;self._candidate_ref='c'+str(self._candidate_serial);self._candidate_serial+=1
   self._candidate_counts=dict(Counter(c.get('rejection','') for c in candidates))
   writer.emit('candidate_sets',dict(id=self._candidate_ref,t=time.monotonic()-start,candidates=candidates))
  debug.update(candidate_set_id=self._candidate_ref,
      candidate_count=(len(candidates) if candidates else production_candidate_count or 0),
      candidate_rejection_counts=(self._candidate_counts if candidates else
          production_rejection_counts or {}))
  values['/planning/avoidance_debug']=debug
  return dict(t=time.monotonic()-start,solids=self.solids,
   local_path_points=self.paths.get('control_local_path',[]),**snapshot)
def resize_trial_actor(monitor,actor,footprint_scale,height_scale):
 # MORAI's vehicle pool can retain the previous actor's scale. Establish a
 # measured unit model before applying an absolute scale, including scale 1.
 unit=call('actor.Actor','SetScale',dict(actor_info=actor,scale=dict(x=1.,y=1.,z=1.)))
 if unit.get('status')!='STATUS_CODE_SUCCESS':raise RuntimeError('Actor unit-scale reset failed: '+str(unit))
 monitor.spin(.15);baseline=call('actor.Actor','GetActorState',actor)
 reply=call('actor.Actor','SetScale',dict(actor_info=actor,
  scale=dict(x=footprint_scale,y=height_scale,z=footprint_scale)))
 if reply.get('status')!='STATUS_CODE_SUCCESS':raise RuntimeError('Actor scale failed: '+str(reply))
 expected={key:baseline['bounding_box']['extent'][key]*factor for key,factor in
           (('x',footprint_scale),('y',footprint_scale),('z',height_scale))}
 for _ in range(5):
  monitor.spin(.1);scaled=call('actor.Actor','GetActorState',actor)
  if all(abs(scaled['bounding_box']['extent'][key]-value)<=max(.01,.01*value) for key,value in expected.items()):break
 else:raise RuntimeError('Actor scale axes/geometry verification failed')
 return baseline,scaled,dict(unit_scale_reset=unit,scale_reply=reply,expected_extent=expected,
  measured_extent=scaled['bounding_box']['extent'],verified=True,
  scale_axes='MORAI model X width, Y height, Z length; measured box X width, Y length, Z height')
def interrupted(*args):raise KeyboardInterrupt()
for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,interrupted)
rclpy.init(signal_handler_options=SignalHandlerOptions.NO);n=Recorder();summary={};rows=[];path_fingerprints={};new_actor=None;spawned_actors=[];ego=None;original=None;mission=None;bag=None;bag_log=None;perception_paused_pid=None
saved=Path('/workspace/local_data/kcity_routes/kcity_demo_route.yaml');saved_hash=hashlib.sha256(saved.read_bytes()).hexdigest()
try:
 n.wait(n.fresh);assert n.stop() and n.count_publishers('/ctrl_cmd')==1
 original=n.parameters();names=['route_node_ids','route_start_link_id'];mission=dict(zip(names,map(parameter_value_to_python,n.call(n.getter,GetParameters.Request(names=names)).values)))
 active_mission=dict(mission)
 summary['trial_spec']=dict(link=a.link,start_m=a.start,obstacle_m=a.obstacle,
  obstacle_yaw_deg=a.obstacle_yaw_deg,approach_speed_kmh=a.approach_speed_kmh,seconds=a.seconds,
  follow_distance_m=a.follow_distance_m,obstacle_link=a.obstacle_link or a.link,
  obstacle_model=a.obstacle_model,
  obstacle_lateral_m=a.obstacle_lateral_m,obstacle_scale=a.obstacle_scale,
  obstacle_height_scale=a.obstacle_height_scale if a.obstacle_height_scale is not None else a.obstacle_scale,
  minimum_progress_m=a.minimum_progress_m,additional_obstacles=a.additional_obstacle,
  alternate_goal_node=a.alternate_goal_node,
  prepare_before_spawn=a.prepare_before_spawn)
 summary['execution_argv']=list(sys.argv)
 summary['trial_spec']['autonomous_goal']=a.autonomous_goal
 summary['trial_spec'].update(expect_safe_stop=a.expect_safe_stop,interrupt_perception=a.interrupt_perception)
 summary['verification']='MORAI_TRACKING_ONLY' if a.tracking_only_seconds else 'MORAI_LIVE'
 summary['evidence_profile']='MINIMAL_DEVELOPMENT' if a.minimal_evidence else 'FULL_VALIDATION'
 names=['clipped_footprints','tiled_minimum_area_bounds','native_geometry','footprint_tile_size_m','publish_debug_clouds','time_aligned_obstacles','roi_max_x','ground_z_threshold','source_pair_wait_sec','source_pose_max_gap_sec']
 summary['perception_parameters']=dict(zip(names,map(parameter_value_to_python,n.call(
  n.create_client(GetParameters,'/lidar_obstacle_node/get_parameters'),GetParameters.Request(names=names)).values)))
 names=['avoidance_deceleration_mps2','avoidance_memory_merge_extent_m','avoidance_avoid_speed_kmh','s4_control_horizon_m','morai_unmarked_junction_experiment',
        'avoidance_continuous_lane_follow','avoidance_integrated_strategy','morai_surface_offset_experiment','morai_transient_sensor_recovery',
        'avoidance_optimize_entry_onset','avoidance_tracking_limit_m','avoidance_obstacle_margin_m','avoidance_observation_padding_m','planning_period_sec','static_avoidance_method',
        's4_atomic_sensor_frames','goal_approach_enabled','goal_deceleration_mps2',
        'vehicle_geometry_profile','normal_merge_correction_enabled','avoidance_search_budget_sec',
        'avoidance_normal_prediction_margin_m','normal_surveyed_center_correction_enabled',
        'normal_occlusion_speed_enabled','normal_occlusion_sensor_forward_m','surveyed_road_file','surveyed_road_sha256']
 names+=['avoidance_native_reference_rollout','avoidance_observed_union_memory','avoidance_native_obstacle_geometry']
 names+=['traffic_tracking_diagnostics_enabled']
 names+=['phase_b_normal_tracking_clearance_enabled',
         'avoidance_max_front_steer_normalized','avoidance_max_wheel_angle_rad']
 summary['s4_parameters']=available_parameters(n,n.getter,names)
 if not a.minimal_evidence:
  summary['code_sha']=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()
  summary['working_diff_sha256']=hashlib.sha256(subprocess.check_output(['git','diff'])).hexdigest()
  changed=subprocess.check_output(['git','diff','--name-only'],text=True).splitlines()
  changed+=subprocess.check_output(['git','ls-files','--others','--exclude-standard'],text=True).splitlines()
  summary['working_files_sha256']={name:hashlib.sha256(Path(name).read_bytes()).hexdigest()
                                  for name in changed if Path(name).is_file()}
  with tarfile.open(a.output/'source-snapshot.tar.gz','w:gz') as archive:
   for name in summary['working_files_sha256']:archive.add(name,arcname=name)
 import edgenode_planning
 from edgenode_planning.planning_provenance import implementation_files as planning_implementation_files
 runtime_source=Path(edgenode_planning.__file__).parent
 if not a.minimal_evidence:
  summary['runtime_planning_files_sha256']={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in planning_implementation_files()}
  with tarfile.open(a.output/'runtime-planning-source.tar.gz','w:gz') as archive:
   for f in planning_implementation_files():archive.add(f,arcname='edgenode_planning/'+f.name)
 import edgenode_perception
 perception_source=Path(edgenode_perception.__file__).parent
 from edgenode_perception.provenance import implementation_files,implementation_manifest
 perception_files=implementation_manifest()
 if not a.minimal_evidence:summary['runtime_perception_files_sha256']=perception_files
 summary['expected_perception_implementation_sha256']=hashlib.sha256(json.dumps(perception_files,sort_keys=True).encode()).hexdigest()
 n.wait(lambda:isinstance(n.values.get('/perception/lidar_diagnostics'),dict)
        and n.values['/perception/lidar_diagnostics'].get('implementation_sha256'))
 actual_perception=n.values.get('/perception/lidar_diagnostics',{}).get('implementation_sha256')
 summary['runtime_perception_implementation_sha256']=actual_perception
 if actual_perception!=summary['expected_perception_implementation_sha256']:
  raise RuntimeError('runtime Perception source fingerprint differs; reload the single stopped producer and Planning session')
 if not a.minimal_evidence:
  with tarfile.open(a.output/'runtime-perception-source.tar.gz','w:gz') as archive:
   for f in implementation_files():archive.add(f,arcname='edgenode_perception/'+f.name)
 if a.record_bag:
  topics=['/ego_vehicle_status','/ctrl_cmd','/localization/odometry','/control/path_error',
   '/control/lookahead_distance','/collision_data','/lidar/points','/Imu','/gps',
   '/perception/lidar_obstacle_count','/perception/lidar_obstacle_centers',
   '/perception/lidar_diagnostics','/perception/lidar_status','/perception/lidar_frame','/planning/obstacles',
   '/perception/lidar_points_map_xy','/perception/lidar_cluster_points_map_xy',
   '/planning/current_link','/planning/map_match_status','/planning/target_speed',
   '/planning/global_path','/planning/local_path','/planning/avoidance_debug',
   '/planning/s4_sensor_state','/planning/s4_distance_state','/planning/fsm_state',
   '/planning/drive_status','/planning/speed_mode','/localization/grid_convergence_deg',
   '/planning/diagnostics','/planning/goal_state','/planning/normal_speed_debug','/planning/traffic_tracks','/control/pure_pursuit_steering','/planning/lane_candidates']
  bag_log=(a.output/'rosbag-console.log').open('w')
  bag=subprocess.Popen(['ros2','bag','record','-o',str(a.output/'bag'),*topics],stdout=bag_log,stderr=subprocess.STDOUT,start_new_session=True)
  n.spin(2.)
  if bag.poll() is not None:raise RuntimeError('rosbag recorder failed to start')
 summary['original_parameters']=original;summary['original_mission']=mission
 inventory=call('actor.Actor','GetAllActorsState',dict(vehicle=True,pedestrian=True,obstacle=True));summary['actors_before']=inventory
 ego=call('actor.Actor','GetActorState',dict(id={'value':'Ego'},object_type='OBJECT_TYPE_VEHICLE'))
 initial_ids={x['actor_info']['id']['value'] for x in inventory.get('states',[])}
 summary['expected_implementation_sha256']=implementation_sha256()
 n.wait(lambda:isinstance(n.values.get('/planning/avoidance_debug'),dict)
        and n.values['/planning/avoidance_debug'].get('implementation_sha256'))
 summary['runtime_implementation_sha256']=n.values.get('/planning/avoidance_debug',{}).get('implementation_sha256')
 if summary['runtime_implementation_sha256']!=summary['expected_implementation_sha256']:
  raise RuntimeError('runtime Planning source fingerprint differs from the built trial code; reload the single stopped Planning node')
 planner=DijkstraPlanner('/workspace/local_data/kcity_mgeo');points=planner.links_by_id[a.link]['points'];xyz,tangent=sample(points,a.start)
 transform=dict(location=dict(x=xyz[0],y=xyz[1],z=xyz[2]+.35),rotation=dict(z=math.degrees(math.atan2(tangent[1],tangent[0]))))
 obstacle_transform=None
 if a.obstacle is not None:
  obstacle_xyz,obstacle_tangent=sample(planner.links_by_id[a.obstacle_link or a.link]['points'],a.obstacle)
  obstacle_xyz=[obstacle_xyz[0]-a.obstacle_lateral_m*obstacle_tangent[1],
                obstacle_xyz[1]+a.obstacle_lateral_m*obstacle_tangent[0],obstacle_xyz[2]]
  obstacle_transform=dict(location=dict(x=obstacle_xyz[0],y=obstacle_xyz[1],z=obstacle_xyz[2]+.35),rotation=dict(z=math.degrees(math.atan2(obstacle_tangent[1],obstacle_tangent[0]))+a.obstacle_yaw_deg))
  n.tracking_focus_xy=tuple(obstacle_xyz[:2])
 for actor in inventory.get('states',[]):
  if actor['actor_info']['id']['value']=='Ego':continue
  location=actor['transform']['location']
  for target in (transform,obstacle_transform):
   if target is None:continue
   assert math.hypot(target['location']['x']-location['x'],target['location']['y']-location['y'])>10.,'trial overlaps an original actor'
 summary['ego_before']=ego;summary['target']=transform;summary['obstacle_target']=obstacle_transform
 if a.prepare_before_spawn:
  # This is experiment placement only. The planner receives no actor location.
  (a.output/'recovery-journal.json').write_text(json.dumps(dict(summary,new_actors=[]),indent=2))
  summary['preparation_relocation'],summary['preparation_relocation_attempts']=relocate_stationary(
      n,ego['actor_info'],transform,a.verify_actual_actuator)
  n.wait(lambda:n.fresh() and n.stopped() and n.values.get('/planning/current_link')==a.link and 'pose' in n.values and math.dist(n.values['pose'][:2],xyz[:2])<.4,15.)
  n.reset()
  prepared_route=trial_route(planner,saved)
  # A relocation invalidates Planning's route, but this observer can still
  # hold the last trial's Path while the new, large route is being rebuilt.
  # Require a post-configuration publication instead of letting that stale
  # message satisfy the readiness predicate below.
  configured_mission=dict(route_start_link_id=a.link,
      route_node_ids=prepared_route['remaining_waypoints'])
  if configured_mission != active_mission:
   n.paths.pop('global_path',None)
  n.set_parameters_remote(dict(**configured_mission,cruise_speed_kmh=a.approach_speed_kmh,sharp_curve_speed_kmh=min(30.,a.approach_speed_kmh),drive_duration_sec=a.seconds+30.,enable_drive=False))
  active_mission=configured_mission
  n.spin(.8);n.reset()
  n.wait(lambda:n.fresh() and n.stopped() and n.values.get('/planning/current_link')==a.link and n.values.get('/planning/fsm_state')=='READY' and n.values.get('/planning/avoidance_debug',{}).get('state') in ('NORMAL','DETECT') and n.values.get('/planning/map_match_status')=='MATCHED' and n.values.get('/planning/local_path',{}).get('points',0)>2 and n.paths.get('global_path') and n.values.get('/planning/s4_sensor_state',{}).get('ready'),30.)
  # The integrated stack can use a surveyed normal reference shifted from the
  # raw MGeo centerline for physical-boundary clearance. A short trial that
  # starts on raw MGeo otherwise spends its only legal avoidance onset merely
  # acquiring that reference, unlike a vehicle arriving through normal drive.
  # Align to the currently published production path before spawning actors;
  # this is placement only and supplies no obstacle truth to Planning.
  normal_path=tuple(map(tuple,n.paths.get('control_local_path',())))
  normal_index=PolylineIndex(normal_path)
  normal_s=max(0.,min(normal_index.lengths[-1],normal_index.project(xyz[:2])))
  normal_xyz,normal_tangent=sample(normal_path,normal_s)
  normal_shift=math.dist(xyz[:2],normal_xyz[:2])
  summary['mgeo_target']=transform
  summary['normal_reference_alignment']=dict(shift_m=normal_shift,
      source='LIVE_INTEGRATED_PLANNING_LOCAL_PATH',station_m=normal_s)
  if normal_shift>.02:
   aligned=dict(location=dict(x=normal_xyz[0],y=normal_xyz[1],z=normal_xyz[2]+.35),
       rotation=dict(z=math.degrees(math.atan2(normal_tangent[1],normal_tangent[0]))))
   for actor in inventory.get('states',[]):
    if actor['actor_info']['id']['value']=='Ego':continue
    location=actor['transform']['location']
    assert math.hypot(aligned['location']['x']-location['x'],aligned['location']['y']-location['y'])>10.,'aligned trial start overlaps an original actor'
   n.paths.pop('control_local_path',None)
   summary['normal_reference_relocation'],summary['normal_reference_relocation_attempts']=relocate_stationary(
       n,ego['actor_info'],aligned,a.verify_actual_actuator)
   xyz=normal_xyz;transform=aligned;summary['target']=transform
   n.wait(lambda:n.fresh() and n.stopped() and
       n.values.get('/planning/current_link')==a.link and 'pose' in n.values and
       math.dist(n.values['pose'][:2],xyz[:2])<.2,15.)
   n.reset()
   n.wait(lambda:n.fresh() and n.stopped() and
       n.values.get('/planning/current_link')==a.link and
       n.values.get('/planning/fsm_state')=='READY' and
       n.values.get('/planning/map_match_status')=='MATCHED' and
       n.values.get('/planning/local_path',{}).get('points',0)>2 and
       n.paths.get('control_local_path') and
       n.values.get('/planning/s4_sensor_state',{}).get('ready'),30.)
  if summary['s4_parameters'].get('static_avoidance_method')=='lane_candidates':
   n.wait(lambda:n.values.get('/planning/avoidance_debug',{}).get('lane_candidate_bank_ready'),15.)
  summary['candidate_preparation_before_spawn']=n.snapshot()
  summary['candidate_prepared_ros_ns']=n.get_clock().now().nanoseconds
 identifier='s4_generalized_'+str(time.time_ns());initial_ids={x['actor_info']['id']['value'] for x in inventory.get('states',[])};assert identifier not in initial_ids
 spawn=None
 if obstacle_transform is not None:
  summary['spawn_requested_ros_ns']=n.get_clock().now().nanoseconds
  spawn=call('actor.Actor','SpawnVehicle',dict(spawn_info=dict(actor_info=dict(id={'value':identifier},object_type='OBJECT_TYPE_VEHICLE'),transform=obstacle_transform,model_name=a.obstacle_model,label='independent S4 validation'),velocity=0.,pause=True))
  summary['spawn']=spawn
 # The service response contract is inspected before any cleanup ID is used.
 if spawn is None:pass
 elif 'actor_info' in spawn:new_actor=spawn['actor_info']
 elif 'id' in spawn:new_actor=spawn
 elif spawn.get('status')=='STATUS_CODE_SUCCESS' and spawn.get('custom_message')==identifier:
  new_actor=dict(id={'value':identifier},object_type='OBJECT_TYPE_VEHICLE')
 else:raise RuntimeError('spawn response did not identify new actor: '+str(spawn))
 if new_actor is not None:
  assert new_actor['id']['value'] not in initial_ids
  spawned_actors.append(new_actor)
  height=a.obstacle_height_scale if a.obstacle_height_scale is not None else a.obstacle_scale
  unscaled,scaled,verification=resize_trial_actor(n,new_actor,a.obstacle_scale,height)
  summary['obstacle_unscaled_state']=unscaled;summary['placement_scale_verification']=verification
 summary['additional_obstacles']=[]
 for number,specification in enumerate(a.additional_obstacle):
  fields=specification.split(':')
  if not 3<=len(fields)<=5:raise RuntimeError('additional actor requires LINK:STATION:YAW[:LATERAL[:SCALE]]')
  key=fields[0];station,yaw=map(float,fields[1:3]);lateral=float(fields[3]) if len(fields)>3 else 0.;scale=float(fields[4]) if len(fields)>4 else 1.
  if not all(math.isfinite(v) for v in (station,yaw,lateral,scale)) or not .4<=scale<=2.:raise RuntimeError('finite additional actor geometry and scale in [0.4, 2] required')
  position,direction=sample(planner.links_by_id[key]['points'],station)
  position=[position[0]-lateral*direction[1],position[1]+lateral*direction[0],position[2]]
  target=dict(location=dict(x=position[0],y=position[1],z=position[2]+.35),
   rotation=dict(z=math.degrees(math.atan2(direction[1],direction[0]))+yaw))
  locations=[x['transform']['location'] for x in inventory['states']]
  locations+=[call('actor.Actor','GetActorState',x)['transform']['location'] for x in spawned_actors]
  if any(math.hypot(q['x']-position[0],q['y']-position[1])<10. for q in locations):raise RuntimeError('additional actor overlaps existing scene')
  identifier='s4_additional_'+str(time.time_ns());actor=dict(id={'value':identifier},object_type='OBJECT_TYPE_VEHICLE')
  reply=call('actor.Actor','SpawnVehicle',dict(spawn_info=dict(actor_info=actor,transform=target,
    model_name='2014_Kia_K7',label='independent next-lane obstacle'),velocity=0.,pause=True))
  if reply.get('status')!='STATUS_CODE_SUCCESS':raise RuntimeError('additional actor spawn failed: '+str(reply))
  spawned_actors.append(actor)
  unscaled,actual,verification=resize_trial_actor(n,actor,scale,scale)
  summary['additional_obstacles'].append(dict(specification=specification,state=actual,
   unscaled_state=unscaled,placement_scale_verification=verification))
 summary['ego_before']=ego;summary['target']=transform;summary['obstacle_target']=obstacle_transform
 (a.output/'recovery-journal.json').write_text(json.dumps(dict(summary,new_actor=new_actor,new_actors=spawned_actors),indent=2))
 if not a.prepare_before_spawn:
  summary['relocation'],summary['relocation_attempts']=relocate_stationary(
      n,ego['actor_info'],transform,a.verify_actual_actuator)
 n.wait(lambda:n.fresh() and n.stopped() and n.values.get('/planning/current_link')==a.link and 'pose' in n.values and math.dist(n.values['pose'][:2],xyz[:2])<.4,15.)
 n.reset()
 route=trial_route(planner,saved)
 configured_mission=dict(route_start_link_id=a.link,
     route_node_ids=route['remaining_waypoints'])
 if configured_mission != active_mission:
  n.paths.pop('global_path',None)
 n.set_parameters_remote(dict(**configured_mission,cruise_speed_kmh=a.approach_speed_kmh,sharp_curve_speed_kmh=min(30.,a.approach_speed_kmh),drive_duration_sec=a.seconds+30.,enable_drive=False))
 active_mission=configured_mission
 n.spin(.8);n.reset()
 n.wait(lambda:n.fresh() and n.values.get('/planning/current_link')==a.link and n.values.get('/planning/fsm_state')=='READY' and n.values.get('/planning/avoidance_debug',{}).get('state') in ('NORMAL','DETECT') and n.values.get('/planning/map_match_status')=='MATCHED' and n.values.get('/planning/local_path',{}).get('points',0)>2 and n.paths.get('global_path') and n.values.get('/planning/s4_sensor_state',{}).get('ready') and not n.values['/planning/s4_sensor_state'].get('latched_reason'),30.)
 assert n.count_publishers('/ctrl_cmd')==1 and n.values['/collision_data']==0 and n.stopped()
 if a.verify_actual_actuator:
  # A relocation can finish while the observer still holds the final 0.8
  # SENSOR_HOLD command and MORAI has already accepted the ordinary 0.65
  # stopped command.  Require a fresh matching ROS/actual pair instead of
  # judging those two adjacent safe-stop samples as one actuator mismatch.
  ack_started=time.monotonic();actual=None;ack_samples=0
  while time.monotonic()-ack_started<2.:
   n.spin(.05);actual=call('actor.Actor','GetActorState',ego['actor_info']);ack_samples+=1
   if (actual.get('vehicle_state',{}).get('gear_mode')=='GEAR_MODE_D' and
       neutral_stop_command_acknowledged(n.values.get('/ctrl_cmd',{}),actual)):
    break
  summary['actual_actuator_before_arming']=actual
  summary['prearm_actuator_ack']=dict(
      elapsed_s=time.monotonic()-ack_started,samples=ack_samples)
  assert neutral_stopped_with_brake(actual),(
      '출발 전 실제 가속 0·조향 중립·브레이크·정지 확인 실패')
  assert actual.get('vehicle_state',{}).get('gear_mode')=='GEAR_MODE_D',(
      '출발 전 실제 D단 확인 실패')
  assert neutral_stop_command_acknowledged(n.values['/ctrl_cmd'],actual),(
      '출발 전 ROS 정지 명령과 실제 안전 제동 불일치')
  initial_commands=n.take_actuator_commands()
  now_ns=n.get_clock().now().nanoseconds
  assert any(0<=now_ns-stamp<=350_000_000 for stamp,_ in initial_commands),(
      '출발 전 실제 DDS 제어 원본 시각 확인 실패')
 expected_route=route
 if summary['s4_parameters'].get('normal_merge_correction_enabled'):
  from edgenode_planning.route_clearance import correct_route
  from edgenode_planning.lane_geometry import LaneNetwork
  from edgenode_planning.hdmap_boundaries import HDMapBoundaries
  from edgenode_planning.vehicle_geometry import morai_sonata_collision_envelope,sonata_geometry
  network=LaneNetwork(planner);network.boundaries=HDMapBoundaries('/workspace/local_data/kcity_hdmap','/workspace/local_data/kcity_mgeo')
  body=(morai_sonata_collision_envelope() if summary['s4_parameters']['vehicle_geometry_profile']=='morai_sonata_collision_envelope' else sonata_geometry())
  surveyed_file=summary['s4_parameters'].get('surveyed_road_file')
  if surveyed_file:
   from edgenode_planning.surveyed_road_artifact import load_artifact
   network.road_corridor=network.boundaries.road_surface_corridor(network)
   network.road_corridor=load_artifact(surveyed_file,
       summary['s4_parameters'].get('surveyed_road_sha256',''),network)
  if summary['s4_parameters'].get('normal_surveyed_center_correction_enabled'):
   # The integrated B-through-F node warms the immutable full mission before
   # callbacks start, then extends only failed optional center corrections.
   # Reproduce that exact map-only cache before checking a resumed suffix.
   warm=planner.plan_route(mission['route_start_link_id'],mission['route_node_ids'])
   if warm is None:raise RuntimeError('configured warm mission unavailable')
   correct_route(warm,network,body,surveyed_centering=True)
   if summary['s4_parameters'].get('phase_b_normal_tracking_clearance_enabled'):
    from edgenode_static20_experiment.normal_clearance import extend_normal_cache
    steering_bound=math.tan(
        summary['s4_parameters']['avoidance_max_front_steer_normalized']*
        summary['s4_parameters']['avoidance_max_wheel_angle_rad'])/body.wheelbase_m
    baseline_physical_margin=(
        summary['s4_parameters']['avoidance_tracking_limit_m']+
        2.*summary['s4_parameters']['avoidance_obstacle_margin_m'])
    physical_margin=(baseline_physical_margin+
        summary['s4_parameters']['avoidance_observation_padding_m'])
    extend_normal_cache(network,body,physical_margin=physical_margin,
        fallback_physical_margin=baseline_physical_margin,
        steering_curvature_limit=steering_bound)
  expected_route=correct_route(route,network,body,
      surveyed_centering=summary['s4_parameters'].get('normal_surveyed_center_correction_enabled',False))
  summary['normal_merge_corrections']=expected_route['normal_merge_corrections']
  summary['normal_center_corrections']=expected_route.get('normal_center_corrections',[])
 assert n.paths['global_path']==expected_route['points'],'runtime path must match exact saved mission suffix or independently recomputed surveyed merge'
 summary['preflight']=n.snapshot();summary['parameters_trial']=n.parameters()
 if new_actor is not None:summary['obstacle_state']=call('actor.Actor','GetActorState',new_actor)
 if not a.minimal_evidence:
  (a.output/'preflight.json').write_text(json.dumps(summary,indent=2))
  (a.output/'global-path.json').write_text(json.dumps(n.paths['global_path']))
  (a.output/'initial-lidar.json').write_text(json.dumps(n.solids))
 route_index=PolylineIndex(route['points'])
 if a.tracking_only_seconds:
  # SetVelocity changes initial velocity only; NPC AI can accelerate again.
  # The SDK specifies this dynamics speed limit in m/s.
  limit=call('actor.Actor','SetVehicleDynamicsSpeedLimit',dict(actor_info=new_actor,
              speed_limiter=True,speed_limit=a.actor_motion_kmh/3.6,reset=False))
  if limit.get('status')!='STATUS_CODE_SUCCESS':raise RuntimeError('NPC speed limit unavailable: '+str(limit))
  summary['npc_motion_setup']=[limit,call('actor.Actor','SetPause',dict(actor_info=new_actor,enable=False))]
 started=time.monotonic();summary['drive_started_ros_ns']=n.get_clock().now().nanoseconds
 actuator_guard=ActuatorAcknowledgement();actuator_next=0.
 phases=[];path_fingerprints={};seen_return=False;seen_avoid=False;sensor_wait_started=None;normal_since=None;goal_hold_since=None;safe_stop_since=None
 n.set_parameters_remote({'enable_drive':a.tracking_only_seconds is None})
 duration=a.tracking_only_seconds or a.seconds;moving_match_sources=set()
 n._collision_seen=False
 while time.monotonic()-started<duration:
  n.spin(.05);n.admit_latest_supervision();row=n.record(started);stored=evidence_row(row);rows.append(stored);v=n.values;debug=v.get('/planning/avoidance_debug',{});stage=debug.get('stage');state=debug.get('state')
  selection=v.get('/behavior/selected_module',{})
  selected_module=(selection.get('selected_module')
      if isinstance(selection,dict) else None)
  behavior_stage=('STATIC_AVOIDANCE'
      if selected_module=='phase_b_static' else stage)
  if bag is not None and bag.poll() is not None:raise RuntimeError('rosbag recorder exited during trial')
  writer.emit('samples',stored)
  if a.verify_actual_actuator and time.monotonic()>=actuator_next:
   originals=n.take_actuator_commands()
   request_ns=n.get_clock().now().nanoseconds
   request_monotonic=time.monotonic()
   actual=call('actor.Actor','GetActorState',ego['actor_info'])
   now=time.monotonic();actuator_next=now+.2
   row['actual_actuator']=dict(ros_ns=n.get_clock().now().nanoseconds,
       state=actual,command=dict(v['/ctrl_cmd']),
       command_request_ros_ns=request_ns,
       published_commands=[dict(source_ns=stamp,command=command)
                           for stamp,command in originals])
   if stored is not row:stored['actual_actuator']=row['actual_actuator']
   causal=[(request_monotonic+(stamp-request_ns)/1e9,command)
           for stamp,command in originals if stamp<=request_ns]
   reason=actuator_guard.observe_published(now,causal,actual)
   if reason:
    summary['actual_actuator_failure']=dict(row['actual_actuator'],reason=reason)
    n.set_parameters_remote({'enable_drive':False})
    summary['immediate_fault_ros_stop_requested']=dict(
        ros_ns=n.get_clock().now().nanoseconds,sdk_ego_control_used=False)
    raise RuntimeError(reason)
  if not phases or phases[-1]!=behavior_stage:phases.append(behavior_stage)
  for key,points in n.paths.items():
   if key in ('global_path','control_local_path') or not points:continue
   payload=json.dumps(points);fingerprint=hashlib.sha256(payload.encode()).hexdigest()
   if fingerprint not in path_fingerprints:path_fingerprints[fingerprint]=dict(kind=key,t=row['t'],stage=stage,points=points)
  if not n.fresh():
   before=dict(n.snapshot()['ages_s']);n.admit_latest_supervision()
   row['observer_inbox_refresh']=dict(before_ages_s=before,after_ages_s=dict(n.snapshot()['ages_s']))
   if stored is not row:stored['observer_inbox_refresh']=row['observer_inbox_refresh']
   if not n.fresh():raise RuntimeError('live topic freshness failed after latest DDS admission')
   v=n.values;debug=v.get('/planning/avoidance_debug',{});stage=debug.get('stage');state=debug.get('state')
   selection=v.get('/behavior/selected_module',{})
   selected_module=(selection.get('selected_module')
       if isinstance(selection,dict) else None)
  if n.count_publishers('/ctrl_cmd')!=1:raise RuntimeError('duplicate/missing control publisher')
  if v['/collision_data']!=0 or n._collision_seen:raise RuntimeError('MORAI collision')
  if abs(v.get('/control/path_error',0.))>1.5:
   raise RuntimeError('control path error exceeds 1.5m')
  sensor=v['/planning/s4_sensor_state']
  if a.interrupt_perception and perception_paused_pid is None and row['t']>=3.:
   producers=[]
   for proc in Path('/proc').glob('[0-9]*'):
    try:argv=proc.joinpath('cmdline').read_bytes().split(b'\0')
    except (FileNotFoundError,PermissionError):continue
    if any(Path(os.fsdecode(token)).name=='lidar_obstacle_node' for token in argv if token):producers.append((int(proc.name),argv))
   if len(producers)!=1:raise RuntimeError('sensor interruption needs exactly one identified LiDAR producer')
   perception_paused_pid=producers[0][0]
   summary['sensor_interruption']=dict(pid=perception_paused_pid,command=[os.fsdecode(t) for t in producers[0][1] if t],
       pause_ros_ns=n.get_clock().now().nanoseconds,pause_t_s=row['t'],before=dict(sensor))
   os.kill(perception_paused_pid,signal.SIGSTOP)
  if a.expect_safe_stop:
   expected_state=(state in ('BLOCKED','SENSOR_HOLD') and v.get('/planning/fsm_state')=='EMERGENCY_STOP')
   expected_source=(bool(perception_paused_pid) and not sensor.get('ready') and
       ('TIMEOUT' in str(sensor.get('reason')) or 'STALE' in str(sensor.get('reason')))) if a.interrupt_perception else sensor.get('ready')
   physical=(v['/ego_vehicle_status']['speed_kmh']<=.15 and v.get('/planning/target_speed')==0.
       and v['/ctrl_cmd']['accel']==0. and v['/ctrl_cmd']['brake']>=.6)
   safe_stop_since=(safe_stop_since or time.monotonic()) if expected_state and expected_source and physical else None
   if safe_stop_since is not None and time.monotonic()-safe_stop_since>=2.:
    summary['safe_stop_observed']=dict(hold_s=time.monotonic()-safe_stop_since,observed_before_supervisor_stop=True,
        ros_ns=n.get_clock().now().nanoseconds,ego=dict(v['/ego_vehicle_status']),sensor=dict(sensor),
        command=dict(v['/ctrl_cmd']),fsm=v.get('/planning/fsm_state'),reason=debug.get('reason'),
        failure_context=debug.get('failure_context'),drive_enabled=n.parameters()['enable_drive'])
    summary['success']=True;summary['verification']='MORAI_AUTONOMOUS_SAFE_STOP';break
   if expected_state and expected_source:continue
  if sensor.get('latched_reason') and not a.tracking_only_seconds:raise RuntimeError('latched safety stop: '+sensor['latched_reason'])
  if not sensor.get('ready') and v.get('/planning/target_speed')!=0.:raise RuntimeError('sensor unavailable during motion command')
  if a.tracking_only_seconds:
   if v['/ego_vehicle_status']['speed_kmh']>=.2 or v['/ctrl_cmd']['accel']!=0. or v['/ctrl_cmd']['brake']<.6:
    raise RuntimeError('tracking-only Ego must remain disarmed and physically stopped')
   truth=call('actor.Actor','GetActorState',new_actor);row['actor_truth_audit_only']=truth
   if stored is not row:stored['actor_truth_audit_only']=truth
   position=truth['transform']['location'];tracks=v.get('/planning/traffic_tracks',{}).get('tracks',[])
   near=[t for t in tracks if math.hypot(t['center_xy'][0]-position['x'],t['center_xy'][1]-position['y'])<5.]
   moving_match_sources.update((t['id'],t['observed_ns']) for t in near if t['motion']=='MOVING' and t['age_s']<=.6)
   continue
  if state=='SENSOR_HOLD' and sensor_wait_started is None:sensor_wait_started=time.monotonic()
  if state not in ('SENSOR_HOLD','VALIDATING') and sensor.get('ready') and v.get('/planning/target_speed',0.)>0.:
   sensor_wait_started=None
  if sensor_wait_started is not None and time.monotonic()-sensor_wait_started>8.:
   raise RuntimeError('sensor recovery did not stabilize within trial supervision window')
  if state=='BLOCKED' and selected_module!='phase_b_static':
   raise RuntimeError('planner rejected: '+debug.get('reason',''))
  if debug.get('boundary_check_mode')=='avoidance' and debug.get('boundary_contact_reason'):
   raise RuntimeError('measured boundary contact: '+debug['boundary_contact_reason'])
  if a.autonomous_goal:
   goal=v.get('/planning/goal_state',{})
   arrived=(v.get('/planning/fsm_state')=='GOAL_REACHED' and goal.get('reached') is True
       and v.get('/ego_vehicle_status',{}).get('speed_kmh',float('inf'))<=.15
       and goal.get('position_error_m',float('inf'))<=.8
       and goal.get('heading_error_rad',float('inf'))<=math.radians(8.)
       and v.get('/planning/target_speed')==0.)
   goal_hold_since=(goal_hold_since or time.monotonic()) if arrived else None
   if goal_hold_since is not None and time.monotonic()-goal_hold_since>=5.:
    summary['autonomous_goal']=dict(goal,verified_hold_s=time.monotonic()-goal_hold_since,
        observed_before_supervisor_stop=True)
    summary['success']=True;break
  if a.follow_distance_m is not None and not a.expect_safe_stop:
   if v.get('/planning/fsm_state')=='EMERGENCY_STOP':
    raise RuntimeError('normal mission emergency stop: '+debug.get('reason','FSM_EMERGENCY_STOP'))
   summary['followed_distance_m']=route_index.project(v['pose'][:2])-a.start
   if summary['followed_distance_m']>=a.follow_distance_m:
    summary['success']=True;break
  if stage=='RETURN':seen_return=True
  if stage in ('AVOID_ENTRY','AVOID_HOLD') or selected_module=='phase_b_static':seen_avoid=True
  manager_handoff=(isinstance(selection,dict)
      and selection.get('reason') in (
          'STATIC_HANDOFF_COMPLETE','STATIC_AVOIDANCE_COMPLETE'))
  resumed=(seen_avoid and selected_module=='phase_a_normal'
   and (manager_handoff or stage=='NORMAL' and
        (debug.get('return_commits',0)>0 or debug.get('natural_rejoins',0)>0))
   and v.get('/planning/fsm_state')=='NORMAL_DRIVE' and v.get('/planning/target_speed',0.)>0.
   and v.get('/ego_vehicle_status',{}).get('speed_kmh',0.)>1. and sensor.get('ready'))
  normal_since=(normal_since or time.monotonic()) if resumed else None
  progress=route_index.project(v['pose'][:2])-a.start
  summary['followed_distance_m']=progress
  if not a.autonomous_goal and not a.expect_safe_stop and normal_since is not None and time.monotonic()-normal_since>=1. and progress>=a.minimum_progress_m:
   summary['normal_resumed_s']=time.monotonic()-normal_since;summary['success']=True;break
 else:
  if a.tracking_only_seconds:
   first=summary['obstacle_state']['transform']['location'];last=rows[-1]['actor_truth_audit_only']['transform']['location']
   distance=math.hypot(last['x']-first['x'],last['y']-first['y'])
   summary['tracking_measurement']=dict(npc_displacement_m=distance,moving_match_frames=len(moving_match_sources))
   summary['success']=distance>1. and len(moving_match_sources)>=5
   if not summary['success']:raise RuntimeError('moving NPC tracking did not meet measurement criterion')
  else:raise RuntimeError('avoid/return timeout')
 summary['phases']=phases;summary['candidate_and_selected_paths']=path_fingerprints
except BaseException as error:
 summary['error']=str(error) or type(error).__name__
finally:
 # A second interrupt must not abort the physical stop/scene restoration.
 for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,signal.SIG_IGN)
 if summary.get('success') and not summary.get('error') and a.follow_distance_m is not None and not a.expect_safe_stop:
  summary['distance_target_reached_ros_ns']=n.get_clock().now().nanoseconds
  try:
   summary['planned_follow_stop']=n.finish_follow_segment(started,rows)
   summary['followed_through_planned_stop_m']=route_index.project(n.values['pose'][:2])-a.start
  except Exception as error:
   summary['planned_follow_stop']=getattr(n,'planned_follow_stop',None)
   summary['success']=False;summary['error']='planned follow stop: '+str(error)
 summary['supervisor_stop_requested_ros_ns']=n.get_clock().now().nanoseconds
 try:
  if a.verify_actual_actuator and ego is not None:
   summary['actual_ack_supervised_stop']=stop_with_actual_ack(
       n,ego['actor_info'],call)
   summary['stop_confirmed']=summary['actual_ack_supervised_stop']['success']
  else:summary['stop_confirmed']=n.stop()
 except Exception as error:summary['stop_error']=str(error)
 if a.verify_actual_actuator:
  try:
   summary['actual_actuator_after_stop']=call(
       'actor.Actor','GetActorState',ego['actor_info'])
   if not neutral_stopped_with_brake(summary['actual_actuator_after_stop']):
    summary['stop_confirmed']=False
    summary['stop_error']='실제 MORAI 제동·정지 ACK 실패'
  except Exception as error:
   summary['stop_confirmed']=False;summary['stop_error']=str(error)
 if perception_paused_pid is not None:
  summary['before_perception_resume']=n.snapshot()
  try:
   os.kill(perception_paused_pid,signal.SIGCONT)
   summary['sensor_interruption']['resume_ros_ns']=n.get_clock().now().nanoseconds
   n.spin(3.)
  except Exception as error:summary['perception_resume_error']=str(error)
 summary['before_restore']=n.snapshot();summary['candidate_and_selected_paths']=path_fingerprints
 if rows:
  summary['peak_speed_kmh']=max(r['values'].get('/ego_vehicle_status',{}).get('speed_kmh',0.) for r in rows)
  summary['max_control_path_error_m']=max(abs(r['values'].get('/control/path_error',0.)) for r in rows)
  phase_values=[]
  for row in rows:
   values=row['values'];selection=values.get('/behavior/selected_module',{})
   selected=(selection.get('selected_module')
       if isinstance(selection,dict) else None)
   value=('STATIC_AVOIDANCE' if selected=='phase_b_static'
       else values.get('/planning/avoidance_debug',{}).get('stage'))
   if not phase_values or phase_values[-1]!=value:phase_values.append(value)
  summary['phases']=phase_values
 try:
  if not summary.get('stop_confirmed'):raise RuntimeError('restoration requires confirmed stationary Ego')
  # Restore the node's runtime mission before any actor-pose retry.  Pose
  # confirmation can fail by a few centimetres even though Ego is safely
  # stopped; that must not leak a one-link trial suffix into the next run.
  if original is not None and mission is not None:
   n.reset();n.set_parameters_remote(dict(mission,enable_drive=False,cruise_speed_kmh=original['cruise_speed_kmh'],sharp_curve_speed_kmh=original['sharp_curve_speed_kmh'],drive_duration_sec=original['drive_duration_sec']));n.spin(.8);n.reset()
  summary['trial_actors_cleanup']=[]
  for actor in spawned_actors:
   actual=call('actor.Actor','GetActorState',actor);reply=call('actor.Actor','DestroyActor',actor)
   summary['trial_actors_cleanup'].append(dict(state=actual,destroy=reply))
  if ego is not None:
   desired=ego['transform'];target=json.loads(json.dumps(desired))
   origin=json.load(open('/workspace/local_data/kcity_mgeo/global_info.json'))['local_origin_in_global']
   lon,lat=Transformer.from_crs(32652,4326,always_xy=True).transform(desired['location']['x']+origin[0],desired['location']['y']+origin[1])
   target['rotation']['z']+=math.degrees(grid_convergence(Proj(32652),lon,lat))
   restoration=[]
   for attempt in range(6):
    reply=relocate_ego_ros(n,target)
    n.spin(.8)
    actual=call('actor.Actor','GetActorState',ego['actor_info'])
    if a.verify_actual_actuator and not neutral_stopped_with_brake(actual):
     raise RuntimeError('Ego pose restoration actual stop ACK failed')
    error=math.degrees(math.atan2(math.sin(math.radians(desired['rotation']['z']-actual['transform']['rotation']['z'])),math.cos(math.radians(desired['rotation']['z']-actual['transform']['rotation']['z']))))
    restoration.append(dict(reply=reply,yaw_error_deg=error,actual=actual,
        ego_control='ROS2_CTRL_CMD_AND_MULTI_EGO_SETTING_PLACEMENT'))
    actual_location=actual['transform']['location']
    position_error=math.hypot(actual_location['x']-desired['location']['x'],actual_location['y']-desired['location']['y'])
    if abs(error)<.02 and position_error<.05:break
    target['rotation']['z']+=error
   if abs(error)>=.02 or position_error>=.05:raise RuntimeError('Ego pose restoration not confirmed')
   summary['restore_ego']=restoration
  n.spin(3.)
  if a.verify_actual_actuator:
   summary['actual_ack_final_stop']=stop_with_actual_ack(
       n,ego['actor_info'],call)
   summary['final_stop_confirmed']=summary['actual_ack_final_stop']['success']
  else:summary['final_stop_confirmed']=n.stop()
  if a.verify_actual_actuator:
   summary['final_actual_actuator']=call(
       'actor.Actor','GetActorState',ego['actor_info'])
   summary['final_stop_confirmed']=(summary['final_stop_confirmed'] and
       neutral_stopped_with_brake(summary['final_actual_actuator']))
  n.wait(n.fresh);summary['final_parameters']=n.parameters();summary['final']=n.snapshot();summary['actors_after']=call('actor.Actor','GetAllActorsState',dict(vehicle=True,pedestrian=True,obstacle=True));summary['restored']={x['actor_info']['id']['value'] for x in summary['actors_after']['states']}==initial_ids
  after={x['actor_info']['id']['value']:x for x in summary['actors_after']['states']}
  errors={}
  for actor in inventory['states']:
   key=actor['actor_info']['id']['value'];before=actor['transform'];current=after[key]['transform']
   xy=math.hypot(before['location']['x']-current['location']['x'],before['location']['y']-current['location']['y'])
   yaw=abs(math.degrees(math.atan2(math.sin(math.radians(before['rotation']['z']-current['rotation']['z'])),math.cos(math.radians(before['rotation']['z']-current['rotation']['z'])))))
   errors[key]=dict(position_xy_m=xy,yaw_deg=yaw)
  summary['restoration_errors']=errors
  summary['restored']=summary['restored'] and summary['final_stop_confirmed'] and all(v['position_xy_m']<.05 and v['yaw_deg']<.02 for v in errors.values())
 except Exception as error:summary['restore_error']=str(error)
 summary['saved_route_unchanged']=saved_hash==hashlib.sha256(saved.read_bytes()).hexdigest()
 if bag is not None:
  if bag.poll() is None:
   os.killpg(bag.pid,signal.SIGINT)
   try:bag.wait(timeout=15.)
   except subprocess.TimeoutExpired:
    bag.terminate();bag.wait(timeout=5.)
  summary['rosbag_exit_code']=bag.returncode
  summary['rosbag_metadata_present']=(a.output/'bag'/'metadata.yaml').exists()
 if bag_log is not None:bag_log.close()
 try:writer.close()
 except Exception as error:summary['recorder_error']=str(error);summary['success']=False
 summary['observer_inbox_refresh_events']=[dict(t_s=row['t'],**row['observer_inbox_refresh']) for row in rows if 'observer_inbox_refresh' in row]
 (a.output/'summary.json').write_text(json.dumps(summary,indent=2))
 if not a.minimal_evidence:
  (a.output/'samples-finalized.jsonl').write_text(''.join(
      json.dumps(evidence_row(row))+'\n' for row in rows))
 print(json.dumps({k:v for k,v in summary.items() if k not in ('actors_before','actors_after','preflight','candidate_and_selected_paths','before_restore','final','ego_before','obstacle_state')}),flush=True)
 if n.actuator_observer is not None:n.actuator_observer.destroy_node()
 n.destroy_node();rclpy.shutdown()
raise SystemExit(0 if summary.get('success') and summary.get('restored') else 1)
