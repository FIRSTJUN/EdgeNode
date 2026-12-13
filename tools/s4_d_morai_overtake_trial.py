"""Reuse the checkpoint's stopped, isolated MORAI trial and restore its state.

Run from the sourced Dev Container with the existing stack. No nodes or Docker
containers are launched. Only the temporary actor is removed after the trial.
"""
import argparse,hashlib,json,math,signal,sys,time,subprocess,os,tarfile,shutil
from pathlib import Path
sys.path[:0]=['/workspace/tools','/tmp','/tmp/edgenode_morai_grpc']
from edgenode_morai_grpc_client import call
from morai_drive import Monitor,rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import (qos_profile_sensor_data,QoSProfile,ReliabilityPolicy,
    DurabilityPolicy)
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
from s4_d_startup_validation import stationary_startup_validation,DepartureObservation
from s4_d_actor_identity import resolve_spawned_actor
from s4_d_departure_admission import (await_departure_admission,
    await_tracking_motion_permission,DepartureAdmissionError,
    MotionPermissionAdmissionError,tracking_motion_permission_token,
    phase_f_raw_normal_motion_permitted,verify_planning_identity)
from s4_d_samples import finalize_samples
from s4_d_actuator_ack import (ActuatorAcknowledgement,
    neutral_stopped_with_brake,neutral_stop_command_acknowledged)
from s4_d_actual_stop import stop_with_actual_ack
from s4_d_actor_truth import time_matched_inventory
from s4_d_interface_guard import verify_process_ipv4
from s4_d_goal_observation import GoalObservation

ACTUATOR_COMMAND_DEPTH = 64
NPC_ROUTE_SPEED_HOLD_PERIOD_S = .05
p=argparse.ArgumentParser();p.add_argument('--link',required=True);p.add_argument('--start',type=float,required=True);p.add_argument('--obstacle',type=float);p.add_argument('--obstacle-yaw-deg',type=float,default=0.);p.add_argument('--output',type=Path,required=True)
p.add_argument('--follow-distance-m',type=float,help='Follow this saved-route distance without spawning an obstacle')
p.add_argument('--autonomous-goal',action='store_true',help='Require production GOAL_REACHED and five seconds of measured stop; supervisor never commands approach deceleration')
p.add_argument('--expect-safe-stop',action='store_true',help='Observe an armed autonomous safety stop and two seconds of physical stop before supervisor cleanup')
p.add_argument('--interrupt-perception',action='store_true',help='With expected safe stop, reversibly pause the sole LiDAR producer after three seconds; always resume during cleanup')
p.add_argument('--obstacle-link',help='Place the primary obstacle on this link instead of the start link')
p.add_argument('--obstacle-lateral-m',type=float,default=0.,help='Signed map-tangent lateral displacement, left positive')
p.add_argument('--obstacle-scale',type=float,default=1.,help='Independent XY Actor scale; uniform unless height is overridden; never supplied to Planning')
p.add_argument('--obstacle-height-scale',type=float,help='Independent height scale for tall narrow static test objects')
p.add_argument('--minimum-progress-m',type=float,default=0.,help='Keep supervising through NORMAL resumes until this route distance is travelled')
p.add_argument('--alternate-goal-node',help='Temporary directed MGeo route from the trial link to this goal; saved mission file is preserved')
p.add_argument('--tracking-only-seconds',type=float,help='Keep Ego disarmed while measuring a moving temporary NPC')
p.add_argument('--actor-motion-kmh',type=float,default=0.)
p.add_argument('--npc-model',default='2014_Kia_K7',help='Actual MORAI NPC model; setup/audit only, never a Planning input')
p.add_argument('--npc-route-with-ego',action='store_true',
 help='Fix the temporary NPC to the same explicit MGeo link sequence as Ego; experiment setup only')
p.add_argument('--tracking-ego-drive',action='store_true')
p.add_argument('--stationary-startup-validation-seconds',type=float,default=0.,help='At most3s of sensor-ready validation before any departure; all samples remain recorded')
p.add_argument('--stationary-npc',action='store_true')
p.add_argument('--bus-stop-trial',action='store_true',
 help='E trial: require a stationary bus-equivalent body to use preserved B static ENTRY/HOLD/RETURN while C/D health gates stay live')
p.add_argument('--phase-f-mixed-traffic',action='store_true',
 help='F trial: require a 60 km/h NORMAL segment, measured deceleration, 60 km/h rear proof, multiple moving NPC tracks, D overtake/return and high-speed NORMAL resume')
p.add_argument('--phase-f-primary-staging',metavar='LINK:STATION:YAW_DEG',
 help='F-only: keep the primary NPC paused at a downstream staging pose, then place it at --obstacle after measured 55 km/h NORMAL; deployment requires at least 40 m route gap')
p.add_argument('--phase-f-deployment-gap-m',type=float,
 help='F-only: after high-speed NORMAL, delay deployment until the measured saved-route gap is at most this value; the existing 40 m minimum still applies')
p.add_argument('--fixed-static-episodes',action='store_true',
 help='Fixed-demo only: allow preserved B static ENTRY/HOLD/RETURN episodes before the required D/F overtake')
p.add_argument('--additional-motion-kmh',action='append',type=float,default=[])
p.add_argument('--occlusion-at-s',type=float)
p.add_argument('--occlusion-duration-s',type=float,default=.7)
p.add_argument('--additional-obstacle',action='append',default=[],metavar='LINK:STATION:YAW_DEG[:LATERAL_M[:SCALE]]',
 help='Additional independent actors; used only for placement and post-run audit')
p.add_argument('--approach-speed-kmh',type=float,default=10.)
p.add_argument('--seconds',type=float,default=100.)
p.add_argument('--record-bag',action='store_true')
p.add_argument('--verify-actual-actuator',action='store_true',help='ROS 명령과 MORAI 실제 가속·브레이크를 비교하고 불일치 시 시험 중단')
p.add_argument('--evidence-format',choices=('legacy','native_compact'),default='legacy',help='D-only new capture format; original bytes verified, no existing evidence replaced')
p.add_argument('--ray-authoritative-raw',action='store_true',
 help='D-only opt-in: keep exact front/rear raw CDR in verified ray evidence and omit only duplicate raw PointCloud2 rosbag topics')
p.add_argument('--ray-evidence-format',choices=('match_bag','exact_files'),default='match_bag',
 help='D-only ray archive representation; exact_files removes live zstd work while the native_compact rosbag remains unchanged')
p.add_argument('--minimal-evidence',action='store_true',
 help='Development run: no source archives or full snapshots; keep only compact FSM, safety, control and tracking state')
p.add_argument('--expect-follow',action='store_true',help='Require NORMAL moving follow for the requested duration; do not count it as a completed overtake')
p.add_argument('--normal-resume-seconds',type=float,default=3.,help='Continuous post-return NORMAL driving required for D qualification')
p.add_argument('--normal-speed-floor-kmh',type=float,default=18.,help='Post-return measured and commanded speed floor in the straight D20 trial')
p.add_argument('--prepare-before-spawn',action='store_true',
 help='Record the ready native candidate bank at the start pose before placing the obstacle')
a=p.parse_args()
if not 0.<=a.stationary_startup_validation_seconds<=3. or a.stationary_startup_validation_seconds and not a.tracking_ego_drive:p.error('stationary startup validation is only for driving trials, at most3s')
if not a.tracking_only_seconds:p.error('D runner requires --tracking-only-seconds')
if a.tracking_ego_drive and not a.verify_actual_actuator:
 p.error('D tracking drive requires live MORAI actuator acknowledgement')
if a.npc_route_with_ego and (not a.tracking_ego_drive or a.stationary_npc):
 p.error('NPC route fixing requires an armed moving-NPC trial')
if a.bus_stop_trial and (not a.tracking_ego_drive or not a.stationary_npc or
  a.actor_motion_kmh!=0. or a.obstacle is None or a.obstacle_scale<1.5):
 p.error('E bus-stop trial requires an armed stationary NPC with footprint scale >= 1.5 and zero actor motion')
if a.phase_f_mixed_traffic and (not a.tracking_ego_drive or a.stationary_npc or
  a.bus_stop_trial or a.obstacle is None or a.actor_motion_kmh<=0. or
  a.approach_speed_kmh<59. or not a.additional_obstacle):
 p.error('F mixed traffic requires armed moving primary/additional NPCs and a 60 km/h NORMAL target')
if a.phase_f_primary_staging and not a.phase_f_mixed_traffic:
 p.error('delayed primary staging is only valid for F mixed traffic')
if a.phase_f_deployment_gap_m is not None and (not a.phase_f_primary_staging or
 not math.isfinite(a.phase_f_deployment_gap_m) or a.phase_f_deployment_gap_m<40.):
 p.error('phase-F deployment gap requires delayed staging and must be finite and at least 40 m')
if a.fixed_static_episodes and not a.phase_f_mixed_traffic:
 p.error('fixed static episodes are only valid for the combined Phase-F demo')
if not math.isfinite(a.normal_resume_seconds) or a.normal_resume_seconds<1. or not math.isfinite(a.normal_speed_floor_kmh) or a.normal_speed_floor_kmh<=0:p.error('positive normal speed floor and at least one second NORMAL hold required')
if len(a.additional_motion_kmh)!=len(a.additional_obstacle):p.error('one speed per additional NPC required')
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
if a.tracking_only_seconds is not None and (a.obstacle is None or not math.isfinite(a.tracking_only_seconds) or a.tracking_only_seconds<=0 or not math.isfinite(a.actor_motion_kmh) or (a.actor_motion_kmh<=0 and not a.stationary_npc)):p.error('tracking requires an obstacle, positive duration and NPC speed')
if a.actor_motion_kmh and a.tracking_only_seconds is None:p.error('moving NPC currently requires --tracking-only-seconds')
if not all(math.isfinite(v) and v>0 for v in (a.approach_speed_kmh,a.seconds)):p.error('positive finite speed and duration required')
if a.ray_authoritative_raw and (not a.record_bag or a.evidence_format!='native_compact'):
 p.error('--ray-authoritative-raw requires --record-bag --evidence-format native_compact')
if a.ray_evidence_format!='match_bag' and not a.ray_authoritative_raw:
 p.error('--ray-evidence-format exact_files is only valid with --ray-authoritative-raw')
a.output.mkdir(exist_ok=False)
writer=JsonlWriter(a.output)
def compact_sample(row):
 values=row.get('values',{})
 topics=('/ego_vehicle_status','/ctrl_cmd','/planning/target_speed',
         '/planning/fsm_state','/planning/drive_status','/planning/map_match_status',
         '/planning/s4_sensor_state','/planning/avoidance_debug',
         '/dynamic_tracking/tracks','/control/path_error','/collision_data','pose')
 compact_values={key:values[key] for key in topics if key in values}
 tracks=compact_values.get('/dynamic_tracking/tracks')
 if isinstance(tracks,dict):
  compact_tracks={key:tracks[key] for key in
      ('schema_version','mode','tracker_session_id','ready','reason','source_stamp_ns',
       'published_ns','source_age_s') if key in tracks}
  compact_tracks['tracks']=[{key:track[key] for key in
      ('id','center_xy','velocity_xy_mps','speed_mps','motion','motion_sigma_mps',
       'observed_ns','age_s','missed','frames','usable','road_motion_conditioned',
       'vehicle_length_model_m','vehicle_width_model_m','velocity_valid',
       'stationary_partial_view_hypothesis','stationary_support_tolerance_m',
       'heading_rad') if key in track} |
      ({'lane_link_id':track.get('lane',{}).get('link_id')}
       if track.get('lane') else {}) for track in tracks.get('tracks',[])]
  compact_values['/dynamic_tracking/tracks']=compact_tracks
 debug=compact_values.get('/planning/avoidance_debug')
 if isinstance(debug,dict):
  core={key:debug[key] for key in
      ('state','stage','blocked','reason','selected_strategy','selected_side',
       'selected_mode','speed_cap_kmh','entry_commits','return_commits',
       'natural_rejoins','dynamic_completed','boundary_contact_reason',
       'clearance_m','work_timing_ms','candidate_set_id','candidate_count',
       'candidate_rejection_counts') if key in debug}
  dynamic=debug.get('dynamic_debug')
  if isinstance(dynamic,dict):
   core['dynamic_debug']={key:dynamic[key] for key in
       ('decision','reason','proposal_rejected','geometry_preparation_pending',
        'prepared_geometry_rejections','prepared_geometry_options',
        'stationary_fragment_dispatch','actual_estimated_front_gap_m',
        'live_prediction','tracking_reacquisition','kinematic_time_ready',
        'time_warmup_longitudinal_proof','normal_follow_safety',
        'normal_follow_distance_context','phase_f_adjacent_traffic',
        'phase_f_known_lead_follow',
        'current_parallel_reservation','current_completion_space',
        'entry_speed_completion_space','entry_speed_rear_coverage',
        'entry_command_rear_coverage','entry_command_regulation',
        'proposal_kinematic_recovery',
        'phase_f_recovery_rear_window',
        'admission_timing_ms','owner_regenerated_geometry',
        'final_rear_available_source_reserve_s',
        'final_rear_required_source_reserve_s',
        'final_rear_measured_proof_budget_s',
        'latest_rear','final_rear')
       if key in dynamic}
   prepared=dynamic.get('prepared_geometry_checks')
   if isinstance(prepared,list):
    core['dynamic_debug']['prepared_geometry_rejections']=[
        {key:check[key] for key in
         ('lane','clearance_offset_m','rejected','rejected_primitive')
         if key in check}
        for check in prepared if isinstance(check,dict)]
   options=dynamic.get('prepared_geometry_options')
   if isinstance(options,list):
    core['dynamic_debug']['prepared_geometry_options']=[
        {key:option[key] for key in
         ('lane','hops','pair','exit_reason') if key in option}
        for option in options if isinstance(option,dict)]
  compact_values['/planning/avoidance_debug']=core
 compact={'t':row.get('t'),'values':compact_values}
 if 'observer_inbox_refresh' in row:
  compact['observer_inbox_refresh']=row['observer_inbox_refresh']
 if 'actor_truth_audit_only' in row:
  truth=row['actor_truth_audit_only'];vehicle=truth.get('vehicle_state',{})
  compact['actor_truth_audit_only']=dict(actor_info=truth.get('actor_info'),
      transform=truth.get('transform'),velocity=truth.get('velocity'),
      global_velocity=truth.get('global_velocity'),
      vehicle_state={key:vehicle[key] for key in
          ('brake','gear_mode','current_link_info') if key in vehicle})
 for key in ('tracking_permission_runtime_age_s','tracking_health_age_s',
             'phase_f_raw_normal_motion_permission',
             'tracking_permission_second_admission'):
  if key in row:compact[key]=row[key]
 return compact
def trial_route(planner,saved):
 if a.alternate_goal_node:
  route=planner.plan_route(a.link,[a.alternate_goal_node])
  if not route:raise RuntimeError('alternate trial requires a connected directed MGeo route')
  return dict(route,remaining_waypoints=[a.alternate_goal_node])
 full=yaml.safe_load(saved.read_text())
 return mission_suffix(planner,full.get('start_link_id') or 'A219BS010380',full['waypoint_node_ids'],a.link)
def relocate_ego_ros(monitor,transform):
 """Place Ego through MORAI's ROS-native AUTO-mode interface.

 ``Actor.SetTransform`` clears the currently applied actuator in this MORAI
 build and can leave the ROS ``/ctrl_cmd`` session detached.  MultiEgoSetting
 is the simulator's user-to-simulator pose input and is already consumed by
 both MORAI and Localization, so positioning no longer changes control owner.
 """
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
 raise RuntimeError('Ego preparation relocation not confirmed while stationary')
class Recorder(Monitor):
 def __init__(self):
  super().__init__(reliable_supervision=True);self.paths={};self.solids=[]
  self.ego_unique_id=None
  self.native_ego_setting_pub=self.create_publisher(
      MultiEgoSetting,'/multi_ego_setting',1)
  self.actuator_observer=None
  if a.verify_actual_actuator:
   # This observer stays outside the executor so DDS origin timestamps remain
   # available when taking every command for the acknowledgement window.
   self.actuator_observer=rclpy.create_node('d_actuator_command_history')
   self.actuator_history=self.actuator_observer.create_subscription(
       CtrlCmd,'/ctrl_cmd',lambda _:None,
       QoSProfile(depth=ACTUATOR_COMMAND_DEPTH,reliability=ReliabilityPolicy.RELIABLE))
  self._candidate_key=None;self._candidate_ref=None;self._candidate_serial=0;self._candidate_counts={}
  self._authoritative_pointer_records={'rear':[],'main':[]};self._authoritative_pointer_errors=[]
  self._authoritative_pointer_min_source_ns=None
  supervision_qos=QoSProfile(depth=8,reliability=ReliabilityPolicy.RELIABLE)
  if a.ray_authoritative_raw:
   pointer_qos=QoSProfile(depth=32,reliability=ReliabilityPolicy.RELIABLE)
   for role,topic in (('rear','/dynamic_overtake/rear_raw_cloud'),
                      ('main','/dynamic_overtake/paired_main_raw_cloud')):
    self.create_subscription(String,topic,lambda m,r=role,t=topic:self.raw_pointer(r,t,m),pointer_qos)
  self.create_subscription(Float32,'/localization/grid_convergence_deg',lambda m:self.receive('/localization/grid_convergence_deg',m),qos_profile_sensor_data)
  self.create_subscription(String,'/perception/lidar_diagnostics',lambda m:self.receive('/perception/lidar_diagnostics',m),qos_profile_sensor_data)
  for topic,kind in [('/planning/goal_state',String),('/planning/normal_speed_debug',String),('/planning/diagnostics',String),
                     ('/planning/lane_candidates',String),
                     ('/control/lookahead_distance',Float32),('/control/pure_pursuit_steering',Float32)]:
   self.create_subscription(kind,topic,lambda m,t=topic:self.receive(t,m),qos_profile_sensor_data)
  for topic in ('/dynamic_tracking/tracks','/planning/phase_d_runtime'):
   self.create_subscription(String,topic,lambda m,t=topic:self.receive(t,m),supervision_qos)
  global_path_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
      durability=DurabilityPolicy.TRANSIENT_LOCAL)
  self.create_subscription(NavPath,'/planning/global_path',
      lambda m:self.path('global_path',m),global_path_qos)
  for key in ('avoidance_selected_path','avoidance_return_path'):
   self.create_subscription(NavPath,'/planning/'+key,
       lambda m,k=key:self.path(k,m),qos_profile_sensor_data)
  self.create_subscription(Odometry,'/localization/odometry',self.odom,qos_profile_sensor_data)
  self.create_subscription(PoseArray,'/planning/obstacles',self.solid,qos_profile_sensor_data)
 def receive(self,topic,m):
  super().receive(topic,m)
  departure=getattr(self,'_d_departure_observation',None)
  if departure is not None:departure.observe(topic,self.values[topic])
  if topic=='/ego_vehicle_status':
   self.ego_unique_id=m.unique_id
   self.values[topic]['front_steer_deg']=m.front_steer_angle
   self.values[topic]['source_stamp_ns']=m.header.stamp.sec*1_000_000_000+m.header.stamp.nanosec
  if topic=='/planning/local_path':self.path('control_local_path',m)
 def raw_pointer(self,role,topic,message):
  self.receive(topic,message)
  try:
   value=self.values[topic]
   record={key:value[key]for key in ('source_ns','sha256','bytes')}
   record['receipt_ros_ns']=self.get_clock().now().nanoseconds
   if type(record['source_ns'])is not int or type(record['bytes'])is not int:
    raise ValueError('pointer source and byte count must be integers')
   if (self._authoritative_pointer_min_source_ns is not None and
       record['source_ns']<self._authoritative_pointer_min_source_ns):return
   self._authoritative_pointer_records[role].append(record)
  except Exception as error:self._authoritative_pointer_errors.append(dict(role=role,error=repr(error)))
 def reset_authoritative_pointer_coverage(self,minimum_source_ns):
  self._authoritative_pointer_records={'rear':[],'main':[]};self._authoritative_pointer_errors=[]
  self._authoritative_pointer_min_source_ns=minimum_source_ns
 def path(self,k,m):self.paths[k]=[[p.pose.position.x,p.pose.position.y,p.pose.position.z] for p in m.poses]
 def solid(self,m):self.solids=[[[p.position.x,p.position.y] for p in m.poses[i:i+8]] for i in range(0,len(m.poses),8)]
 def odom(self,m):
  q=m.pose.pose.orientation;p=m.pose.pose.position;self.values['pose']=[p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))];self.received['pose']=time.monotonic()
 def wait(self,condition,seconds=12.):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   self.spin(.05)
   if condition():return
  keys=('/ego_vehicle_status','/ctrl_cmd','/collision_data',
      '/planning/target_speed','/planning/current_link',
      '/planning/fsm_state','/planning/map_match_status',
      '/planning/local_path','/planning/s4_sensor_state')
  raise RuntimeError('readiness condition timeout: '+json.dumps(dict(
      values={key:self.values.get(key) for key in keys},
      pose=self.values.get('pose'),
      ages_s={key:time.monotonic()-self.received.get(key,0.)
          for key in (*keys,'pose')}),separators=(',',':')))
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
   m,info=taken
   stamp=info.get('source_timestamp',0) if isinstance(info,dict) else getattr(info,'source_timestamp',0)
   if type(stamp) is not int or stamp<=0:
    raise RuntimeError('DDS actuator command source timestamp missing')
   commands.append((stamp,dict(accel=m.accel,brake=m.brake,steer=m.front_steer)))
  return commands
 def admit_latest_supervision(self):
  essential={'/ego_vehicle_status','/ctrl_cmd','/collision_data','/planning/target_speed',
      '/planning/s4_sensor_state','/planning/fsm_state','/planning/drive_status','/planning/map_match_status',
      '/planning/local_path','/planning/diagnostics','/planning/goal_state','/planning/avoidance_debug',
      '/dynamic_tracking/tracks','/planning/phase_d_runtime'}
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
   rows.append(compact_sample(row) if a.minimal_evidence else row)
   if not a.minimal_evidence:writer.emit('samples',row)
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
  debug.update(candidate_set_id=self._candidate_ref,candidate_count=len(candidates),
               candidate_rejection_counts=self._candidate_counts)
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
from s4_d_storage_guard import process_identity,signal_owned,started_child_identity
rclpy.init(signal_handler_options=SignalHandlerOptions.NO);n=Recorder();summary={};rows=[];path_fingerprints={};new_actor=None;spawned_actors=[];ego=None;original=None;mission=None;bag=None;bag_identity=None;bag_log=None;ray_archive=None;ray_identity=None;ray_archive_log=None;perception_paused_pid=None;native_build=None
recorder_identities={}
def record_owned_capture(child,argv,role):
 identity=started_child_identity(child,argv)
 assert role not in recorder_identities
 recorder_identities[role]=dict(identity=identity,launch_argv=argv,verified_ns=time.time_ns())
 with(a.output/'owned-recorder-identities.json').open('w')as stream:
  json.dump(recorder_identities,stream,indent=2);stream.flush();os.fsync(stream.fileno())
 return identity
def start_bag():
 global bag,bag_identity,bag_log,ray_archive,ray_identity,ray_archive_log,native_build
 if a.record_bag:
  topics=['/localization/source_time_diagnostics','/dynamic_overtake/imu_source_frame','/dynamic_overtake/imu_source_status','/dynamic_overtake/paired_main_raw_cloud','/dynamic_overtake/paired_roof_raw_cloud','/dynamic_overtake/coordinated_source_status','/dynamic_overtake/tracking_health','/dynamic_overtake/tracked_main_frame','/dynamic_overtake/rear_lidar_obstacle_node/detector_runtime','/dynamic_overtake/roof_front_lidar_obstacle_node/detector_runtime','/perception/rear_lidar_diagnostics','/control/phase_d_command_envelope','/perception/roof_front_lidar_frame','/perception/roof_front_lidar_diagnostics','/planning/roof_front_obstacles','/dynamic_overtake/rear_raw_cloud','/dynamic_overtake/rear_raw_transport_status','/dynamic_overtake/rear_ray_evidence','/dynamic_overtake/rear_scene','/lidar_rear/points','/perception/rear_lidar_frame','/perception/rear_lidar_status','/planning/rear_obstacles','/ego_vehicle_status','/ctrl_cmd','/localization/odometry','/control/path_error',
   '/control/lookahead_distance','/collision_data','/lidar/points','/Imu','/gps',
   '/perception/lidar_obstacle_count','/perception/lidar_obstacle_centers',
   '/perception/lidar_diagnostics','/perception/lidar_status','/perception/lidar_frame','/planning/obstacles',
   '/perception/lidar_points_map_xy','/perception/lidar_cluster_points_map_xy',
   '/planning/current_link','/planning/map_match_status','/planning/target_speed',
   '/planning/global_path','/planning/local_path','/planning/avoidance_debug',
   '/planning/s4_sensor_state','/planning/s4_distance_state','/planning/fsm_state',
   '/planning/drive_status','/planning/speed_mode','/localization/grid_convergence_deg',
   '/planning/diagnostics','/planning/goal_state','/planning/normal_speed_debug','/dynamic_tracking/tracks','/control/pure_pursuit_steering','/planning/lane_candidates','/planning/phase_d_runtime']
  from s4_d_authoritative_raw import select_bag_topics
  topics=select_bag_topics(topics,a.ray_authoritative_raw)
  bag_log=(a.output/'rosbag-console.log').open('w')
  ray_archive_log=(a.output/'ray-archive-console.log').open('x')
  compact=a.evidence_format=='native_compact'
  ray_compact=compact and a.ray_evidence_format=='match_bag'
  ray_argv=[sys.executable,str(Path(__file__).with_name('s4_d_ray_archive.py')),str(a.output/'ray-source-archive'),*(['--compact']if ray_compact else []),*(['--require-authoritative-raw']if a.ray_authoritative_raw else [])]
  ray_archive=subprocess.Popen(ray_argv,stdout=ray_archive_log,stderr=subprocess.STDOUT)
  ray_identity=record_owned_capture(ray_archive,ray_argv,'ray');summary['ray_recorder_identity']=ray_identity
  native_options=[];bag_env=None
  if compact:
   from s4_native_bag import recorder_environment
   from s4_d_capture_plugin import environment as capture_plugin_environment,FORMAT as capture_format
   bag_env,native_build=recorder_environment(a.output/'bag',a.output/'native-sqlite-byte-verification.jsonl')
   bag_env,plugin=capture_plugin_environment(bag_env)
   native_build=dict(native_build,file_compression_plugin=plugin)
   native_options=['--compression-mode','file','--compression-format',capture_format,'--compression-threads','1','--compression-queue-size','0','--max-bag-size',str(64*1024**2)]
  ros2_script=shutil.which('ros2')
  if ros2_script is None:raise RuntimeError('ROS2 recorder executable unavailable')
  bag_node_name='s4_d_bag_'+hashlib.sha256(f'{os.getpid()}:{time.time_ns()}'.encode()).hexdigest()[:16]
  bag_argv=[sys.executable,ros2_script,'bag','record',*native_options,'--node-name',bag_node_name,'-o',str(a.output/'bag'),*topics]
  bag=subprocess.Popen(bag_argv,stdout=bag_log,stderr=subprocess.STDOUT,start_new_session=True,env=bag_env)
  bag_identity=record_owned_capture(bag,bag_argv,'bag');summary['bag_recorder_identity']=bag_identity
  summary['bag_recorder_node_name']=bag_node_name
  summary['bag_process_started_ros_ns']=n.get_clock().now().nanoseconds
  summary['evidence_format']=a.evidence_format
  summary['raw_evidence_profile']=({'profile':'D_RAY_AUTHORITATIVE_RAW_V1','ray_representation':'native_cas'if ray_compact else'exact_files','omitted_rosbag_topics':['/lidar/points','/lidar_rear/points']}if a.ray_authoritative_raw else'DEFAULT_RAW_POINTCLOUD_IN_ROSBAG_AND_RAY_ARCHIVE')
  n.spin(2.)
  if bag.poll() is not None:raise RuntimeError('rosbag recorder failed to start')
  if process_identity(bag.pid)!=bag_identity or process_identity(ray_archive.pid)!=ray_identity:
   raise RuntimeError('Recorder executable identity changed before arming')
  if a.ray_authoritative_raw:
   from s4_d_authoritative_raw import (validate_live_status,
       validate_recorder_subscriptions,validate_prearm_pointer_coverage)
   deadline=time.monotonic()+12.;last_error=None
   while time.monotonic()<deadline:
    if bag.poll()is not None:raise RuntimeError('rosbag recorder exited before pointer admission')
    information={topic:n.get_subscriptions_info_by_topic(topic)for topic in
        ('/dynamic_overtake/rear_raw_cloud','/dynamic_overtake/paired_main_raw_cloud')}
    try:
     subscription_proof=validate_recorder_subscriptions(
         information,bag_node_name,ReliabilityPolicy.RELIABLE)
     break
    except ValueError as error:last_error=error;n.spin(.05)
   else:raise RuntimeError('owned recorder pointer subscription admission timeout: '+str(last_error))
   subscription_proof['admitted_ros_ns']=n.get_clock().now().nanoseconds
   summary['authoritative_raw_recorder_subscription_admission']=subscription_proof
   n.reset_authoritative_pointer_coverage(subscription_proof['admitted_ros_ns'])
   deadline=time.monotonic()+12.;last_error=None
   while time.monotonic()<deadline:
    if bag.poll()is not None or ray_archive.poll()is not None:
     raise RuntimeError('evidence recorder exited during pointer coverage admission')
    n.spin(.05)
    if n._authoritative_pointer_errors:
     raise RuntimeError('invalid authoritative pointer during pre-arm coverage: '+repr(n._authoritative_pointer_errors))
    now_ns=n.get_clock().now().nanoseconds
    try:
     pointer_proof=validate_prearm_pointer_coverage(n._authoritative_pointer_records,now_ns)
     live_proof=validate_live_status(a.output/'ray-source-archive',now_ns,
         expected_representation='native_cas'if ray_compact else'exact_files')
     break
    except (FileNotFoundError,ValueError) as error:last_error=error
   else:raise RuntimeError('authoritative pointer/source pre-arm coverage timeout: '+str(last_error))
   if process_identity(bag.pid)!=bag_identity or process_identity(ray_archive.pid)!=ray_identity:
    raise RuntimeError('Recorder executable identity changed during pointer admission')
   summary['authoritative_raw_pointer_prearm']=pointer_proof
   summary['authoritative_raw_prearm']=live_proof
saved=Path('/workspace/local_data/kcity_routes/kcity_demo_route.yaml');saved_hash=hashlib.sha256(saved.read_bytes()).hexdigest()
try:
 inventory=call('actor.Actor','GetAllActorsState',dict(vehicle=True,pedestrian=True,obstacle=True));summary['actors_before_first_service']=inventory;initial_ids={x['actor_info']['id']['value'] for x in inventory.get('states',[])}
 n.wait(n.fresh);n.spin(1.);assert n.stop() and n.count_publishers('/ctrl_cmd')==1
 original=n.parameters();names=['route_node_ids','route_start_link_id'];mission=dict(zip(names,map(parameter_value_to_python,n.call(n.getter,GetParameters.Request(names=names)).values)))
 summary['trial_spec']=dict(link=a.link,start_m=a.start,obstacle_m=a.obstacle,npc_model=a.npc_model,
  obstacle_yaw_deg=a.obstacle_yaw_deg,approach_speed_kmh=a.approach_speed_kmh,seconds=a.seconds,
  follow_distance_m=a.follow_distance_m,obstacle_link=a.obstacle_link or a.link,
  obstacle_lateral_m=a.obstacle_lateral_m,obstacle_scale=a.obstacle_scale,
  obstacle_height_scale=a.obstacle_height_scale if a.obstacle_height_scale is not None else a.obstacle_scale,
  minimum_progress_m=a.minimum_progress_m,additional_obstacles=a.additional_obstacle,
  alternate_goal_node=a.alternate_goal_node,
  prepare_before_spawn=a.prepare_before_spawn)
 summary['execution_argv']=list(sys.argv)
 summary['trial_spec']['autonomous_goal']=a.autonomous_goal
 summary['trial_spec'].update(normal_resume_seconds=a.normal_resume_seconds,normal_speed_floor_kmh=a.normal_speed_floor_kmh,expect_follow=a.expect_follow,stationary_npc=a.stationary_npc,bus_stop_trial=a.bus_stop_trial,phase_f_mixed_traffic=a.phase_f_mixed_traffic,expect_safe_stop=a.expect_safe_stop,interrupt_perception=a.interrupt_perception,tracking_ego_drive=a.tracking_ego_drive,npc_route_with_ego=a.npc_route_with_ego,actor_motion_kmh=a.actor_motion_kmh,additional_motion_kmh=a.additional_motion_kmh,tracking_only_seconds=a.tracking_only_seconds,occlusion_at_s=a.occlusion_at_s,occlusion_duration_s=a.occlusion_duration_s)
 summary['trial_spec']['phase_f_primary_staging']=a.phase_f_primary_staging
 summary['trial_spec']['phase_f_deployment_gap_m']=a.phase_f_deployment_gap_m
 summary['trial_spec']['fixed_static_episodes']=a.fixed_static_episodes
 summary['verification']=('MORAI_F_60_MIXED_TRAFFIC_REQUIRED'
  if a.phase_f_mixed_traffic else
  ('MORAI_BUS_STOP_EQUIVALENT_OVERTAKE_REQUIRED'
   if a.bus_stop_trial else 'MORAI_DYNAMIC_OVERTAKE_REQUIRED'))
 names=['clipped_footprints','tiled_minimum_area_bounds','native_geometry','footprint_tile_size_m','publish_debug_clouds','time_aligned_obstacles','roi_max_x','ground_z_threshold','source_pair_wait_sec','source_pose_max_gap_sec']
 summary['perception_parameters']=dict(zip(names,map(parameter_value_to_python,n.call(
  n.create_client(GetParameters,'/lidar_obstacle_node/get_parameters'),GetParameters.Request(names=names)).values)))
 names=['avoidance_deceleration_mps2','avoidance_memory_merge_extent_m','avoidance_avoid_speed_kmh','s4_control_horizon_m','morai_unmarked_junction_experiment',
        'avoidance_continuous_lane_follow','avoidance_integrated_strategy','morai_surface_offset_experiment','morai_transient_sensor_recovery',
        'avoidance_optimize_entry_onset','avoidance_tracking_limit_m','planning_period_sec','static_avoidance_method',
        's4_atomic_sensor_frames','goal_approach_enabled','goal_deceleration_mps2',
        'vehicle_geometry_profile','normal_merge_correction_enabled','avoidance_search_budget_sec',
        'avoidance_normal_prediction_margin_m','normal_surveyed_center_correction_enabled',
        'normal_occlusion_speed_enabled','normal_occlusion_sensor_forward_m','surveyed_road_file','surveyed_road_sha256']
 names+=['avoidance_native_reference_rollout','avoidance_observed_union_memory','avoidance_native_obstacle_geometry']
 names+=['traffic_tracking_diagnostics_enabled']
 names+=['phase_f_dynamic_avoid_speed_kmh','phase_d_entry_speed_kmh',
         'phase_f_max_rear_traffic_speed_kmh']
 summary['s4_parameters']=dict(zip(names,map(parameter_value_to_python,n.call(n.getter,GetParameters.Request(names=names)).values)))
 f_dynamic_avoid_speed=summary['s4_parameters'].get(
  'phase_f_dynamic_avoid_speed_kmh') or summary['s4_parameters'][
   'avoidance_avoid_speed_kmh']
 summary['evidence_profile']='MINIMAL_DEVELOPMENT' if a.minimal_evidence else 'FULL_VALIDATION'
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
  summary['runtime_planning_files_sha256']={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in planning_implementation_files()}
  with tarfile.open(a.output/'runtime-planning-source.tar.gz','w:gz') as archive:
   for f in planning_implementation_files():archive.add(f,arcname='edgenode_planning/'+f.name)
 import edgenode_perception
 perception_source=Path(edgenode_perception.__file__).parent
 from edgenode_perception.provenance import implementation_files,implementation_manifest
 perception_files=implementation_manifest()
 if not a.minimal_evidence:summary['runtime_perception_files_sha256']=perception_files
 summary['expected_perception_implementation_sha256']=hashlib.sha256(json.dumps(perception_files,sort_keys=True).encode()).hexdigest()
 actual_perception=n.values.get('/perception/lidar_diagnostics',{}).get('implementation_sha256')
 summary['runtime_perception_implementation_sha256']=actual_perception
 if actual_perception!=summary['expected_perception_implementation_sha256']:
  raise RuntimeError('runtime Perception source fingerprint differs; reload the single stopped producer and Planning session')
 if not a.minimal_evidence:
  with tarfile.open(a.output/'runtime-perception-source.tar.gz','w:gz') as archive:
   for f in implementation_files():archive.add(f,arcname='edgenode_perception/'+f.name)
 summary['original_parameters']=original;summary['original_mission']=mission
 inventory=call('actor.Actor','GetAllActorsState',dict(vehicle=True,pedestrian=True,obstacle=True));summary['actors_before']=inventory
 ego=call('actor.Actor','GetActorState',dict(id={'value':'Ego'},object_type='OBJECT_TYPE_VEHICLE'))
 initial_ids={x['actor_info']['id']['value'] for x in inventory.get('states',[])}
 summary['expected_implementation_sha256']=implementation_sha256()
 summary['runtime_implementation_sha256']=n.values.get('/planning/avoidance_debug',{}).get('implementation_sha256')
 summary['planning_identity_verified_before_preparation']=verify_planning_identity(
     summary['expected_implementation_sha256'],summary['runtime_implementation_sha256'],n.values,
     prepare_before_spawn=a.prepare_before_spawn,alternate_goal_node=a.alternate_goal_node)
 planner=DijkstraPlanner('/workspace/local_data/kcity_mgeo');points=planner.links_by_id[a.link]['points'];xyz,tangent=sample(points,a.start)
 transform=dict(location=dict(x=xyz[0],y=xyz[1],z=xyz[2]+.35),rotation=dict(z=math.degrees(math.atan2(tangent[1],tangent[0]))))
 obstacle_transform=None
 if a.obstacle is not None:
  obstacle_xyz,obstacle_tangent=sample(planner.links_by_id[a.obstacle_link or a.link]['points'],a.obstacle)
  obstacle_xyz=[obstacle_xyz[0]-a.obstacle_lateral_m*obstacle_tangent[1],
                obstacle_xyz[1]+a.obstacle_lateral_m*obstacle_tangent[0],obstacle_xyz[2]]
  obstacle_transform=dict(location=dict(x=obstacle_xyz[0],y=obstacle_xyz[1],z=obstacle_xyz[2]+.35),rotation=dict(z=math.degrees(math.atan2(obstacle_tangent[1],obstacle_tangent[0]))+a.obstacle_yaw_deg))
 staging_transform=None;staging_link=None;staging_station=None;staging_yaw=None
 if a.phase_f_primary_staging:
  fields=a.phase_f_primary_staging.split(':')
  if len(fields)!=3:raise RuntimeError('F primary staging requires LINK:STATION:YAW_DEG')
  staging_link=fields[0];staging_station,staging_yaw=map(float,fields[1:])
  if (staging_link not in planner.links_by_id or
      not all(math.isfinite(value) for value in (staging_station,staging_yaw))):
   raise RuntimeError('F primary staging requires a valid link and finite station/yaw')
  staging_xyz,staging_tangent=sample(
      planner.links_by_id[staging_link]['points'],staging_station)
  staging_transform=dict(
      location=dict(x=staging_xyz[0],y=staging_xyz[1],z=staging_xyz[2]+.35),
      rotation=dict(z=math.degrees(math.atan2(
          staging_tangent[1],staging_tangent[0]))+staging_yaw))
 for actor in inventory.get('states',[]):
  if actor['actor_info']['id']['value']=='Ego':continue
  location=actor['transform']['location']
  for target in (transform,obstacle_transform,staging_transform):
   if target is None:continue
   assert math.hypot(target['location']['x']-location['x'],target['location']['y']-location['y'])>10.,'trial overlaps an original actor'
 summary['ego_before']=ego;summary['target']=transform;summary['obstacle_target']=obstacle_transform
 if staging_transform is not None:summary['phase_f_primary_staging_target']=staging_transform
 ego_physics=call('actor.Actor','SetPhysics',dict(
     actor_info=ego['actor_info'],enable=True))
 ego_unpause=call('actor.Actor','SetPause',dict(
     actor_info=ego['actor_info'],enable=False))
 if (ego_physics.get('status')!='STATUS_CODE_SUCCESS' or
     ego_unpause.get('status')!='STATUS_CODE_SUCCESS'):
  raise RuntimeError('Ego physics/pause state registration failed: '+
      str(dict(physics=ego_physics,unpause=ego_unpause)))
 summary['ego_execution_state']=dict(
     physics=ego_physics,unpause=ego_unpause,
     applied_before_ros_native_zero_velocity_relocation=True,
     ego_pose_or_motion_commanded=False)
 if a.prepare_before_spawn:
  # This is experiment placement only. The planner receives no actor location.
  (a.output/'recovery-journal.json').write_text(json.dumps(dict(summary,new_actors=[]),indent=2))
  summary['preparation_relocation'],summary['preparation_relocation_attempts']=relocate_stationary(
      n,ego['actor_info'],transform,a.verify_actual_actuator)
  n.wait(lambda:n.fresh() and n.stopped() and n.values.get('/planning/current_link')==a.link and 'pose' in n.values and math.dist(n.values['pose'][:2],xyz[:2])<.4,15.)
  n.reset()
  prepared_route=trial_route(planner,saved)
  n.set_parameters_remote(dict(route_start_link_id=a.link,route_node_ids=prepared_route['remaining_waypoints'],cruise_speed_kmh=a.approach_speed_kmh,sharp_curve_speed_kmh=min(30.,a.approach_speed_kmh),drive_duration_sec=a.seconds+30.,enable_drive=False))
  n.spin(.8);n.reset()
  n.wait(lambda:n.fresh() and n.stopped() and n.values.get('/planning/current_link')==a.link and n.values.get('/planning/fsm_state')=='READY' and n.values.get('/planning/avoidance_debug',{}).get('state') in ('NORMAL','DETECT') and n.values.get('/planning/map_match_status')=='MATCHED' and n.values.get('/planning/local_path',{}).get('points',0)>2 and n.values.get('/planning/s4_sensor_state',{}).get('ready'),90. if a.fixed_static_episodes else 30.)
  if (summary['s4_parameters'].get('static_avoidance_method')=='lane_candidates'
      and not a.fixed_static_episodes):
   n.wait(lambda:n.values.get('/planning/avoidance_debug',{}).get('lane_candidate_bank_ready'),15.)
  # WAIT_FOR_GLOBAL_PATH에는 실제 Planning 판정의 지문이 아직 없다.
  # 새 경로 READY 후, 장애물 생성·출발 전에 기존 지문 일치를 반드시 확인한다.
  prepared_identity=n.values.get('/planning/avoidance_debug',{}).get('implementation_sha256')
  verify_planning_identity(summary['expected_implementation_sha256'],prepared_identity,n.values)
  summary['runtime_implementation_sha256']=prepared_identity
  summary['planning_identity_verified_after_preparation']=True
  summary['candidate_preparation_before_spawn']=n.snapshot()
  summary['candidate_prepared_ros_ns']=n.get_clock().now().nanoseconds
 identifier='s4_generalized_'+str(time.time_ns());initial_ids={x['actor_info']['id']['value'] for x in inventory.get('states',[])};assert identifier not in initial_ids
 spawn=None
 if obstacle_transform is not None:
  spawn_transform=staging_transform or obstacle_transform
  summary['spawn_requested_ros_ns']=n.get_clock().now().nanoseconds
  spawn=call('actor.Actor','SpawnVehicle',dict(spawn_info=dict(actor_info=dict(id={'value':identifier},object_type='OBJECT_TYPE_VEHICLE'),transform=spawn_transform,model_name=a.npc_model,label='independent S4 validation'),velocity=0.,pause=True))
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
  requested_actor=new_actor
  actual_inventory=call('actor.Actor','GetAllActorsState',dict(vehicle=True,pedestrian=True,obstacle=True))
  new_actor,identity=resolve_spawned_actor(requested_actor,actual_inventory,initial_ids,spawn_transform)
  summary['spawn_identity_verification']=identity
  spawned_actors.append(new_actor)
  height=a.obstacle_height_scale if a.obstacle_height_scale is not None else a.obstacle_scale
  unscaled,scaled,verification=resize_trial_actor(n,new_actor,a.obstacle_scale,height)
  summary['obstacle_unscaled_state']=unscaled;summary['placement_scale_verification']=verification
 summary['additional_obstacles']=[];additional_deployment_targets={}
 for number,specification in enumerate(a.additional_obstacle):
  fields=specification.split(':')
  if not 3<=len(fields)<=5:raise RuntimeError('additional actor requires LINK:STATION:YAW[:LATERAL[:SCALE]]')
  key=fields[0];station,yaw=map(float,fields[1:3]);lateral=float(fields[3]) if len(fields)>3 else 0.;scale=float(fields[4]) if len(fields)>4 else 1.
  if not all(math.isfinite(v) for v in (station,yaw,lateral,scale)) or not .4<=scale<=2.:raise RuntimeError('finite additional actor geometry and scale in [0.4, 2] required')
  position,direction=sample(planner.links_by_id[key]['points'],station)
  position=[position[0]-lateral*direction[1],position[1]+lateral*direction[0],position[2]]
  target=dict(location=dict(x=position[0],y=position[1],z=position[2]+.35),
   rotation=dict(z=math.degrees(math.atan2(direction[1],direction[0]))+yaw))
  spawn_target=target
  if staging_transform is not None:
   # Stage each additional actor at a distinct, remote pose beside the
   # primary staging area.  Keeping it at the eventual road pose while paused
   # turns a moving-traffic witness into a static obstacle before the F scene
   # starts.  The audited target is applied only at the measured deployment
   # condition below.
   additional_station=staging_station+20.*(number+1)
   staging_position,staging_direction=sample(
       planner.links_by_id[staging_link]['points'],additional_station)
   spawn_target=dict(location=dict(x=staging_position[0],
       y=staging_position[1],z=staging_position[2]+.35),
       rotation=dict(z=math.degrees(math.atan2(
           staging_direction[1],staging_direction[0]))+staging_yaw))
  locations=[x['transform']['location'] for x in inventory['states']]
  locations+=[call('actor.Actor','GetActorState',x)['transform']['location'] for x in spawned_actors]
  if any(math.hypot(q['x']-spawn_target['location']['x'],
      q['y']-spawn_target['location']['y'])<10. for q in locations):
   raise RuntimeError('additional actor staging overlaps existing scene')
  if obstacle_transform is not None and math.hypot(
      obstacle_transform['location']['x']-target['location']['x'],
      obstacle_transform['location']['y']-target['location']['y'])<10.:
   raise RuntimeError('additional actor deployment overlaps primary target')
  identifier='s4_additional_'+str(time.time_ns());actor=dict(id={'value':identifier},object_type='OBJECT_TYPE_VEHICLE')
  reply=call('actor.Actor','SpawnVehicle',dict(spawn_info=dict(actor_info=actor,transform=spawn_target,
    model_name='2014_Kia_K7',label='independent next-lane obstacle'),velocity=0.,pause=True))
  if reply.get('status')!='STATUS_CODE_SUCCESS':raise RuntimeError('additional actor spawn failed: '+str(reply))
  requested_actor=actor
  actual_inventory=call('actor.Actor','GetAllActorsState',dict(vehicle=True,pedestrian=True,obstacle=True))
  actor,identity=resolve_spawned_actor(requested_actor,actual_inventory,initial_ids|{x['id']['value'] for x in spawned_actors},spawn_target)
  spawned_actors.append(actor)
  additional_deployment_targets[actor['id']['value']]=target
  unscaled,actual,verification=resize_trial_actor(n,actor,scale,scale)
  summary['additional_obstacles'].append(dict(specification=specification,state=actual,
   deployment_target=target,staging_target=spawn_target,
   unscaled_state=unscaled,placement_scale_verification=verification,spawn_identity_verification=identity))
 summary['ego_before']=ego;summary['target']=transform;summary['obstacle_target']=obstacle_transform
 (a.output/'recovery-journal.json').write_text(json.dumps(dict(summary,new_actor=new_actor,new_actors=spawned_actors),indent=2))
 if not a.prepare_before_spawn:
  summary['relocation'],summary['relocation_attempts']=relocate_stationary(
      n,ego['actor_info'],transform,a.verify_actual_actuator)
 n.wait(lambda:n.fresh() and n.stopped() and n.values.get('/planning/current_link')==a.link and 'pose' in n.values and math.dist(n.values['pose'][:2],xyz[:2])<.4,15.)
 n.reset()
 route=trial_route(planner,saved)
 n.set_parameters_remote(dict(route_start_link_id=a.link,route_node_ids=route['remaining_waypoints'],cruise_speed_kmh=a.approach_speed_kmh,sharp_curve_speed_kmh=min(30.,a.approach_speed_kmh),drive_duration_sec=a.seconds+30.,enable_drive=False))
 n.spin(.8);n.reset()
 n.wait(lambda:n.fresh() and n.values.get('/planning/current_link')==a.link and n.values.get('/planning/fsm_state')=='READY' and n.values.get('/planning/avoidance_debug',{}).get('state') in ('NORMAL','DETECT') and n.values.get('/planning/map_match_status')=='MATCHED' and n.values.get('/planning/local_path',{}).get('points',0)>2 and n.values.get('/planning/s4_sensor_state',{}).get('ready') and not n.values['/planning/s4_sensor_state'].get('latched_reason'),90. if a.fixed_static_episodes else 30.)
 assert n.count_publishers('/ctrl_cmd')==1 and n.values['/collision_data']==0 and n.stopped()
 expected_route=route
 if summary['s4_parameters'].get('normal_merge_correction_enabled'):
  from edgenode_planning.route_clearance import correct_route
  from edgenode_planning.lane_geometry import LaneNetwork
  from edgenode_planning.hdmap_boundaries import HDMapBoundaries
  from edgenode_planning.vehicle_geometry import morai_sonata_collision_envelope,sonata_geometry
  network=LaneNetwork(planner);network.boundaries=HDMapBoundaries('/workspace/local_data/kcity_hdmap','/workspace/local_data/kcity_mgeo')
  body=(morai_sonata_collision_envelope() if summary['s4_parameters']['vehicle_geometry_profile']=='morai_sonata_collision_envelope' else sonata_geometry())
  expected_route=correct_route(route,network,body,
      surveyed_centering=summary['s4_parameters'].get('normal_surveyed_center_correction_enabled',False))
  summary['normal_merge_corrections']=expected_route['normal_merge_corrections']
  summary['normal_center_corrections']=expected_route.get('normal_center_corrections',[])
 runtime_path=n.paths['global_path'];expected_path=expected_route['points']
 path_differences=([math.dist(actual,expected) for actual,expected in
     zip(runtime_path,expected_path)] if len(runtime_path)==len(expected_path)
     else [])
 maximum_path_difference=max(path_differences,default=math.inf)
 summary['runtime_global_path_match']=dict(
     runtime_points=len(runtime_path),expected_points=len(expected_path),
     maximum_point_difference_m=(maximum_path_difference
         if math.isfinite(maximum_path_difference) else None),
     exact_python_equality=runtime_path==expected_path)
 if runtime_path!=expected_path and not (a.fixed_static_episodes and
     len(runtime_path)==len(expected_path) and maximum_path_difference<=1e-6):
  raise RuntimeError(
      'runtime path must match exact saved mission suffix or independently '
      'recomputed surveyed merge: '+json.dumps(
          summary['runtime_global_path_match'],separators=(',',':')))
 if not a.expect_safe_stop:
  assert not n.values['/planning/s4_sensor_state'].get('latched_reason'),'preflight contains a latched safety fault'
  assert not n.values['/planning/avoidance_debug'].get('blocked'),'preflight avoidance is blocked'
 summary['preflight']=n.snapshot();summary['parameters_trial']=n.parameters()
 if new_actor is not None:summary['obstacle_state']=call('actor.Actor','GetActorState',new_actor)
 (a.output/'preflight.json').write_text(json.dumps(summary,indent=2))
 (a.output/'global-path.json').write_text(json.dumps(n.paths['global_path']))
 (a.output/'initial-lidar.json').write_text(json.dumps(n.solids))
 start_bag();summary['bag_recording_started_ros_ns']=n.get_clock().now().nanoseconds
 route_index=PolylineIndex(route['points'])
 if a.tracking_only_seconds:
  summary['npc_motion_setup']=[]
  if not a.stationary_npc:
   if a.npc_route_with_ego:
    state=call('actor.Actor','GetActorState',new_actor)
    current=state.get('vehicle_state',{}).get('current_link_info',{})
    current_id=current.get('id',{}).get('value')
    waypoint=current.get('waypoint_idx')
    link_ids=route.get('link_ids',[])
    if (current_id!=a.link or type(waypoint)is not int or waypoint<0 or
        not link_ids or link_ids[0]!=a.link):
     raise RuntimeError('NPC route start link/waypoint does not match the explicit Ego route')
    request=dict(actor_info=new_actor,decision_range=10.,links=[
        dict(id={'value':key},waypoint_idx=(waypoint if index==0 else 0))
        for index,key in enumerate(link_ids)])
    response=call('actor.Actor','SetVehicleRoute',request)
    if response.get('status')!='STATUS_CODE_SUCCESS':
     raise RuntimeError('NPC explicit route unavailable: '+str(response))
    summary['npc_route_setup']=dict(request=request,response=response,
        planning_input=False,experiment_actor_only=True,
        start_state=state)
   # SetVelocity changes initial velocity only; NPC AI can accelerate again.
   # The SDK specifies this dynamics speed limit in m/s.
   limit=call('actor.Actor','SetVehicleDynamicsSpeedLimit',dict(actor_info=new_actor,
               speed_limiter=True,speed_limit=a.actor_motion_kmh/3.6,reset=False))
   if limit.get('status')!='STATUS_CODE_SUCCESS':raise RuntimeError('NPC speed limit unavailable: '+str(limit))
   summary['npc_motion_setup']=[limit]
   if not a.phase_f_primary_staging:
    summary['npc_motion_setup'].append(call('actor.Actor','SetPause',dict(actor_info=new_actor,enable=False)))
    if a.npc_route_with_ego:
     desired_mps=a.actor_motion_kmh/3.6
     reply=call('actor.Actor','SetVelocity',dict(
         actor_info=new_actor,velocity=a.actor_motion_kmh))
     if reply.get('status')!='STATUS_CODE_SUCCESS':
      raise RuntimeError('NPC route speed hold unavailable: '+str(reply))
     summary['npc_route_speed_hold']=dict(
         requested_speed_kmh=a.actor_motion_kmh,
         requested_speed_mps=desired_mps,
         set_velocity_sdk_kmh=a.actor_motion_kmh,
         actor_state_velocity_unit='km/h',
         period_s=NPC_ROUTE_SPEED_HOLD_PERIOD_S,
         maximum_observed_speed_mps=None,
         minimum_observed_speed_mps=None,calls=1,
         corrective_calls=0,consecutive_excess_samples=0,
         maximum_consecutive_excess_samples=0,
         experiment_actor_only=True,planning_input=False,
         initial_reply=reply)
   else:
    summary['npc_motion_setup'].append(dict(
        delayed_primary_paused=True,
        deployment_condition='MEASURED_55_KMH_NORMAL_AND_40M_ROUTE_GAP'))
   for actor,speed in zip([actor for actor in spawned_actors if actor!=new_actor],a.additional_motion_kmh):
    assert speed>0
    reply=call('actor.Actor','SetVehicleDynamicsSpeedLimit',dict(actor_info=actor,speed_limiter=True,speed_limit=speed/3.6,reset=False));assert reply.get('status')=='STATUS_CODE_SUCCESS'
    summary['npc_motion_setup'].append(reply)
    if a.phase_f_primary_staging:
     # Keep the mixed-traffic witness at its audited pose until the same
     # measured 55 km/h condition that deploys the primary actor.  Releasing
     # it during the stationary setup lets it leave LiDAR range before the F
     # scenario begins and can create an unrelated sensor-edge UNKNOWN track
     # during acceleration.  This changes experiment timing only: Planning
     # receives neither actor identity nor pose, and all live raw/tracking
     # safety gates remain authoritative after release.
     summary['npc_motion_setup'].append(dict(
         delayed_additional_paused=True,
         deployment_condition='MEASURED_55_KMH_NORMAL_WITH_PRIMARY'))
    else:
     summary['npc_motion_setup'].append(call('actor.Actor','SetPause',dict(
         actor_info=actor,enable=False)))
  tracks_before_reset=n.values.get('/dynamic_tracking/tracks',{}) or {}
  session_before_reset=tracks_before_reset.get('tracker_session_id')
  reply=n.call(n.create_client(Trigger,'/dynamic_tracking/reset'),Trigger.Request());assert reply.success
  # The reset service can return before the observer has received the new
  # tracker session.  Starting the 1 Hz motion-permission proof on the final
  # positive publication of the old session makes the following (correct)
  # session change look like a permission race and aborts before departure.
  # Keep Ego disabled and wait for the reset's real output session first;
  # await_tracking_motion_permission still requires two later coherent,
  # progressing runtime publications from one unchanged permission token.
  n.wait(lambda:isinstance((n.values.get('/dynamic_tracking/tracks',{}) or
      {}).get('tracker_session_id'),str) and
      (n.values.get('/dynamic_tracking/tracks',{}) or
       {}).get('tracker_session_id') and
      (n.values.get('/dynamic_tracking/tracks',{}) or
       {}).get('tracker_session_id')!=session_before_reset,10.)
  summary['tracking_reset_session_observed']=dict(
      before=session_before_reset,
      after=(n.values.get('/dynamic_tracking/tracks',{}) or
          {}).get('tracker_session_id'),
      ego_motion_disabled=True)
  n.spin(.5)
  summary['npc_inventory_before_arming']=call('actor.Actor','GetAllActorsState',dict(vehicle=True,pedestrian=True,obstacle=True))
  if not any(x['actor_info']['id']['value']==new_actor['id']['value'] for x in summary['npc_inventory_before_arming'].get('states',[])):
   raise RuntimeError('NPC disappeared after unpause before Ego arming')
 if a.tracking_ego_drive:
  try:summary['post_setup_departure_admission']=await_departure_admission(n)
  except DepartureAdmissionError as error:
   summary['post_setup_departure_admission']=dict(success=False,rows=error.rows)
   raise
  try:
   def maintain_prearm_npc_speed():
    if not a.npc_route_with_ego:return
    reply=call('actor.Actor','SetVelocity',dict(
        actor_info=new_actor,velocity=a.actor_motion_kmh))
    if reply.get('status')!='STATUS_CODE_SUCCESS':
     raise RuntimeError('NPC pre-arm route speed hold failed: '+str(reply))
    summary['npc_route_speed_hold']['calls']+=1
    summary['npc_route_speed_hold']['last_prearm_reply']=reply
   # The runtime proof is published at 1 Hz.  Dense F sensor callbacks can
   # delay observer delivery without delaying Planning itself, so allow two
   # genuinely new coherent publications to arrive; every zero-output,
   # freshness and monotonic-source requirement remains unchanged.  Keep the
   # temporary routed NPC at its configured experiment speed during this
   # disabled wait; its AI otherwise accelerates before the 50 ms drive-loop
   # hold starts and leaves the coherent tracking scene.
   summary['prearming_tracking_motion_permission']=await_tracking_motion_permission(
       n,timeout_s=10.,progress=maintain_prearm_npc_speed)
  except MotionPermissionAdmissionError as error:
   summary['prearming_tracking_motion_permission']=dict(
       success=False,rows=error.rows)
   raise
 if a.verify_actual_actuator:
  summary['actual_actuator_before_arming']=call('actor.Actor','GetActorState',ego['actor_info'])
  assert neutral_stopped_with_brake(summary['actual_actuator_before_arming']),'출발 전 실제 가속 0·조향 중립·브레이크·정지 확인 실패'
  assert summary['actual_actuator_before_arming'].get(
      'vehicle_state',{}).get('gear_mode')=='GEAR_MODE_D',(
      '출발 명령 전 ROS2 Native 실제 D단 확인 실패')
  assert neutral_stop_command_acknowledged(
      n.values['/ctrl_cmd'],summary['actual_actuator_before_arming']),(
      '출발 전 ROS 정지 명령과 실제 안전 제동 불일치')
  assert abs(n.values['/ego_vehicle_status'].get('front_steer_deg',float('inf')))<=.5,'출발 전 Ego 실제 전륜 조향 중립 확인 실패'
  initial_commands=n.take_actuator_commands()
  now_ns=n.get_clock().now().nanoseconds
  assert any(0<=now_ns-stamp<=350_000_000 for stamp,_ in initial_commands),'출발 전 실제 DDS 제어 원본 시각 확인 실패'
 # Re-register the already verified AUTO owner after all actor placement.
 # MORAI can retain AUTO in GetVehicleControlMode while its CtrlCmd ingress
 # remains attached to the publisher that existed before relocation.  This
 # changes neither Ego pose nor motion; the following actuator witness still
 # requires the ROS2 controller's command to move the physical vehicle.
 physics=call('actor.Actor','SetPhysics',dict(
     actor_info=ego['actor_info'],enable=True))
 unpause=call('actor.Actor','SetPause',dict(
     actor_info=ego['actor_info'],enable=False))
 zero_velocity=call('actor.Actor','SetVelocity',dict(
     actor_info=ego['actor_info'],velocity=0.))
 if (zero_velocity.get('status')!='STATUS_CODE_SUCCESS' or
     physics.get('status')!='STATUS_CODE_SUCCESS' or
     unpause.get('status')!='STATUS_CODE_SUCCESS'):
  raise RuntimeError('Ego stopped execution state unavailable: '+str(dict(
      zero_velocity=zero_velocity,physics=physics,unpause=unpause)))
 control_mode=call('actor.Actor','SetVehicleControlMode',dict(
     actor_info=ego['actor_info'],mode='VEHICLE_CONTROL_AUTO_MODE'))
 if control_mode.get('status')!='STATUS_CODE_SUCCESS':
  raise RuntimeError('Ego AUTO control session registration failed: '+
      str(control_mode))
 observed_mode=call('actor.Actor','GetVehicleControlMode',ego['actor_info'])
 if observed_mode.get('mode')!='VEHICLE_CONTROL_AUTO_MODE':
  raise RuntimeError('Ego AUTO control session not active: '+
      str(observed_mode))
 n.spin(.4)
 execution_state=call('actor.Actor','GetActorState',ego['actor_info'])
 if not neutral_stopped_with_brake(execution_state):
  raise RuntimeError('Ego did not remain safely stopped after unpause')
 summary['ego_auto_control_session']=dict(
     registration=control_mode,observed=observed_mode,
     physics=physics,unpause=unpause,
     initial_zero_velocity=zero_velocity,
     stopped_execution_state=execution_state,
     sdk_motion_used_only_to_clear_initial_velocity=True,
     ros2_ctrl_cmd_remains_only_motion_source=True)
 if a.npc_route_with_ego:
  reply=call('actor.Actor','SetVelocity',dict(
      actor_info=new_actor,velocity=a.actor_motion_kmh))
  if reply.get('status')!='STATUS_CODE_SUCCESS':
   raise RuntimeError('NPC pre-arm route speed hold unavailable: '+str(reply))
  summary['npc_route_speed_hold']['calls']+=1
  summary['npc_route_speed_hold']['prearm_reply']=reply
 started=time.monotonic();summary['drive_started_ros_ns']=n.get_clock().now().nanoseconds
 actuator_guard=ActuatorAcknowledgement();actuator_next=0.
 phases=[];path_fingerprints={};seen_return=False;seen_avoid=False;sensor_wait_started=None;normal_since=None;safe_stop_since=None
 goal_observation=GoalObservation()
 n._d_departure_observation=DepartureObservation()
 tracking_permission_proof=summary.get('prearming_tracking_motion_permission') or {}
 tracking_permission_events=tracking_permission_proof.get('tracking_events')
 tracking_permission_token=tracking_permission_proof.get('permission_token')
 if a.tracking_ego_drive and not isinstance(tracking_permission_token,dict):
  raise RuntimeError('fresh tracking motion permission token missing before arming')
 tracking_permission_revalidations=[]
 n.set_parameters_remote({'enable_drive':bool(a.tracking_ego_drive)})
 arming_ack=time.monotonic()
 summary['arming_acknowledgement']=dict(ros_ns=n.get_clock().now().nanoseconds,elapsed_from_original_drive_start_s=arming_ack-started,original_drive_start_and_bag_times_unchanged=True)
 duration=a.tracking_only_seconds;departure_observed=False;moving_match_sources=set();occluder=None;occlusion_done=False;ego_driving_samples=0
 f_high_speed_seen=False;f_high_speed_first_s=None;f_deceleration_seen=False
 f_rear_speed_bound_seen=False;f_peak_before_deceleration_kmh=0.
 f_min_decelerated_speed_kmh=math.inf
 fixed_static_entries=[];fixed_static_returns=[];previous_supervised_stage=None
 f_additional_track_sources={actor['id']['value']:set() for actor in spawned_actors
     if new_actor is None or actor['id']['value']!=new_actor['id']['value']}
 f_primary_deployed=not bool(a.phase_f_primary_staging)
 npc_route_speed_hold_next=(time.monotonic()
     if a.npc_route_with_ego else math.inf)
 def phase_f_proof():
  counts={key:len(value) for key,value in f_additional_track_sources.items()}
  return dict(configured_cruise_speed_kmh=a.approach_speed_kmh,
      high_speed_normal_seen=f_high_speed_seen,
      high_speed_first_s=f_high_speed_first_s,
      peak_before_deceleration_kmh=f_peak_before_deceleration_kmh,
      situation_deceleration_seen=f_deceleration_seen,
      minimum_decelerated_speed_kmh=(f_min_decelerated_speed_kmh
          if math.isfinite(f_min_decelerated_speed_kmh) else None),
      configured_dynamic_overtake_speed_kmh=f_dynamic_avoid_speed,
      rear_traffic_speed_bound_kmh=60.,
      rear_speed_bound_proven=f_rear_speed_bound_seen,
      additional_moving_track_sources=counts,
      additional_moving_tracks_ready=bool(counts) and
          all(count>=10 for count in counts.values()))
 n._collision_seen=False
 while time.monotonic()-started<duration:
  n.spin(.05);n.admit_latest_supervision();row=n.record(started);rows.append(row);v=n.values;debug=v.get('/planning/avoidance_debug',{});stage=debug.get('stage');state=debug.get('state')
  if time.monotonic()>=npc_route_speed_hold_next:
   reply=call('actor.Actor','SetVelocity',dict(
       actor_info=new_actor,velocity=a.actor_motion_kmh))
   if reply.get('status')!='STATUS_CODE_SUCCESS':
    raise RuntimeError('NPC route speed hold failed: '+str(reply))
   summary['npc_route_speed_hold']['calls']+=1
   summary['npc_route_speed_hold']['last_reply']=reply
   npc_route_speed_hold_next=(time.monotonic()+
       NPC_ROUTE_SPEED_HOLD_PERIOD_S)
  if a.phase_f_mixed_traffic:
   ego_speed=v.get('/ego_vehicle_status',{}).get('speed_kmh',0.)
   target_speed=v.get('/planning/target_speed',0.)
   dynamic_debug=debug.get('dynamic_debug',{})
   if not f_deceleration_seen:f_peak_before_deceleration_kmh=max(f_peak_before_deceleration_kmh,ego_speed)
   if stage=='NORMAL' and target_speed>=a.approach_speed_kmh-1. and ego_speed>=55.:
    f_high_speed_seen=True
    if f_high_speed_first_s is None:f_high_speed_first_s=row['t']
   if f_high_speed_seen and not f_primary_deployed:
    ego_station=route_index.project(v['pose'][:2])
    deployment_xy=(obstacle_transform['location']['x'],
        obstacle_transform['location']['y'])
    primary_station=route_index.project(deployment_xy)
    route_gap=primary_station-ego_station
    if route_gap<40.:
     raise RuntimeError(
         f'F delayed primary deployment gap {route_gap:.3f}m below 40m')
    requested_gap=a.phase_f_deployment_gap_m
    summary['phase_f_deployment_wait']=dict(
        latest_route_gap_m=route_gap,requested_route_gap_m=requested_gap)
    if requested_gap is None or route_gap<=requested_gap:
     transform_reply=call('actor.Actor','SetTransform',dict(
         actor_info=new_actor,transform=obstacle_transform))
     if transform_reply.get('status')!='STATUS_CODE_SUCCESS':
      raise RuntimeError('F delayed primary transform failed: '+str(transform_reply))
     deployed=call('actor.Actor','GetActorState',new_actor)
     actual_xy=deployed['transform']['location']
     position_error=math.hypot(actual_xy['x']-deployment_xy[0],
         actual_xy['y']-deployment_xy[1])
     if position_error>.5:
      raise RuntimeError(
          f'F delayed primary placement error {position_error:.3f}m')
     unpause=call('actor.Actor','SetPause',dict(
         actor_info=new_actor,enable=False))
     if unpause.get('status')!='STATUS_CODE_SUCCESS':
      raise RuntimeError('F delayed primary unpause failed: '+str(unpause))
     additional_unpause=[]
     for actor in spawned_actors:
      if actor==new_actor:continue
      target=additional_deployment_targets[actor['id']['value']]
      transform=call('actor.Actor','SetTransform',dict(
          actor_info=actor,transform=target))
      if transform.get('status')!='STATUS_CODE_SUCCESS':
       raise RuntimeError(
           'F delayed additional transform failed: '+str(transform))
      additional_state=call('actor.Actor','GetActorState',actor)
      actual=additional_state['transform']['location']
      error=math.hypot(actual['x']-target['location']['x'],
          actual['y']-target['location']['y'])
      if error>.5:
       raise RuntimeError(
           f'F delayed additional placement error {error:.3f}m')
      reply=call('actor.Actor','SetPause',dict(
          actor_info=actor,enable=False))
      if reply.get('status')!='STATUS_CODE_SUCCESS':
       raise RuntimeError('F delayed additional unpause failed: '+str(reply))
      additional_unpause.append(dict(actor=actor,transform=transform,
          position_error_m=error,state=additional_state,reply=reply))
     f_primary_deployed=True
     summary['phase_f_primary_deployment']=dict(
         t_s=row['t'],ego_speed_kmh=ego_speed,
         ego_route_station_m=ego_station,
         primary_route_station_m=primary_station,route_gap_m=route_gap,
         requested_route_gap_m=requested_gap,
         transform=transform_reply,unpause=unpause,
         additional_unpause=additional_unpause,
         position_error_m=position_error,state=deployed)
   following=dynamic_debug.get('following_speed_kmh')
   if (f_high_speed_seen and target_speed<=f_dynamic_avoid_speed+.5 and
       ego_speed<=f_dynamic_avoid_speed+5. and
       (stage in ('AVOID_ENTRY','AVOID_HOLD','RETURN') or
        isinstance(following,(int,float)) and
        following<=f_dynamic_avoid_speed+.5)):
    f_deceleration_seen=True
    f_min_decelerated_speed_kmh=min(f_min_decelerated_speed_kmh,ego_speed)
   rear_rows=[]
   for rear_key in ('latest_rear','final_rear'):
    if isinstance(dynamic_debug.get(rear_key),dict):rear_rows.append(dynamic_debug[rear_key])
   rear_rows.extend(candidate['rear'] for candidate in dynamic_debug.get('candidates',[])
       if isinstance(candidate,dict) and isinstance(candidate.get('rear'),dict))
   if any(rear.get('proven') and rear.get('maximum_rear_speed_kmh',0.)>=59.9
          for rear in rear_rows):f_rear_speed_bound_seen=True
  if a.verify_actual_actuator and time.monotonic()>=actuator_next:
   originals=n.take_actuator_commands()
   request_ns=n.get_clock().now().nanoseconds;request_monotonic=time.monotonic()
   actual=call('actor.Actor','GetActorState',ego['actor_info']);now=time.monotonic();actuator_next=now+.2
   row['actual_actuator']=dict(ros_ns=n.get_clock().now().nanoseconds,state=actual,
       command=dict(v['/ctrl_cmd']),command_request_ros_ns=request_ns,
       published_commands=[dict(source_ns=stamp,command=command) for stamp,command in originals])
   causal_commands=[(request_monotonic+(stamp-request_ns)/1e9,command)
       for stamp,command in originals if stamp<=request_ns]
   reason=actuator_guard.observe_published(now,causal_commands,actual)
   try:row['actual_actuator']['interface_binding_proof']=verify_process_ipv4(os.getpid())
   except RuntimeError as error:reason=str(error)
   if reason:
    summary['actual_actuator_failure']=dict(row['actual_actuator'],reason=reason)
    n.set_parameters_remote({'enable_drive':False})
    summary['immediate_fault_ros_stop_requested']=dict(
        ros_ns=n.get_clock().now().nanoseconds,sdk_ego_control_used=False)
    raise RuntimeError(reason)
  if bag is not None and bag.poll() is not None:raise RuntimeError('rosbag recorder exited during trial')
  if not phases or phases[-1]!=stage:phases.append(stage)
  for key,points in n.paths.items():
   if key in ('global_path','control_local_path') or not points:continue
   payload=json.dumps(points);fingerprint=hashlib.sha256(payload.encode()).hexdigest()
   if fingerprint not in path_fingerprints:path_fingerprints[fingerprint]=dict(kind=key,t=row['t'],stage=stage,points=points)
  if not n.fresh():
   before=dict(n.snapshot()['ages_s']);n.admit_latest_supervision()
   row['observer_inbox_refresh']=dict(before_ages_s=before,after_ages_s=dict(n.snapshot()['ages_s']))
   if not n.fresh():raise RuntimeError('live topic freshness failed after latest DDS admission')
   v=n.values;debug=v.get('/planning/avoidance_debug',{});stage=debug.get('stage');state=debug.get('state')
   # Retain the exact refreshed decision inputs too; the initial row above
   # must not be mistaken for the later snapshot used to reject a trial.
   row['observer_refreshed_decision_snapshot']=n.snapshot()
  if n.count_publishers('/ctrl_cmd')!=1:raise RuntimeError('duplicate/missing control publisher')
  if v['/collision_data']!=0 or n._collision_seen:raise RuntimeError('MORAI collision')
  sensor=v['/planning/s4_sensor_state']
  phase_runtime=v.get('/planning/phase_d_runtime',{})
  tracking_hold=(phase_runtime.get('tracking_hold',{})
      if isinstance(phase_runtime,dict) else {})
  row['tracking_motion_permission']=dict(tracking_hold)
  if a.tracking_ego_drive:
   runtime_age=time.monotonic()-n.received.get('/planning/phase_d_runtime',0.)
   tracking_age=time.monotonic()-n.received.get('/dynamic_tracking/tracks',0.)
   row['tracking_permission_runtime_age_s']=runtime_age
   row['tracking_health_age_s']=tracking_age
   live_token=tracking_motion_permission_token(v)
   if live_token is None and runtime_age<=1.5 and tracking_age<=.6:
    # Cross-topic delivery can expose the runtime frame just before its newer
    # direct health row. Admit once more; Planning's synchronous gate remains
    # authoritative and this observer never grants motion.
    n.spin(.05);n.admit_latest_supervision();v=n.values
    phase_runtime=v.get('/planning/phase_d_runtime',{})
    tracking_hold=(phase_runtime.get('tracking_hold',{})
        if isinstance(phase_runtime,dict) else {})
    live_token=tracking_motion_permission_token(v)
    runtime_age=time.monotonic()-n.received.get('/planning/phase_d_runtime',0.)
    tracking_age=time.monotonic()-n.received.get('/dynamic_tracking/tracks',0.)
    row['tracking_permission_second_admission']=dict(
        runtime_age_s=runtime_age,tracking_age_s=tracking_age,
        tracking_hold=dict(tracking_hold),token=live_token)
   # phase_d_runtime is a 1 Hz diagnostic snapshot, not the production
   # tracking freshness clock.  Its scheduling delay must remain visible but
   # cannot revoke Phase-A longitudinal NORMAL motion by itself.  Direct
   # tracking health retains the unchanged 0.6 s safety deadline; any lateral
   # stage still fails closed below because raw NORMAL cannot match it.
   runtime_diagnostic_stale=runtime_age>1.5
   tracking_stale=tracking_age>.6
   permission_closed=live_token is None
   permission_changed=bool(live_token is not None
       and live_token!=tracking_permission_token)
   def fixed_static_approach_permitted():
    debug=v.get('/planning/avoidance_debug',{})
    dynamic=(debug.get('dynamic_debug',{})
        if isinstance(debug,dict) else {})
    sensor=v.get('/planning/s4_sensor_state',{})
    target=v.get('/planning/target_speed')
    cap=debug.get('speed_cap_kmh') if isinstance(debug,dict) else None
    return bool(a.fixed_static_episodes
        and v.get('/planning/drive_status')=='ACTIVE'
        and v.get('/planning/map_match_status')=='MATCHED'
        and v.get('/planning/fsm_state')=='OBSTACLE_AVOID'
        and isinstance(sensor,dict) and sensor.get('ready') is True
        and not sensor.get('reason') and not sensor.get('latched_reason')
        and sensor.get('recovery_pending') is False
        and debug.get('state')=='NORMAL' and debug.get('stage')=='NORMAL'
        and debug.get('blocked') is False
        and debug.get('selected_strategy')=='NORMAL'
        and dynamic.get('decision')=='FOLLOW'
        and dynamic.get('reason')=='D_FIXED_STATIC_APPROACH'
        and isinstance(target,(int,float)) and not isinstance(target,bool)
        and math.isfinite(target) and target>0.
        and isinstance(cap,(int,float)) and not isinstance(cap,bool)
        and math.isfinite(cap) and 0.<=target<=cap+1e-3)
   def fixed_demo_normal_a_permitted():
    debug=v.get('/planning/avoidance_debug',{})
    dynamic=(debug.get('dynamic_debug',{})
        if isinstance(debug,dict) else {})
    sensor=v.get('/planning/s4_sensor_state',{})
    normal=v.get('/planning/normal_speed_debug',{})
    target=v.get('/planning/target_speed')
    published=(normal.get('published_target_speed_kmh')
        if isinstance(normal,dict) else None)
    return bool(a.fixed_static_episodes
        and v.get('/planning/drive_status')=='ACTIVE'
        and v.get('/planning/map_match_status')=='MATCHED'
        and v.get('/planning/fsm_state')=='NORMAL_DRIVE'
        and isinstance(sensor,dict) and sensor.get('ready') is True
        and not sensor.get('reason') and not sensor.get('latched_reason')
        and sensor.get('recovery_pending') is False
        and debug.get('state')=='NORMAL' and debug.get('stage')=='NORMAL'
        and debug.get('blocked') is False
        and debug.get('selected_strategy')=='NORMAL'
        and dynamic.get('decision')=='FOLLOW'
        and dynamic.get('reason') in (
            'D_FIXED_DEMO_NORMAL_A',
            'D_TRACKING_UNAVAILABLE_RAW_NORMAL',
            'D_TRACKING_LATERAL_PERMISSION_PENDING')
        and isinstance(target,(int,float)) and not isinstance(target,bool)
        and math.isfinite(target) and target>0. and target<=60.+1e-3
        and isinstance(published,(int,float))
        and not isinstance(published,bool) and math.isfinite(published)
        and abs(target-published)<=1e-3)
   if runtime_diagnostic_stale or tracking_stale or permission_closed:
    raw_normal=phase_f_raw_normal_motion_permitted(v,
        phase_f_mixed_traffic=a.phase_f_mixed_traffic,
        permission_stale=tracking_stale)
    fixed_static_approach=fixed_static_approach_permitted()
    fixed_normal_a=fixed_demo_normal_a_permitted()
    row['phase_f_raw_normal_motion_permission']=dict(
        accepted=raw_normal,
        fixed_static_approach_accepted=fixed_static_approach,
        fixed_demo_normal_a_accepted=fixed_normal_a,
        runtime_diagnostic_stale=runtime_diagnostic_stale,
        tracking_stale=tracking_stale,
        permission_closed=permission_closed)
    if not raw_normal and not fixed_static_approach and not fixed_normal_a:
     if (v.get('/planning/target_speed')!=0.
         or v.get('/ctrl_cmd',{}).get('accel')!=0.):
      raise RuntimeError(
          'tracking motion permission lost without synchronous zero output')
     if tracking_stale or not a.phase_f_mixed_traffic:
      raise RuntimeError('tracking motion permission changed during armed D trial')
   elif permission_changed:
    previous_events=tracking_permission_token.get('events')
    previous_cycles=tracking_permission_token.get('validation_cycles')
    previous_release=tracking_permission_token.get('released_source_ns')
    release=live_token.get('released_source_ns')
    highest=live_token.get('highest_unready_source_ns')
    revalidated=bool(a.phase_f_mixed_traffic
        and type(previous_events)is int and type(live_token.get('events'))is int
        and live_token['events']>previous_events
        and type(previous_cycles)is int
        and type(live_token.get('validation_cycles'))is int
        and live_token['validation_cycles']>previous_cycles
        and type(release)is int and type(highest)is int and release>highest
        and (previous_release is None
             or type(previous_release)is int and release>previous_release)
        and type(tracking_hold.get('last_zero_published_ns'))is int
        and tracking_hold['last_zero_published_ns']>=summary['drive_started_ros_ns'])
    raw_normal_revalidated=phase_f_raw_normal_motion_permitted(v,
        phase_f_mixed_traffic=a.phase_f_mixed_traffic,
        permission_stale=False)
    fixed_static_approach=fixed_static_approach_permitted()
    fixed_normal_a=fixed_demo_normal_a_permitted()
    if (not revalidated and not raw_normal_revalidated and
            not fixed_static_approach and not fixed_normal_a):
     if (v.get('/planning/target_speed')!=0.
         or v.get('/ctrl_cmd',{}).get('accel')!=0.):
      raise RuntimeError(
          'tracking motion permission lost without synchronous zero output')
     raise RuntimeError('tracking motion permission changed during armed D trial')
    tracking_permission_revalidations.append(dict(
        t_s=row['t'],previous=tracking_permission_token,current=live_token,
        last_zero_published_ns=tracking_hold.get('last_zero_published_ns'),
        raw_normal_lateral_only=raw_normal_revalidated))
    tracking_permission_token=live_token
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
  if stage in ('AVOID_ENTRY','AVOID_HOLD','RETURN'):
   selected=debug.get('selected_strategy')
   if a.bus_stop_trial:
    if selected not in ('LANE_STATIC','OFFSET_STATIC','LANE_CANDIDATES'):
     raise RuntimeError('E stationary bus did not retain the preserved B static maneuver owner')
   elif (a.fixed_static_episodes and
         selected in ('LANE_STATIC','OFFSET_STATIC','LANE_CANDIDATES')):
    if stage=='AVOID_ENTRY' and previous_supervised_stage!='AVOID_ENTRY':
     fixed_static_entries.append(dict(t_s=row['t'],
         current_link=v.get('/planning/current_link'),strategy=selected,
         entry_commits=debug.get('entry_commits')))
    if stage=='RETURN' and previous_supervised_stage!='RETURN':
     fixed_static_returns.append(dict(t_s=row['t'],
         current_link=v.get('/planning/current_link'),strategy=selected,
         return_commits=debug.get('return_commits')))
    summary['fixed_static_episodes']=dict(entries=fixed_static_entries,
        returns=fixed_static_returns)
   elif selected!='DYNAMIC_OVERTAKE':
    raise RuntimeError('Moving trial entered static lateral strategy; D result invalid')
  previous_supervised_stage=stage
  if a.expect_follow:
   if stage!='NORMAL' or debug.get('dynamic_completed',0):raise RuntimeError('Expected follow entered a lateral maneuver')
   if row['t']>=duration-.2 and ego_driving_samples>=20 and len(moving_match_sources)>=20:
    summary.update(success=True,verification='MORAI_NORMAL_DYNAMIC_FOLLOW_NOT_OVERTAKE',follow_observed_s=row['t'],dynamic_completed=0);break
  if not a.bus_stop_trial:
   if (debug.get('dynamic_completed',0)>=1 and stage=='NORMAL' and
       v.get('/planning/fsm_state')=='NORMAL_DRIVE' and
       v['/ego_vehicle_status']['speed_kmh']>=a.normal_speed_floor_kmh and
       v.get('/planning/target_speed',0)>=a.normal_speed_floor_kmh and
       sensor.get('ready')):
    normal_since=normal_since or time.monotonic()
    if time.monotonic()-normal_since>=a.normal_resume_seconds:
     summary.update(normal_resumed_s=time.monotonic()-normal_since,dynamic_completed=debug['dynamic_completed'])
     if a.autonomous_goal:summary['overtake_return_verified_before_goal']=True
     elif a.phase_f_mixed_traffic:
      proof=phase_f_proof();summary['phase_f_proof']=proof
      if (proof['high_speed_normal_seen'] and
          proof['situation_deceleration_seen'] and
          proof['rear_speed_bound_proven'] and
          proof['additional_moving_tracks_ready']):
       summary.update(success=True,
           verification='MORAI_F_60_MIXED_TRAFFIC_OVERTAKE_RETURN_NORMAL');break
     else:
      summary.update(success=True,verification='MORAI_DYNAMIC_OVERTAKE_RETURN_REQUIRES_INDEPENDENT_AUDIT');break
   else:normal_since=None
  if a.autonomous_goal:
   goal=goal_observation.observe(v,time.monotonic(),overtake_return_verified=summary.get('overtake_return_verified_before_goal',False))
   if goal is not None:
    proof=phase_f_proof() if a.phase_f_mixed_traffic else None
    if proof is not None and not (proof['high_speed_normal_seen'] and
        proof['situation_deceleration_seen'] and
        proof['rear_speed_bound_proven'] and
        proof['additional_moving_tracks_ready']):
     raise RuntimeError('autonomous goal reached without complete Phase-F proof')
    if a.fixed_static_episodes and (len(fixed_static_entries)<3 or
        len(fixed_static_returns)<3):
     raise RuntimeError('autonomous goal reached without three complete fixed static episodes')
    summary.update(autonomous_goal=goal,phase_f_proof=proof,
        fixed_static_episodes=dict(entries=fixed_static_entries,
            returns=fixed_static_returns),success=True,
        verification=('MORAI_FIXED_STATIC_DYNAMIC_RETURN_AUTONOMOUS_GOAL'
            if a.fixed_static_episodes else
            'MORAI_DYNAMIC_OVERTAKE_RETURN_AND_AUTONOMOUS_GOAL_REQUIRES_INDEPENDENT_AUDIT'));break
  if a.tracking_only_seconds:
   if not a.tracking_ego_drive and (v['/ego_vehicle_status']['speed_kmh']>=.2 or v['/ctrl_cmd']['accel']!=0. or v['/ctrl_cmd']['brake']<.6):
    raise RuntimeError('tracking-only Ego must remain disarmed and physically stopped')
   if a.tracking_ego_drive:
    departure_observed=departure_observed or n._d_departure_observation.departed or v['/ego_vehicle_status']['speed_kmh']>.15 or v.get('/planning/target_speed',0.)>0. or v['/ctrl_cmd']['accel']>0.
    if v.get('/planning/fsm_state')=='EMERGENCY_STOP':
     row['emergency_decision_snapshot']=n.snapshot()
     startup_elapsed=time.monotonic()-arming_ack
     row['startup_elapsed_after_arming_ack_s']=startup_elapsed
     if not stationary_startup_validation(v,startup_elapsed,a.stationary_startup_validation_seconds,departure_observed):raise RuntimeError('D trial reached an emergency stop')
     row['stationary_startup_validation']=True
     summary.setdefault('stationary_startup_validation_samples',[]).append(dict(t_s=row['t'],ego_speed_kmh=v['/ego_vehicle_status']['speed_kmh'],target_speed_kmh=v['/planning/target_speed'],command=dict(v['/ctrl_cmd']),sensor=dict(sensor),fsm=v['/planning/fsm_state']))
    if v['/ego_vehicle_status']['speed_kmh']>=3.:ego_driving_samples+=1
   inventory_now,truth_interval,truth_clock_proof=time_matched_inventory(
       call,lambda:n.get_clock().now().nanoseconds,
       dict(vehicle=True,pedestrian=True,obstacle=True),wait_for_retry=n.spin)
   matches=[t for t in inventory_now['states'] if t['actor_info']['id']['value']==new_actor['id']['value']]
   if len(matches)!=1:
    summary['npc_identity_failure_inventory']=inventory_now
    raise RuntimeError('Actual admitted NPC missing from audit inventory')
   truth=matches[0]
   row['actor_truth_audit_only']=truth;row['all_actor_truth_audit_only']=inventory_now;row['truth_rpc_interval_ns']=truth_interval;row['truth_clock_proof']=truth_clock_proof
   if a.npc_route_with_ego:
    velocity=truth.get('velocity',{})
    # MORAI ActorState and Actor.SetVelocity expose km/h, unlike the
    # VehicleDynamicsSpeedLimit field whose generated SDK comment specifies
    # m/s.  Position-derived r271 motion independently confirmed this 3.6x
    # relationship.  Convert audit samples to m/s before applying the
    # unchanged physical excess thresholds.
    actual_speed=math.sqrt(sum(float(velocity.get(axis,0.))**2
        for axis in ('x','y','z')))/3.6
    hold=summary['npc_route_speed_hold']
    previous=hold['maximum_observed_speed_mps']
    hold['maximum_observed_speed_mps']=(actual_speed if previous is None
        else max(previous,actual_speed))
    previous=hold['minimum_observed_speed_mps']
    hold['minimum_observed_speed_mps']=(actual_speed if previous is None
        else min(previous,actual_speed))
    row['npc_route_speed_hold']=dict(
        requested_speed_mps=hold['requested_speed_mps'],
        actual_speed_mps=actual_speed)
    excess=actual_speed-hold['requested_speed_mps']
    if excess>.75:
     hold['consecutive_excess_samples']+=1
     hold['maximum_consecutive_excess_samples']=max(
         hold['maximum_consecutive_excess_samples'],
         hold['consecutive_excess_samples'])
     reply=call('actor.Actor','SetVelocity',dict(
         actor_info=new_actor,velocity=hold['set_velocity_sdk_kmh']))
     if reply.get('status')!='STATUS_CODE_SUCCESS':
      raise RuntimeError('NPC route speed correction failed: '+str(reply))
     hold['calls']+=1
     hold['corrective_calls']+=1
     hold['last_reply']=reply
    else:
     hold['consecutive_excess_samples']=0
    if excess>2. or hold['consecutive_excess_samples']>=3:
     raise RuntimeError(
         f'NPC route speed hold exceeded by {excess:.3f} m/s for '
         f'{hold["consecutive_excess_samples"]} consecutive samples')
   if a.occlusion_at_s is not None and not occlusion_done and row['t']>=a.occlusion_at_s:
    ego_now=next(t for t in inventory_now['states'] if t['actor_info']['id']['value']=='Ego');first=ego_now['transform']['location'];second=truth['transform']['location']
    transform_block=dict(location=dict(x=(first['x']+second['x'])/2,y=(first['y']+second['y'])/2,z=second['z']+.35),rotation=dict(z=math.degrees(math.atan2(second['y']-first['y'],second['x']-first['x']))))
    occluder=dict(id={'value':'c_occluder_'+str(time.time_ns())},object_type='OBJECT_TYPE_VEHICLE')
    occlusion_started=time.monotonic()
    reply=call('actor.Actor','SpawnVehicle',dict(spawn_info=dict(actor_info=occluder,transform=transform_block,model_name='2014_Kia_K7',label='C actual LiDAR occlusion'),velocity=0.,pause=True));assert reply.get('status')=='STATUS_CODE_SUCCESS'
    spawned_actors.append(occluder);resize_trial_actor(n,occluder,1.25,1.25);occlusion_done=True
    summary['occlusion']=dict(actor=occluder,spawn_t_s=row['t'],reply=reply)
   if occluder is not None and time.monotonic()-occlusion_started>=a.occlusion_duration_s:
    summary['occlusion']['destroy']=call('actor.Actor','DestroyActor',occluder);summary['occlusion']['destroy_t_s']=row['t'];spawned_actors.remove(occluder);occluder=None
   if a.minimal_evidence:rows[-1]=compact_sample(row)
   else:writer.emit('samples',row)
   position=truth['transform']['location'];tracks=v.get('/dynamic_tracking/tracks',{}).get('tracks',[])
   near=[t for t in tracks if math.hypot(t['center_xy'][0]-position['x'],t['center_xy'][1]-position['y'])<5.]
   moving_match_sources.update((t['id'],t['observed_ns']) for t in near if t['motion']==('STATIC' if a.stationary_npc else 'MOVING') and t['age_s']<=.6)
   if a.phase_f_mixed_traffic:
    truth_by_id={state['actor_info']['id']['value']:state
        for state in inventory_now['states']}
    for actor_id,sources in f_additional_track_sources.items():
     actor_truth=truth_by_id.get(actor_id)
     if actor_truth is None:continue
     position=actor_truth['transform']['location']
     nearby=[track for track in tracks if math.hypot(
         track['center_xy'][0]-position['x'],
         track['center_xy'][1]-position['y'])<5.]
     sources.update((track['id'],track['observed_ns']) for track in nearby
         if track['motion']=='MOVING' and track['age_s']<=.6)
   if a.bus_stop_trial:
    if debug.get('dynamic_completed',0):
     raise RuntimeError('E stationary bus was incorrectly completed as a D moving overtake')
    if stage=='RETURN':seen_return=True
    if (stage in ('AVOID_ENTRY','AVOID_HOLD') and
        debug.get('selected_strategy') in ('LANE_STATIC','OFFSET_STATIC','LANE_CANDIDATES')):
     seen_avoid=True
    resumed=(seen_avoid and seen_return and stage=='NORMAL' and
        (debug.get('return_commits',0)>0 or debug.get('natural_rejoins',0)>0) and
        v.get('/planning/fsm_state')=='NORMAL_DRIVE' and
        v['/ego_vehicle_status']['speed_kmh']>=a.normal_speed_floor_kmh and
        v.get('/planning/target_speed',0)>=a.normal_speed_floor_kmh and
        sensor.get('ready') and len(moving_match_sources)>=20)
    normal_since=(normal_since or time.monotonic()) if resumed else None
    if normal_since is not None and time.monotonic()-normal_since>=a.normal_resume_seconds:
     summary.update(success=True,
         verification='MORAI_BUS_STOP_EQUIVALENT_STATIC_OVERTAKE_RETURN',
         normal_resumed_s=time.monotonic()-normal_since,
         static_track_source_count=len(moving_match_sources),
         return_commits=debug.get('return_commits',0),
         natural_rejoins=debug.get('natural_rejoins',0),
         bus_equivalent_geometry=summary.get('placement_scale_verification'))
     if a.minimal_evidence:rows[-1]=compact_sample(row)
     else:writer.emit('samples',row)
     break
   continue
  if state=='SENSOR_HOLD' and sensor_wait_started is None:sensor_wait_started=time.monotonic()
  if state not in ('SENSOR_HOLD','VALIDATING') and sensor.get('ready') and v.get('/planning/target_speed',0.)>0.:
   sensor_wait_started=None
  if sensor_wait_started is not None and time.monotonic()-sensor_wait_started>8.:
   raise RuntimeError('sensor recovery did not stabilize within trial supervision window')
  if state=='BLOCKED':raise RuntimeError('planner rejected: '+debug.get('reason',''))
  if debug.get('boundary_check_mode')=='avoidance' and debug.get('boundary_contact_reason'):
   raise RuntimeError('measured boundary contact: '+debug['boundary_contact_reason'])
  if a.follow_distance_m is not None and not a.expect_safe_stop:
   if v.get('/planning/fsm_state')=='EMERGENCY_STOP':
    raise RuntimeError('normal mission emergency stop: '+debug.get('reason','FSM_EMERGENCY_STOP'))
   summary['followed_distance_m']=route_index.project(v['pose'][:2])-a.start
   if abs(v.get('/control/path_error',0.))>1.5:raise RuntimeError('normal tracking error exceeds 1.5m')
   if summary['followed_distance_m']>=a.follow_distance_m:
    summary['success']=True;break
  if stage=='RETURN':seen_return=True
  if stage in ('AVOID_ENTRY','AVOID_HOLD'):seen_avoid=True
  resumed=(seen_avoid and stage=='NORMAL' and (debug.get('return_commits',0)>0 or debug.get('natural_rejoins',0)>0)
   and v.get('/planning/fsm_state')=='NORMAL_DRIVE' and v.get('/planning/target_speed',0.)>0.
   and v.get('/ego_vehicle_status',{}).get('speed_kmh',0.)>1. and sensor.get('ready'))
  normal_since=(normal_since or time.monotonic()) if resumed else None
  progress=route_index.project(v['pose'][:2])-a.start
  summary['followed_distance_m']=progress
  if not a.autonomous_goal and not a.expect_safe_stop and normal_since is not None and time.monotonic()-normal_since>=1. and progress>=a.minimum_progress_m:
   summary['normal_resumed_s']=time.monotonic()-normal_since;summary['success']=True;break
 else:
  if a.tracking_only_seconds and not a.tracking_ego_drive:
   first=summary['obstacle_state']['transform']['location'];last=rows[-1]['actor_truth_audit_only']['transform']['location']
   distance=math.hypot(last['x']-first['x'],last['y']-first['y'])
   actual=call('actor.Actor','GetActorState',ego['actor_info'])
   summary['tracking_measurement']=dict(npc_displacement_m=distance,moving_match_frames=len(moving_match_sources),
       actual_ego=actual,autonomous_overtake_qualified=False)
   if not math.isfinite(distance) or distance<=1. or len(moving_match_sources)<20 or not neutral_stopped_with_brake(actual):
    raise RuntimeError('disarmed moving NPC observation did not meet measurement and actual stop criteria')
   summary.update(success=True,verification='MORAI_DISARMED_TRACKING_ONLY_REQUIRES_INDEPENDENT_IDENTITY_AUDIT')
  else:
   if a.phase_f_mixed_traffic:summary['phase_f_proof']=phase_f_proof()
   raise RuntimeError(('F 60 km/h mixed traffic overtake and NORMAL return'
      if a.phase_f_mixed_traffic else
      ('E stationary bus overtake and NORMAL return'
      if a.bus_stop_trial else 'D dynamic overtake and NORMAL return'))+
      ' not completed within supervision duration')
 summary['phases']=phases;summary['candidate_and_selected_paths']=path_fingerprints
except BaseException as error:
 summary['error']=str(error) or type(error).__name__
 if getattr(error,'proof',None) is not None:
  summary['actor_truth_clock_failure']=error.proof
finally:
 # A second interrupt must not abort the physical stop/scene restoration.
 for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,signal.SIG_IGN)
 if a.phase_f_mixed_traffic:
  summary['tracking_permission_revalidations']=list(
      locals().get('tracking_permission_revalidations',[]))
  if 'phase_f_proof' in locals():summary['phase_f_proof']=phase_f_proof()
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
       n,ego['actor_info'],call,allow_sdk_emergency=False)
   summary['stop_confirmed']=summary['actual_ack_supervised_stop']['success']
  else:summary['stop_confirmed']=n.stop()
 except Exception as error:summary['stop_error']=str(error)
 if a.verify_actual_actuator and ego is not None:
  try:
   actual=call('actor.Actor','GetActorState',ego['actor_info']);summary['actual_actuator_after_stop']=actual
   if not neutral_stopped_with_brake(actual):
    summary['success']=False;summary['error']=summary.get('error')or'ROS 정지 후 실제 브레이크·정지 ACK 실패'
    n.set_parameters_remote({'enable_drive':False})
    deadline=time.monotonic()+8.
    while time.monotonic()<deadline:
     n.spin(.1);actual=call('actor.Actor','GetActorState',ego['actor_info'])
     if neutral_stopped_with_brake(actual):break
    summary['actual_after_ros_only_stop_retry']=actual
    summary['stop_confirmed']=neutral_stopped_with_brake(actual)
  except Exception as error:
   summary['stop_confirmed']=False;summary['actual_stop_error']=str(error)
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
  summary['phases']=[v for i,v in enumerate([r['values'].get('/planning/avoidance_debug',{}).get('stage') for r in rows]) if i==0 or v!=rows[i-1]['values'].get('/planning/avoidance_debug',{}).get('stage')]
 try:
  if not summary.get('stop_confirmed'):raise RuntimeError('restoration requires confirmed stationary Ego')
  summary['trial_actors_cleanup']=[]
  for actor in spawned_actors:
   current_inventory=call('actor.Actor','GetAllActorsState',dict(vehicle=True,pedestrian=True,obstacle=True))
   if not any(x['actor_info']['id']['value']==actor['id']['value'] for x in current_inventory.get('states',[])):
    summary['trial_actors_cleanup'].append(dict(actor=actor,already_absent=True,inventory=current_inventory))
    continue
   actual=call('actor.Actor','GetActorState',actor);reply=call('actor.Actor','DestroyActor',actor)
   summary['trial_actors_cleanup'].append(dict(state=actual,destroy=reply))
  if ego is not None:
   desired=ego['transform'];target=json.loads(json.dumps(desired))
   origin=json.load(open('/workspace/local_data/kcity_mgeo/global_info.json'))['local_origin_in_global']
   lon,lat=Transformer.from_crs(32652,4326,always_xy=True).transform(desired['location']['x']+origin[0],desired['location']['y']+origin[1])
   target['rotation']['z']+=math.degrees(grid_convergence(Proj(32652),lon,lat))
   restoration=[];summary['restore_ego']=restoration
   for attempt in range(6):
    reply=relocate_ego_ros(n,target)
    n.spin(.8)
    actual=call('actor.Actor','GetActorState',ego['actor_info'])
    error=math.degrees(math.atan2(math.sin(math.radians(desired['rotation']['z']-actual['transform']['rotation']['z'])),math.cos(math.radians(desired['rotation']['z']-actual['transform']['rotation']['z']))))
    actual_location=actual['transform']['location']
    position_error=math.hypot(actual_location['x']-desired['location']['x'],actual_location['y']-desired['location']['y'])
    restoration.append(dict(reply=reply,yaw_error_deg=error,
        position_error_m=position_error,actual=actual,
        ego_control='ROS2_CTRL_CMD_AND_MULTI_EGO_SETTING_PLACEMENT'))
    if a.verify_actual_actuator and not neutral_stopped_with_brake(actual):raise RuntimeError('장면 복원 중 실제 3축 중립·정지 유지 실패')
    if (a.verify_actual_actuator and actual.get(
        'vehicle_state',{}).get('gear_mode')!=ego.get(
            'vehicle_state',{}).get('gear_mode')):
     raise RuntimeError('장면 복원 중 기존 기어 유지 실패')
    if abs(error)<.02 and position_error<.05:break
    target['rotation']['z']+=error
   if abs(error)>=.02 or position_error>=.05:raise RuntimeError('Ego pose restoration not confirmed')
   summary['restore_ego']=restoration
  n.spin(3.)
  if original is not None and mission is not None:
   n.reset();n.set_parameters_remote(dict(mission,enable_drive=False,cruise_speed_kmh=original['cruise_speed_kmh'],sharp_curve_speed_kmh=original['sharp_curve_speed_kmh'],drive_duration_sec=original['drive_duration_sec']));n.spin(.8);n.reset()
  summary['final_stop_confirmed']=n.stop()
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
 if a.verify_actual_actuator and ego is not None:
  try:
   n.spin(.5);actual=call('actor.Actor','GetActorState',ego['actor_info']);summary['restoration_final_actual']=actual
   if (actual.get('vehicle_state',{}).get('gear_mode')!=ego.get(
       'vehicle_state',{}).get('gear_mode')
       or not neutral_stopped_with_brake(actual)):
    raise RuntimeError('장면 복원 종료 기존 기어·ROS 브레이크·정지 ACK 실패')
  except Exception as error:
   summary['restoration_final_brake_error']=repr(error);summary['success']=False;summary['restored']=False
 summary['saved_route_unchanged']=saved_hash==hashlib.sha256(saved.read_bytes()).hexdigest()
 with(a.output/'summary-before-recorders-close.json').open('x')as stream:
  json.dump(summary,stream,indent=2);stream.flush();os.fsync(stream.fileno())
 if bag is not None:
  try:
   if bag.poll() is None:
    signal_owned(bag_identity,signal.SIGINT)
    try:bag.wait(timeout=15.)
    except subprocess.TimeoutExpired:
     signal_owned(bag_identity,signal.SIGTERM);bag.wait(timeout=5.)
  except Exception as error:
   summary.setdefault('recorder_shutdown_errors',[]).append(dict(role='bag',error=repr(error),saved_identity=bag_identity))
   summary['success']=False
  summary['rosbag_exit_code']=bag.returncode
  summary['rosbag_metadata_present']=(a.output/'bag'/'metadata.yaml').exists()
 if bag_log is not None:bag_log.close()
 if ray_archive is not None:
  try:
   if ray_archive.poll() is None:signal_owned(ray_identity,signal.SIGTERM)
   ray_archive.wait(timeout=90.)
  except Exception as error:
   summary.setdefault('recorder_shutdown_errors',[]).append(dict(role='ray',error=repr(error),saved_identity=ray_identity))
   summary['success']=False
  summary['ray_source_archive_exit_code']=ray_archive.returncode
 if ray_archive_log is not None:ray_archive_log.close()
 if native_build is not None:
  try:
   if bag is not None and bag.poll()is None:raise RuntimeError('Recorder still open; no closed seal attempted')
   from s4_native_bag import seal
   proof=seal(a.output/'bag',a.output/'native-sqlite-byte-verification.jsonl',native_build)
   summary['native_bag_full_byte_verification']=dict(success=proof['success'],total_messages=proof['total_messages'],chunks=len(proof['files']))
  except Exception as error:summary['native_bag_verification_error']=str(error);summary['success']=False
 if a.ray_authoritative_raw:
  try:
   from s4_d_authoritative_raw import audit_closed_capture
   summary['authoritative_raw_closed_audit']=audit_closed_capture(a.output,summary)
  except Exception as error:
   summary['authoritative_raw_closed_audit_error']=repr(error);summary['success']=False
 try:writer.close()
 except Exception as error:summary['recorder_error']=str(error);summary['success']=False
 if a.minimal_evidence:rows[:]=[compact_sample(row) for row in rows]
 summary['observer_inbox_refresh_events']=[dict(t_s=row['t'],**row['observer_inbox_refresh']) for row in rows if 'observer_inbox_refresh' in row]
 summary['sample_seal']=finalize_samples(a.output,rows,
     canonical_link=not a.minimal_evidence)
 (a.output/'summary.json').write_text(json.dumps(summary,indent=2))
 print(json.dumps({k:v for k,v in summary.items() if k not in ('actors_before','actors_after','preflight','candidate_and_selected_paths','before_restore','final','ego_before','obstacle_state')}),flush=True)
 if n.actuator_observer is not None:n.actuator_observer.destroy_node()
 n.destroy_node();rclpy.shutdown()
raise SystemExit(0 if summary.get('success') and summary.get('restored') else 1)
