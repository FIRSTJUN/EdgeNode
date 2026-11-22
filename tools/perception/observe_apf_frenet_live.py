#!/usr/bin/env python3
"""Bounded live sensor recording only; existing detector/fusion shadow publishers."""
import argparse,json,math,tempfile,time
from collections import Counter
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from rclpy.executors import SingleThreadedExecutor
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict
from nav_msgs.msg import Path as RosPath,Odometry
from sensor_msgs.msg import CompressedImage,PointCloud2
from std_msgs.msg import String
from edgenode_perception.person_detector_node import PersonDetectorNode
from edgenode_perception.pedestrian_fusion_node import PedestrianFusionNode

PREFIX='/shadow/apf_frenet_live'

class Recorder(Node):
 def __init__(self,out):
  super().__init__('apf_frenet_live_recorder');self.out=out;self.latest={};self.receipts={};self.counts=Counter();self.rows=[];self.events=(out/'events.jsonl').open('w');self.subs=[];self.discovered=set();self.graph=[];self.camera_stamps=[];self.cloud_stamps=[]
  for key,topic,kind in [('local_path','/planning/local_path',RosPath),('global_path','/planning/global_path',RosPath),('odom','/localization/odometry',Odometry),('fusion',PREFIX+'/fusion',String),('person',PREFIX+'/person_detections',String)]:
   self.subs.append(self.create_subscription(kind,topic,lambda m,k=key:self.save(k,m),qos_profile_sensor_data if key=='odom' else 10))
   if key.endswith('path'):
    self.subs.append(self.create_subscription(kind,topic,lambda m,k=key:self.save(k,m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)))
  self.subs.append(self.create_subscription(CompressedImage,'/camera/image/compressed',self.camera,qos_profile_sensor_data));self.subs.append(self.create_subscription(PointCloud2,'/lidar/points',self.cloud,qos_profile_sensor_data))
  self.create_timer(.5,self.tick);self.create_timer(1.,self.discover)
 def discover(self):
  requested={'/planning/state','/planning/drive_status','/planning/last_safety_stop','/planning/target_speed','/planning/fsm_state','/planning/current_link','/planning/map_match_status','/localization/status','/ctrl_cmd','/ego_vehicle_status','/pedestrian_test/status'}
  self.graph=self.get_topic_names_and_types()
  for topic,types in self.graph:
   if topic in requested and topic not in self.discovered:
    try:self.subs.append(self.create_subscription(get_message(types[0]),topic,lambda m,k=topic:self.save(k,m),qos_profile_sensor_data));self.discovered.add(topic)
    except (ImportError,AttributeError,ModuleNotFoundError) as exc:self.latest[topic+'_error']=str(exc)
 def save(self,key,msg):
  now=time.monotonic();self.counts[key]+=1;self.receipts[key]=now
  if isinstance(msg,RosPath):data=dict(frame_id=msg.header.frame_id,stamp_s=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,points=[[p.pose.position.x,p.pose.position.y] for p in msg.poses])
  elif isinstance(msg,Odometry):
   p=msg.pose.pose;q=p.orientation;data=dict(frame_id=msg.header.frame_id,child_frame_id=msg.child_frame_id,stamp_s=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,ego=[p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))],velocity=[msg.twist.twist.linear.x,msg.twist.twist.linear.y])
  else:
   data=message_to_ordereddict(msg)
   if isinstance(msg,String):
    try:data=json.loads(msg.data)
    except (ValueError,TypeError):data=msg.data
  self.latest[key]=data
  # Keep source messages for replay; no sensor data fabrication.
  self.events.write(json.dumps(dict(key=key,receive_monotonic=now,data=data),allow_nan=False)+'\n')
 def camera(self,msg):
  self.counts['camera']+=1;self.camera_stamps.append(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
  if self.counts['camera']==1:(self.out/'first_camera.jpg').write_bytes(bytes(msg.data))
  self.last_camera=bytes(msg.data)
 def cloud(self,msg):self.counts['lidar']+=1;self.cloud_stamps.append(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
 def tick(self):self.rows.append(dict(now_s=self.get_clock().now().nanoseconds*1e-9,receive_monotonic=time.monotonic(),latest=dict(self.latest),receive_age_s={k:time.monotonic()-v for k,v in self.receipts.items()}))


def main():
 p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--duration',type=float,default=40);a=p.parse_args()
 if not 0<a.duration<=60:p.error('duration must be (0,60]')
 out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
 mapping={'/perception/person_detections':PREFIX+'/person_detections','/perception/person/debug/compressed':PREFIX+'/person_debug/compressed','/perception/pedestrian_fusion_diagnostics':PREFIX+'/fusion','person_detector_node:__node':'live_apf_person_source','pedestrian_fusion_shadow_node:__node':'live_apf_fusion_source'};args=['--ros-args']
 for old,new in mapping.items():args+=['-r',old+':='+new]
 with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml') as params:
  params.write('live_apf_person_source:\n  ros__parameters:\n    model_path: /workspace/yolo26n.pt\n    inference_hz: 4.0\n    publish_debug: false\nlive_apf_fusion_source:\n  ros__parameters:\n    camera_calibration_path: /workspace/local_data/pedestrian_validation/person_fusion/calibration.candidate.json\n    calibration_verified: false\n');params.flush();args+=['--params-file',params.name]
  rclpy.init(args=args);nodes=[];executor=SingleThreadedExecutor()
  try:
   person=PersonDetectorNode();nodes.append(person);fusion=PedestrianFusionNode();nodes.append(fusion);recorder=Recorder(out);nodes.append(recorder)
   pubs={n.get_name():n.get_publisher_names_and_types_by_node(n.get_name(),'/') for n in nodes}
   if any(not topic.startswith(PREFIX+'/') and topic not in ['/rosout','/parameter_events'] for ls in pubs.values() for topic,types in ls):raise RuntimeError('NON_SHADOW_PUBLISHER')
   (out/'publishers.json').write_text(json.dumps(pubs,indent=2))
   for n in nodes:executor.add_node(n)
   begin=time.monotonic()
   while time.monotonic()-begin<a.duration:executor.spin_once(timeout_sec=.02)
   recorder.events.close();(out/'snapshots.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in recorder.rows));(out/'graph.json').write_text(json.dumps(recorder.graph,indent=2));
   if hasattr(recorder,'last_camera'):(out/'last_camera.jpg').write_bytes(recorder.last_camera)
   summary=dict(mode='SHADOW_ONLY',actuation_enabled=False,provenance='LIVE_MORAI_SENSORS',duration_s=time.monotonic()-begin,snapshots=len(recorder.rows),counts=dict(recorder.counts),model_connected=person.model is not None,person_completed=person.completed,paired_clouds=fusion.paired_clouds,pairing_status=fusion.pairing_status,calibration_verified=False,publishers=pubs,latest=recorder.latest)
   (out/'capture_summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False));print(json.dumps({k:v for k,v in summary.items() if k!='latest'},indent=2),flush=True)
  finally:
   executor.shutdown()
   for n in reversed(nodes):n.destroy_node()
   rclpy.try_shutdown()
if __name__=='__main__':main()
