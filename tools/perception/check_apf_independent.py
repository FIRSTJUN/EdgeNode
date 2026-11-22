#!/usr/bin/env python3
"""Read-only APF observer with isolated existing YOLO/LiDAR fusion sources."""
import argparse,json,math,tempfile,time
from collections import Counter
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from nav_msgs.msg import Path as RosPath,Odometry
from sensor_msgs.msg import CompressedImage
from edgenode_perception.person_detector_node import PersonDetectorNode
from edgenode_perception.pedestrian_fusion_node import PedestrianFusionNode
from edgenode_perception.apf_diagnostics import evaluate

PREFIX='/shadow/apf_independent'


class Observer(Node):
 def __init__(self,out):
  super().__init__('apf_independent_observer');self.out=out;self.latest={};self.received={};self.rows=[];self.first_image=False;self.previous={}
  self.pub=self.create_publisher(String,PREFIX+'/status',5)
  for key,kind,topic in [('fusion',String,PREFIX+'/fusion'),('path',RosPath,'/planning/local_path'),('odom',Odometry,'/localization/odometry')]:self.create_subscription(kind,topic,lambda m,k=key:self.save(k,m),qos_profile_sensor_data if key=='odom' else 5)
  self.create_subscription(CompressedImage,'/camera/image/compressed',self.image,qos_profile_sensor_data)
  self.create_timer(.2,self.tick)
 def save(self,key,msg):self.latest[key]=msg;self.received[key]=time.monotonic()
 def image(self,msg):
  if not self.first_image:(self.out/'first_camera.jpg').write_bytes(bytes(msg.data));self.first_image=True
 @staticmethod
 def stamp(msg):return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
 def tick(self):
  now=self.get_clock().now().nanoseconds*1e-9
  r=dict(mode='SHADOW_ONLY',actuation_enabled=False,approved=False,provenance='LIVE_REAL_SENSOR_OBSERVATION',input_status='UNKNOWN',profiles={},reason='MISSING_INPUT')
  row=dict(stamp_s=now,result=r)
  try:
   if not all(k in self.latest for k in ['fusion','path','odom']):raise ValueError('MISSING_INPUT')
   d=json.loads(self.latest['fusion'].data);p=self.latest['path'];o=self.latest['odom'];pose=o.pose.pose;q=pose.orientation
   if p.header.frame_id!='map' or o.header.frame_id!='map' or o.child_frame_id!='base_link':raise ValueError('FRAME_MISMATCH')
   if not all(0<=now-self.stamp(msg)<=.5 for msg in [p,o]) or not 0<=now-d['stamp_s']<=.5 or not all(time.monotonic()-self.received[k]<=.5 for k in ['path','odom','fusion']):raise ValueError('STALE_INPUT')
   points=[[x.pose.position.x,x.pose.position.y] for x in p.poses];ego=[pose.position.x,pose.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
   r=evaluate(points,d.get('tracks',[]),ego,provenance='LIVE_REAL_SENSOR_OBSERVATION',verified_input=False,previous=self.previous)
   self.previous={name:value['selected_side'] for name,value in r['profiles'].items()}
   row.update(path=points,ego=ego,tracks=d.get('tracks',[]),fusion=d,result=r)
  except (ValueError,KeyError,TypeError) as exc:r['reason']=str(exc);self.previous={}
  self.rows.append(row);self.pub.publish(String(data=json.dumps(r,allow_nan=False)))


def main():
 p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--duration',type=float,default=15);a=p.parse_args()
 if not 0<a.duration<=60:p.error('duration must be in (0,60]')
 out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
 mapping={'/perception/person_detections':PREFIX+'/person_detections','/perception/person/debug/compressed':PREFIX+'/person_debug/compressed','/perception/pedestrian_fusion_diagnostics':PREFIX+'/fusion','person_detector_node:__node':'apf_person_source','pedestrian_fusion_shadow_node:__node':'apf_fusion_source'}
 args=['--ros-args']
 for old,new in mapping.items():args+=['-r',old+':='+new]
 with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml') as params:
  params.write('apf_person_source:\n  ros__parameters:\n    model_path: /workspace/yolo26n.pt\n    inference_hz: 4.0\n    publish_debug: false\napf_fusion_source:\n  ros__parameters:\n    camera_calibration_path: /workspace/local_data/pedestrian_validation/person_fusion/calibration.candidate.json\n    calibration_verified: false\n');params.flush();args+=['--params-file',params.name]
  rclpy.init(args=args);nodes=[];executor=SingleThreadedExecutor()
  try:
   person=PersonDetectorNode();nodes.append(person);fusion=PedestrianFusionNode();nodes.append(fusion);observer=Observer(out);nodes.append(observer)
   pubs={n.get_name():n.get_publisher_names_and_types_by_node(n.get_name(),'/') for n in nodes}
   if any(not topic.startswith(PREFIX+'/') and topic not in ['/rosout','/parameter_events'] for ls in pubs.values() for topic,types in ls):raise RuntimeError('NON_SHADOW_PUBLISHER')
   for n in nodes:executor.add_node(n)
   start=time.monotonic()
   while time.monotonic()-start<a.duration:executor.spin_once(timeout_sec=.02)
   rows=observer.rows;counts=dict(person_received=person.received,person_completed=person.completed,model_connected=person.model is not None,paired_clouds=fusion.paired_clouds)
  finally:
   executor.shutdown()
   for n in reversed(nodes):n.destroy_node()
   rclpy.try_shutdown()
 (out/'frames.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in rows))
 summary=dict(source='LIVE_REAL_SENSOR_OBSERVATION',samples=len(rows),duration_s=a.duration,counts=counts,
  frames_with_tracks=sum(bool(r.get('tracks')) for r in rows),maximum_boxes=max((r.get('fusion',{}).get('camera_person_boxes',0) for r in rows),default=0),
  stationary_verified_tracks=sum(t.get('pedestrian') is True and t.get('measurement_valid') is True and t.get('distance_accuracy_validated') is True and t.get('velocity_accuracy_validated') is True and t.get('pedestrian_risk',{}).get('motion')=='STATIONARY' for r in rows for t in r.get('tracks',[])),
  input_statuses=dict(Counter(r['result']['input_status'] for r in rows)),stage_D='INCOMPLETE_UNLESS_VERIFIED_STATIONARY_SCENE_PRESENT',publishers=pubs,all_actuation_disabled=all(r['result']['actuation_enabled'] is False for r in rows))
 (out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
