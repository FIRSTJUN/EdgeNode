#!/usr/bin/env python3
"""Bounded read-only live stack: existing lane/YOLO/fusion, isolated topic outputs."""
import argparse,json,tempfile,time
from pathlib import Path
from collections import Counter
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from edgenode_perception.lane_detection_node import LaneDetectionNode
from edgenode_perception.person_detector_node import PersonDetectorNode
from edgenode_perception.pedestrian_fusion_node import PedestrianFusionNode
from edgenode_perception.lane_maneuver_shadow_node import LaneManeuverShadowNode,PREFIX

def main():
 p=argparse.ArgumentParser();p.add_argument('--duration',type=float,default=15);p.add_argument('--output',required=True);p.add_argument('--model',default='/workspace/yolo26n.pt');p.add_argument('--map-dir',default='/workspace/local_data/kcity_mgeo');p.add_argument('--fusion-calibration',default='/workspace/local_data/pedestrian_validation/person_fusion/calibration.candidate.json');a=p.parse_args()
 if not 0<a.duration<=60:p.error('duration must be in (0,60]')
 mapping={'/perception/lane_geometry':PREFIX+'/source/lane_geometry','/perception/lane_error':PREFIX+'/source/lane_error','/perception/lane_confidence':PREFIX+'/source/lane_confidence','/perception/lane_detection_mode':PREFIX+'/source/lane_mode','/perception/debug/lane_image/compressed':PREFIX+'/source/lane_debug/compressed','/perception/person_detections':PREFIX+'/source/person_detections','/perception/person/debug/compressed':PREFIX+'/source/person_debug/compressed','/perception/pedestrian_fusion_diagnostics':PREFIX+'/source/fusion'}
 names={'lane_detection_node':'maneuver_lane_source','person_detector_node':'maneuver_person_source','pedestrian_fusion_shadow_node':'maneuver_fusion_source'}
 args=['--ros-args']
 for old,new in mapping.items():args+=['-r',old+':='+new]
 for old,new in names.items():args+=['-r',old+':__node:='+new]
 with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml') as params:
  params.write('maneuver_person_source:\n  ros__parameters:\n    model_path: '+json.dumps(a.model)+'\n    inference_hz: 4.0\n    publish_debug: false\nmaneuver_fusion_source:\n  ros__parameters:\n    camera_calibration_path: '+json.dumps(a.fusion_calibration)+'\n    calibration_verified: false\n');params.flush();args+=['--params-file',params.name]
  rclpy.init(args=args)
  nodes=[];executor=SingleThreadedExecutor()
  try:
   lane=LaneDetectionNode();nodes.append(lane);lane.set_parameters([Parameter('enabled',value=True)])
   person=PersonDetectorNode();nodes.append(person)
   fusion=PedestrianFusionNode();nodes.append(fusion)
   policy=LaneManeuverShadowNode(parameter_overrides=[Parameter('enabled',value=True),Parameter('map_dir',value=a.map_dir),Parameter('record_dir',value=a.output)]);nodes.append(policy)
   publishers={n.get_name():n.get_publisher_names_and_types_by_node(n.get_name(),'/') for n in nodes}
   for pubs in publishers.values():
    if any(not topic.startswith(PREFIX+'/') and topic not in ['/rosout','/parameter_events'] for topic,types in pubs):raise RuntimeError('NON_SHADOW_PUBLISHER_BLOCKED')
   for n in nodes:executor.add_node(n)
   started=time.monotonic()
   while time.monotonic()-started<a.duration:executor.spin_once(timeout_sec=.02)
   counts=dict(lane_raw=lane.raw_count,lane_valid=lane.valid_count,person_received=person.received,person_completed=person.completed,person_model_connected=person.model is not None,fusion_pairing=fusion.pairing_status,fusion_paired_clouds=fusion.paired_clouds)
  finally:
   executor.shutdown()
   for n in reversed(nodes):n.destroy_node()
   rclpy.try_shutdown()
 rows=[json.loads(x) for x in (Path(a.output)/'frames.jsonl').read_text().splitlines()]
 summary=dict(source='REAL_KCITY_ISOLATED_SENSOR_STACK',duration_s=a.duration,evaluations=len(rows),states=dict(Counter(r['result']['state'] for r in rows)),source_counts=counts,input_counts=rows[-1]['result']['input_counts'] if rows else {},rejection_reasons=dict(Counter(reason for r in rows for reason in r['result']['rejection_reasons'])),fusion_statuses=dict(Counter(r['frame'].get('fusion',{}).get('fusion_status','MISSING') for r in rows)),publishers=publishers,all_actuation_disabled=all(r['result']['actuation_enabled'] is False and r['result']['approved'] is False for r in rows))
 (Path(a.output)/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
