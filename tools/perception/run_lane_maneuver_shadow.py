#!/usr/bin/env python3
"""Bounded isolated live observer. No launch/kill/control operations."""
import argparse,json,time
from collections import Counter
from pathlib import Path
import rclpy
from rclpy.parameter import Parameter
from edgenode_perception.lane_maneuver_shadow_node import LaneManeuverShadowNode

def main():
 p=argparse.ArgumentParser();p.add_argument('--duration',type=float,default=15);p.add_argument('--output',required=True);p.add_argument('--map-dir',default='/workspace/local_data/kcity_mgeo');a=p.parse_args()
 if not 0<a.duration<=60:p.error('duration must be in (0,60]')
 rclpy.init();n=LaneManeuverShadowNode(parameter_overrides=[Parameter('enabled',value=True),Parameter('map_dir',value=a.map_dir),Parameter('record_dir',value=a.output)])
 start=time.monotonic()
 try:
  while time.monotonic()-start<a.duration:rclpy.spin_once(n,timeout_sec=.03)
  publishers=n.get_publisher_names_and_types_by_node(n.get_name(),'/')
  n.destroy_node();rclpy.shutdown()
  rows=[json.loads(x) for x in (Path(a.output)/'frames.jsonl').read_text().splitlines()]
  summary=dict(source='REAL_KCITY_LIVE',duration_s=a.duration,evaluations=len(rows),states=dict(Counter(x['result']['state'] for x in rows)),rejection_reasons=dict(Counter(y for x in rows for y in x['result']['rejection_reasons'])),input_counts=rows[-1]['result']['input_counts'] if rows else {},publishers=publishers,all_actuation_disabled=all(x['result']['actuation_enabled'] is False and x['result']['approved'] is False for x in rows))
  (Path(a.output)/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
 except BaseException:
  if rclpy.ok():n.destroy_node();rclpy.try_shutdown()
  raise
if __name__=='__main__':main()
