#!/usr/bin/env python3
"""Bounded isolated diagnostic pipeline; shuts down only its own nodes."""
import argparse
import json
import time
from collections import Counter
from pathlib import Path
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from edgenode_perception.lane_detection_node import LaneDetectionNode
from edgenode_perception.lane_path_alignment_node import LanePathAlignmentNode


def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--output',required=True)
    ap.add_argument('--calibration',default='')
    ap.add_argument('--seconds',type=float,default=10); args=ap.parse_args()
    out=Path(args.output); out.mkdir(parents=True,exist_ok=False)
    params=Path(__file__).resolve().parents[2]/'ros2_ws/src/edgenode_perception/config/lane_detection.kcity.yaml'
    # Keep diagnostic validation off every existing perception consumer topic.
    remaps=[]
    for topic in ('lane_geometry','lane_error','lane_confidence','lane_detection_mode','lane_path_alignment'):
        remaps+=['-r',f'/perception/{topic}:=/validation/{topic}']
    calibration_value=args.calibration or '""'
    rclpy.init(args=['--ros-args','--params-file',str(params),'-p','enabled:=true',
                     '-p','publish_debug:=false','-p','compare_baseline_debug:=false',
                     '-p',f'bev_calibration_path:={calibration_value}',
                     '-p',f'calibration_path:={calibration_value}',*remaps])
    detector=LaneDetectionNode(); alignment=LanePathAlignmentNode()
    calibration_loaded=alignment.projector.calibration is not None
    observer=rclpy.create_node('lane_alignment_validation'); reports=[]; results=[]
    observer.create_subscription(String,'/validation/lane_geometry',lambda m:reports.append(json.loads(m.data)),10)
    observer.create_subscription(String,'/validation/lane_path_alignment',lambda m:results.append(json.loads(m.data)),10)
    executor=SingleThreadedExecutor()
    for node in (detector,alignment,observer):executor.add_node(node)
    start=time.monotonic()
    try:
        while time.monotonic()-start<args.seconds:executor.spin_once(timeout_sec=.05)
    finally:
        elapsed=time.monotonic()-start
        for node in (detector,alignment,observer):node.destroy_node()
        executor.shutdown(); rclpy.shutdown()
    unique={r['source_stamp_s']:r for r in reports if r.get('fresh')}
    ms=[r['processing_ms'] for r in unique.values()]
    summary=dict(duration_s=elapsed,unique_images=len(unique),processed_images_per_s=len(unique)/elapsed,
        callback_ms_median=float(np.median(ms)) if ms else None,callback_ms_p95=float(np.percentile(ms,95)) if ms else None,
        alignment_statuses=dict(Counter(r['status'] for r in results)),
        alignment_reasons=dict(Counter(r['reason'] for r in results)),
        metric_outputs_blocked=all(not r['lane_center_map_m'] and not r['lateral_offset_m'] for r in results),
        unknown_metric_outputs_blocked=all(not r['lane_center_map_m'] and not r['lateral_offset_m'] for r in results if r['status']=='UNKNOWN'),
        calibration_loaded=calibration_loaded,valid_metric_results=sum(r['status']=='VALID' for r in results),
        actuation_enabled=False,debug_jpeg_enabled=False,private_validation_topics=True)
    for name,rows in [('geometry',reports),('alignment',results)]:
        (out/(name+'.jsonl')).write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in rows))
    (out/'summary.json').write_text(json.dumps(summary,indent=2)); print(json.dumps(summary,indent=2))
    if not unique or not results or not summary['unknown_metric_outputs_blocked'] or (not calibration_loaded and not summary['metric_outputs_blocked']):
        raise SystemExit('LIVE_VALIDATION_FAILED')


if __name__=='__main__':main()
