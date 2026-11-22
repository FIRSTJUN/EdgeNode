#!/usr/bin/env python3
"""Run a bounded diagnostic lane node and verify both debug streams.

Only the diagnostic node is started/stopped. No control or planning settings change.
"""
import argparse,json,os,signal,subprocess,time
from collections import Counter
from pathlib import Path
import cv2,numpy as np,rclpy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--seconds',type=float,default=10);a=p.parse_args()
    out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
    params=Path(__file__).resolve().parents[2]/'ros2_ws/src/edgenode_perception/config/lane_detection.kcity.yaml'
    log=(out/'node.log').open('w')
    proc=subprocess.Popen(['/usr/bin/python3','-c','from edgenode_perception.lane_detection_node import main; main()',
        '--ros-args','--params-file',str(params),'-p','enabled:=true','-p','compare_baseline_debug:=true'],stdout=log,stderr=log)
    rclpy.init();node=rclpy.create_node('lane_live_validation');counts={'baseline':0,'improved':0,'bev':0};reports=[]
    def receive(msg,name):
        counts[name]+=1
        im=cv2.imdecode(np.frombuffer(msg.data,np.uint8),1)
        if im is not None and counts[name]%10==1:cv2.imwrite(str(out/f'{name}_{counts[name]:04d}.jpg'),im)
    node.create_subscription(CompressedImage,'/perception/debug/lane_baseline/compressed',lambda m:receive(m,'baseline'),qos_profile_sensor_data)
    node.create_subscription(CompressedImage,'/perception/debug/lane_image/compressed',lambda m:receive(m,'improved'),qos_profile_sensor_data)
    node.create_subscription(CompressedImage,'/perception/debug/lane_bev/compressed',lambda m:receive(m,'bev'),qos_profile_sensor_data)
    node.create_subscription(String,'/perception/lane_geometry',lambda m:reports.append(json.loads(m.data)),10)
    try:
        start=time.monotonic()
        while time.monotonic()-start<a.seconds and proc.poll() is None:rclpy.spin_once(node,timeout_sec=.1)
    finally:
        proc.send_signal(signal.SIGINT)
        try:proc.wait(timeout=5)
        except subprocess.TimeoutExpired:proc.terminate();proc.wait(timeout=5)
        node.destroy_node();rclpy.shutdown();log.close()
    summary=dict(debug_frames=counts,geometry_messages=len(reports),fresh_messages=sum(r.get('fresh',False) for r in reports),
        reasons=sorted({r.get('freshness_reason','') for r in reports}),
        bev_statuses=sorted({r.get('bev_status','NOT_IMPLEMENTED') for r in reports}),
        reference_states=dict(Counter(r.get('lane_reference',{}).get('state','DISABLED') for r in reports)),
        width_memory_states=dict(Counter(r.get('lane_reference',{}).get('width',{}).get('status','DISABLED') for r in reports)),
        virtual_boundaries=sum(r.get('lane_reference',{}).get('virtual_boundary') is not None for r in reports),
        inferred_metric_outputs_blocked=all(r.get('lane_reference',{}).get('width',{}).get('units')!='METERS' and not (r.get('lane_reference',{}).get('virtual_boundary') or {}).get('points_base_m') for r in reports if r.get('bev_status')!='VALID'),
        metric_outputs_blocked=all(r.get('lane_width_m') is None and r.get('center_error_m') is None and not r.get('ground_boundaries_base_m') for r in reports),
        processing_ms_median=float(np.median([r['processing_ms'] for r in reports if r.get('processing_ms') is not None])) if any(r.get('processing_ms') is not None for r in reports) else None)
    (out/'reports.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in reports));(out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
    if not all(counts.values()):raise SystemExit('Missing debug stream')
if __name__=='__main__':main()
