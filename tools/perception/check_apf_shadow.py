#!/usr/bin/env python3
"""New APF node alongside existing nodes: isolated outputs, no command consumer."""
import argparse
import json
import time
from pathlib import Path
import rclpy
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from edgenode_perception.morai_trial_node import MoraiTrialNode


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--duration',type=float,default=10.)
    parser.add_argument('--output',required=True)
    args=parser.parse_args()
    if not 0<args.duration<=60:parser.error('duration must be in (0,60]')
    output=Path(args.output);output.mkdir(parents=True,exist_ok=False)
    remaps=[]
    for name in ('status','reference_path','selected_path','candidate_left','candidate_right',
                 'local_path','target_speed','emergency_stop'):
        remaps+=['-r','/pedestrian_test/'+name+':=/pedestrian_test/apf/'+name]
    rclpy.init(args=['--ros-args']+remaps)
    trial=MoraiTrialNode('pedestrian_apf_shadow_observation')
    trial.set_parameters([Parameter('enabled',value=True)])
    observer=rclpy.create_node('apf_record_only')
    rows=[]
    observer.create_subscription(String,'/pedestrian_test/apf/status',lambda m:rows.append(json.loads(m.data)),10)
    executor=SingleThreadedExecutor()
    executor.add_node(trial);executor.add_node(observer)
    start=time.monotonic()
    try:
        while time.monotonic()-start<args.duration:executor.spin_once(timeout_sec=.02)
        (output/'status.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
        summary=dict(source='LIVE_CURRENT_ROS_APF_SHADOW',samples=len(rows),
                     received_inputs=sorted(trial.times),
                     frames_with_candidates=sum(bool(r['candidates']) for r in rows),
                     frames_with_selected_detour=sum(r.get('selected_side') is not None for r in rows),
                     all_hold=bool(rows) and all(r['state']=='STOP_HOLD' for r in rows),
                     all_actuation_disabled=bool(rows) and all(r['actuation_enabled'] is False for r in rows),
                     selection_statuses=sorted({r.get('selection_status','INVALID_INPUT') for r in rows}),
                     reasons=sorted({v for r in rows for v in r['rejection_reasons']}))
        (output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        print(json.dumps(summary,indent=2))
    finally:
        executor.shutdown();trial.destroy_node();observer.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
