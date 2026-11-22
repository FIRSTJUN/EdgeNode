#!/usr/bin/env python3
"""Run ONLY stage-one read-only trial alongside existing ROS nodes, record status."""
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
    p=argparse.ArgumentParser()
    p.add_argument('--duration',type=float,default=5.)
    p.add_argument('--output',required=True)
    args=p.parse_args()
    if not 0 < args.duration <= 60:
        p.error('duration must be in (0,60] seconds')
    output=Path(args.output)
    output.mkdir(parents=True,exist_ok=False)
    rclpy.init()
    trial=MoraiTrialNode()
    trial.set_parameters([Parameter('enabled',value=True)])
    observer=rclpy.create_node('pedestrian_trial_record_only')
    rows=[]
    observer.create_subscription(String,'/pedestrian_test/status',lambda m: rows.append(json.loads(m.data)),10)
    executor=SingleThreadedExecutor()
    executor.add_node(trial);executor.add_node(observer)
    end=time.monotonic()+args.duration
    try:
        while time.monotonic()<end:
            executor.spin_once(timeout_sec=.05)
        (output/'status.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
        summary=dict(source='CURRENT_ROS_READ_ONLY_STAGE_ONE',samples=len(rows),
                     last_input_receive_age_s={k:time.monotonic()-v for k,v in trial.times.items()},
                     all_zero_target=bool(rows) and all(r['target_speed_kmh']==0 for r in rows),
                     all_actuation_disabled=bool(rows) and all(r['actuation_enabled'] is False for r in rows),
                     all_hold=bool(rows) and all(r['state']=='STOP_HOLD' for r in rows),
                     rejection_reasons=sorted({v for r in rows for v in r['rejection_reasons']}))
        (output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        print(json.dumps(summary,indent=2))
    finally:
        executor.shutdown();trial.destroy_node();observer.destroy_node();rclpy.shutdown()


if __name__=='__main__':
    main()
