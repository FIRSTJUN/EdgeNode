#!/usr/bin/env python3
"""Read-only native failure, process, DDS and existing observer audit."""
import argparse
from datetime import datetime,timezone
import hashlib
import json
from pathlib import Path
import re
import shlex
import subprocess
import time


def command(args):
    try:
        r=subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,timeout=25)
        return dict(exit_code=r.returncode,stdout=r.stdout,stderr=r.stderr)
    except subprocess.TimeoutExpired:return dict(exit_code=None,error='READ_COMMAND_TIMEOUT')


def log_signature(data):
    text=data.decode(errors='replace')
    offsets=re.findall(r'UnityPlayer\.so\(\+(0x[0-9a-fA-F]+)\)',text)
    return dict(sha256=hashlib.sha256(data).hexdigest(),native_stacktraces=text.count('Native stacktrace:'),
        unity_player_stack_offsets=offsets,
        unity_version=re.findall(r'Initialize engine version:([^\n]+)',text),
        exact_crash_timestamp=None,timestamp_reason='No absolute crash timestamp established from stack text alone')


def main():
    p=argparse.ArgumentParser();p.add_argument('--log',action='append',required=True)
    p.add_argument('--observer-status',required=True);p.add_argument('--output',required=True);a=p.parse_args()
    out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
    logs=[]
    for i,name in enumerate(a.log):
        path=Path(name);raw=path.read_bytes();(out/f'native_{i}.log').write_bytes(raw)
        logs.append(dict(source=name,file_mtime_ns=path.stat().st_mtime_ns,
            file_mtime_is_exact_crash_time=False,**log_signature(raw)))
    observer=Path(a.observer_status);before=json.loads(observer.read_text());time.sleep(1.1);after=json.loads(observer.read_text())
    snapshots=dict(before=before,after=after,received_camera_delta=after['counts'].get('/camera/image/compressed',0)-before['counts'].get('/camera/image/compressed',0))
    graph_script='''import json,time,rclpy
rclpy.init(); n=rclpy.create_node('native_failure_graph_audit');start=time.monotonic()
while time.monotonic()-start<3:n.get_clock();rclpy.spin_once(n,timeout_sec=.1)
topics={}
for t in ['/camera/image/compressed','/camera/image/compressed/info','/planning/local_path','/localization/odometry','/ctrl_cmd']:
 topics[t]=[dict(node=x.node_name,type=x.topic_type,reliability=str(x.qos_profile.reliability),durability=str(x.qos_profile.durability)) for x in n.get_publishers_info_by_topic(t)]
print(json.dumps(dict(publishers=topics,observer_nodes=n.get_node_names().count('camera_reception_observer'))))
n.destroy_node();rclpy.shutdown()
'''
    graph=command(['docker','exec','edgenode-autonomous-1','bash','-lc','source /opt/ros/humble/setup.bash; python3 -c '+shlex.quote(graph_script)])
    reads=dict(graph=graph,
        processes=command(['docker','exec','morai-humble-gui','ps','-eo','pid,ppid,stat,etime,comm']),
        containers=command(['docker','inspect','morai-humble-gui','edgenode-autonomous-1','--format',
            '{{.Name}} Running={{.State.Running}} OOMKilled={{.State.OOMKilled}} RestartCount={{.RestartCount}} StartedAt={{.State.StartedAt}}']),
        morai_docker_log=command(['docker','logs','--timestamps','--tail','40','morai-humble-gui']),
        edgenode_docker_log=command(['docker','logs','--timestamps','--tail','40','edgenode-autonomous-1']),
        gpu_current_only=command(['nvidia-smi','--query-gpu=name,driver_version,memory.used,memory.total','--format=csv,noheader']))
    report=dict(observed_at_utc=datetime.now(timezone.utc).isoformat(),logs=logs,observer=snapshots,reads=reads,
        no_restart_performed=True,no_camera_observer_started=True,root_cause='UNKNOWN',
        interpretation='Process/DDS endpoint survival is not evidence of camera data flow; native stack similarity is not a causal proof.')
    (out/'audit.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(dict(logs=logs,received_camera_delta=snapshots['received_camera_delta'],source_age_s=after['source_age_s'],root_cause='UNKNOWN'),indent=2))


if __name__=='__main__':main()
