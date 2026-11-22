#!/usr/bin/env python3
"""Read-only live validation: isolated Planning output, existing Control untouched."""
import argparse,json,signal,subprocess,time
from pathlib import Path as FilePath
import rclpy
from std_msgs.msg import String,Float32
from nav_msgs.msg import Path
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParameters

P='/shadow/apf_integration'


def main():
 p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--duration',type=float,default=10.);a=p.parse_args()
 if not 5<=a.duration<=30:p.error('duration must be 5..30s')
 out=FilePath(a.output);out.mkdir(parents=True,exist_ok=False);rclpy.init();node=rclpy.create_node('apf_planning_readonly_check');rows=[];speeds=[];paths=[];raw=[]
 for name in ['apf_status','apf_provider_status']:
  node.create_subscription(String,P+'/'+name,lambda msg,n=name:rows.append(dict(topic=n,data=json.loads(msg.data))),10)
 node.create_subscription(Float32,P+'/target_speed',lambda m:speeds.append(m.data),10)
 node.create_subscription(Path,P+'/local_path',lambda m:paths.append(len(m.poses)),10)
 node.create_subscription(Path,P+'/reference_local_path',lambda m:raw.append(len(m.poses)),10)
 def graph():return {topic:[dict(name=e.node_name,namespace=e.node_namespace,gid=list(e.endpoint_gid)) for e in node.get_publishers_info_by_topic(topic)] for topic in ['/ctrl_cmd','/planning/local_path','/planning/target_speed']}
 start=time.monotonic()
 while time.monotonic()-start<2:rclpy.spin_once(node,timeout_sec=.05)
 before=graph();log=(out/'launch.log').open('w');proc=subprocess.Popen(['ros2','launch','edgenode_perception','apf_planning_integration.launch.py','record_dir:='+str(out/'record')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 try:
  start=time.monotonic()
  while time.monotonic()-start<a.duration:rclpy.spin_once(node,timeout_sec=.04)
  client=node.create_client(SetParameters,'/apf_planning_shadow/set_parameters')
  if not client.wait_for_service(timeout_sec=1.):raise RuntimeError('SHADOW_PLANNING_SERVICE_MISSING')
  for enabled in [True,False,True]:
   future=client.call_async(SetParameters.Request(parameters=[Parameter('enable_drive',value=enabled).to_parameter_msg()]));rclpy.spin_until_future_complete(node,future,timeout_sec=1.)
   if future.result() is None or not all(r.successful for r in future.result().results):raise RuntimeError('SHADOW_PARAMETER_CHANGE_FAILED')
   wait=time.monotonic()
   while time.monotonic()-wait<.5:rclpy.spin_once(node,timeout_sec=.03)
  during=graph()
 finally:
  if proc.poll() is None:
   proc.send_signal(signal.SIGINT)
   try:proc.wait(timeout=8)
   except subprocess.TimeoutExpired:proc.terminate();proc.wait(timeout=3)
  log.close()
 start=time.monotonic()
 while time.monotonic()-start<1:rclpy.spin_once(node,timeout_sec=.05)
 after=graph();status={key:next((r['data'] for r in reversed(rows) if r['topic']==key),None) for key in ['apf_status','apf_provider_status']}
 summary=dict(provenance='REAL_KCITY_SHADOW_INTEGRATION',actual_motion_test=False,before=before,during=during,after=after,all_original_publishers_unchanged=before==during==after,status=status,speed_messages=len(speeds),all_zero_speed=bool(speeds) and all(s==0 for s in speeds),final_path_messages=len(paths),all_final_paths_empty=bool(paths) and all(n==0 for n in paths),reference_messages=len(raw),reference_nonempty=sum(n>0 for n in raw),stop_latched_after_shadow_enable=bool(status['apf_status'] and status['apf_status'].get('state')=='STOP' and status['apf_status'].get('stop_latched')),explicitly_toggled_only_shadow_planning=True,launch_returncode=proc.returncode,traceback='Traceback' in (out/'launch.log').read_text())
 (out/'statuses.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in rows));(out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2));node.destroy_node();rclpy.try_shutdown()
 if not summary['all_original_publishers_unchanged'] or not summary['all_zero_speed'] or not summary['all_final_paths_empty'] or not all(status.values()) or summary['traceback'] or not summary['stop_latched_after_shadow_enable']:raise SystemExit('INTEGRATION_CHECK_FAILED')
if __name__=='__main__':main()
