#!/usr/bin/env python3
"""Finite disabled live launch check. Does not claim or enable MORAI control."""
import argparse,json,os,signal,subprocess,time
from pathlib import Path
import rclpy
from std_msgs.msg import String
from morai_ros2_msgs.msg import CtrlCmd
from std_srvs.srv import Trigger,SetBool


def main():
 p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--duration',type=float,default=12.);a=p.parse_args()
 if not 5<=a.duration<=30:p.error('duration must be 5..30s')
 out=Path(a.output);out.mkdir(parents=True,exist_ok=False);rclpy.init();node=rclpy.create_node('apf_drive_test_readonly_check');rows=[];cmds=[];actual=[]
 for topic in ['/apf_drive_test/status','/apf_drive_test/gate_status']:
  node.create_subscription(String,topic,lambda m,t=topic:rows.append(dict(topic=t,data=json.loads(m.data))),10)
 node.create_subscription(CtrlCmd,'/apf_drive_test/command_preview',lambda m:cmds.append(dict(accel=m.accel,brake=m.brake,front_steer=m.front_steer)),10)
 node.create_subscription(CtrlCmd,'/ctrl_cmd',lambda m:actual.append(dict(accel=m.accel,brake=m.brake,front_steer=m.front_steer)),10)
 def endpoints():return [dict(node_name=e.node_name,namespace=e.node_namespace,gid=list(e.endpoint_gid)) for e in node.get_publishers_info_by_topic('/ctrl_cmd')]
 begin=time.monotonic()
 while time.monotonic()-begin<2:rclpy.spin_once(node,timeout_sec=.05)
 baseline=endpoints();log=(out/'launch.log').open('w')
 command=['ros2','launch','edgenode_perception','apf_drive_test.launch.py','enabled:=true','map_dir:=/workspace/local_data/kcity_mgeo','record_dir:='+str(out/'record'),'actuation_enabled:=false','simulator:=DISABLED']
 proc=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);max_publishers=len(baseline);responses={}
 try:
  start=time.monotonic()
  while time.monotonic()-start<a.duration:
   rclpy.spin_once(node,timeout_sec=.03);max_publishers=max(max_publishers,node.count_publishers('/ctrl_cmd'))
  for key,kind,topic,request in [('claim',Trigger,'/apf_drive_test/claim_control',Trigger.Request()),('enable',SetBool,'/apf_drive_test/enable',SetBool.Request(data=True))]:
   client=node.create_client(kind,topic)
   if client.wait_for_service(timeout_sec=1.):
    future=client.call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=2.);res=future.result();responses[key]=dict(success=res.success,message=res.message) if res else dict(error='TIMEOUT')
   else:responses[key]=dict(error='SERVICE_MISSING')
  during=endpoints()
 finally:
  if proc.poll() is None:
   proc.send_signal(signal.SIGINT)
   try:proc.wait(timeout=8)
   except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=3)
  log.close()
 end=time.monotonic()
 while time.monotonic()-end<1:rclpy.spin_once(node,timeout_sec=.05)
 after=endpoints();summary=dict(mode='LIVE_DISABLED_TEST_NO_ACTUATION',baseline_publishers=baseline,during_publishers=during,after_publishers=after,maximum_ctrl_cmd_publishers=max_publishers,responses=responses,private_preview_commands=len(cmds),private_preview_all_stop=bool(cmds) and all(c['accel']==0 and c['brake']>=.65 and c['front_steer']==0 for c in cmds),observed_existing_commands=actual[-5:],latest_status={topic:next((r['data'] for r in reversed(rows) if r['topic']==topic),None) for topic in ['/apf_drive_test/status','/apf_drive_test/gate_status']},launch_returncode=proc.returncode)
 (out/'statuses.jsonl').write_text(''.join(json.dumps(r,allow_nan=False)+'\n' for r in rows));(out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2));node.destroy_node();rclpy.try_shutdown()
 if not rows or not cmds or any(r.get('success') or r.get('error') for r in responses.values()) or summary['latest_status']['/apf_drive_test/status'] is None:raise SystemExit('DISABLED_CHECK_FAILED')
 if {tuple(e['gid']) for e in baseline}!={tuple(e['gid']) for e in during}:raise SystemExit('COMMAND_PUBLISHER_CHANGED')
if __name__=='__main__':main()
