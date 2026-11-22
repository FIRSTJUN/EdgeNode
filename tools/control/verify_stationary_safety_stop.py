#!/usr/bin/env python3
"""Stationary, stop-only live audit. Never publishes target/path/actuator commands.

The only writes are enabling Planning's limiting gate and a temporary stricter
Control timeout (restored in finally). Drive and overtake must remain disabled.
The gate deliberately remains enabled after the test; no auto normal restoration.
"""
import argparse
from collections import Counter
import fcntl
import hashlib
import json
import math
from pathlib import Path
import time


def require_stationary(plan, control, rows, owners):
    if plan.get('enable_drive') is not False or plan.get('overtake_execution_enabled') is not False:
        raise ValueError('DRIVE_AND_OVERTAKE_MUST_BE_DISABLED')
    timeout=control.get('command_timeout_sec')
    if type(timeout) not in (int,float) or not math.isfinite(timeout) or timeout<=0:
        raise ValueError('ORIGINAL_TIMEOUT_MUST_BE_POSITIVE')
    if owners.get(plan['target_speed_topic'])!=['planning_node'] or owners.get(control['ctrl_cmd_topic'])!=['control_node']:
        raise ValueError('SINGLE_COMMAND_OWNERS_REQUIRED')
    for kind in ('ego','odom','local','target','cmd','safety'):
        matches=[r for r in rows if r['kind']==kind]
        if not matches:raise ValueError('LIVE_INPUT_MISSING:'+kind)
        if rows[-1]['receipt_mono_s']-matches[-1]['receipt_mono_s']>.5:
            raise ValueError('LIVE_INPUT_STALE:'+kind)
    ego=[r for r in rows if r['kind']=='ego']
    if any(not math.isfinite(r['speed_mps']) or not 0<=r['speed_mps']<=.05 for r in ego):raise ValueError('EGO_NOT_OBSERVED_STOPPED')
    if any(r.get('value')!=0 for r in rows if r['kind']=='target'):
        raise ValueError('TARGET_NOT_ZERO')
    if any(r['accel']!=0 or not math.isfinite(r['brake']) or not 0<r['brake']<=1
           for r in rows if r['kind']=='cmd'):
        raise ValueError('BASELINE_NOT_BRAKE_ONLY')
    if not any(r['points']>=2 and r['frame_id']=='map' for r in rows if r['kind']=='local'):
        raise ValueError('VALID_LOCAL_PATH_REQUIRED')


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rcl_interfaces.srv import GetParameters,SetParameters
    from rclpy.parameter import Parameter,parameter_value_to_python
    from std_msgs.msg import Float32,String
    from nav_msgs.msg import Path as RosPath,Odometry
    from morai_ros2_msgs.msg import CtrlCmd,EgoVehicleStatus

    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    lock=open('/tmp/edgenode_stationary_stop_verifier.lock','w')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    rclpy.init();node=Node('stationary_safety_stop_verifier')
    rows=[];phase='BASELINE';fault_applied=False;original_timeout=None
    report=dict(scope='LIVE_STATIONARY_STOP_ONLY_NO_DRIVE_NO_OVERTAKE',
                execution_status='EXECUTION_NOT_AUTHORIZED',parameter_actions=[])

    def service(kind,name,request):
        client=node.create_client(kind,name)
        try:
            if not client.wait_for_service(timeout_sec=2.):raise RuntimeError('SERVICE_MISSING:'+name)
            future=client.call_async(request)
            rclpy.spin_until_future_complete(node,future,timeout_sec=3.)
            if not future.done() or future.exception():raise RuntimeError('SERVICE_FAILED:'+name)
            return future.result()
        finally:node.destroy_client(client)

    def get(remote,names):
        result=service(GetParameters,remote+'/get_parameters',GetParameters.Request(names=names))
        return dict(zip(names,(parameter_value_to_python(v) for v in result.values)))

    def set_value(remote,name,value):
        allowed={('/planning_node','control_integration_enabled'),('/control_node','command_timeout_sec')}
        if (remote,name) not in allowed:raise ValueError('UNAUTHORIZED_PARAMETER_WRITE')
        request=SetParameters.Request(parameters=[Parameter(name,value=value).to_parameter_msg()])
        result=service(SetParameters,remote+'/set_parameters',request)
        report['parameter_actions'].append(dict(remote=remote,name=name,value=value,
            successful=bool(result.results and result.results[0].successful),
            ros_s=node.get_clock().now().nanoseconds/1e9,mono_s=time.monotonic()))
        if not result.results or not result.results[0].successful:raise RuntimeError('PARAMETER_REJECTED:'+name)

    def observe(kind,msg):
        row=dict(kind=kind,phase=phase,receipt_ros_s=node.get_clock().now().nanoseconds/1e9,
                 receipt_mono_s=time.monotonic())
        if hasattr(msg,'header'):
            row.update(source_stamp_s=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
                       frame_id=msg.header.frame_id)
        if kind=='ego':
            row.update(x=msg.position.x,y=msg.position.y,heading_deg=msg.heading,
                speed_mps=math.sqrt(msg.velocity.x**2+msg.velocity.y**2+msg.velocity.z**2),
                reported_brake=msg.brake,reported_accel=msg.accel)
        elif kind=='odom':row.update(x=msg.pose.pose.position.x,y=msg.pose.pose.position.y,child_frame=msg.child_frame_id)
        elif kind=='cmd':row.update(accel=msg.accel,brake=msg.brake,steer=msg.front_steer)
        elif kind in ('local','global'):
            points=[[p.pose.position.x,p.pose.position.y,p.pose.position.z] for p in msg.poses]
            row.update(points=len(points),sha256=hashlib.sha256(json.dumps(points,separators=(',',':')).encode()).hexdigest())
        elif isinstance(msg,String):
            try:row['value']=json.loads(msg.data)
            except ValueError:row['value']=msg.data
        else:row['value']=msg.data
        rows.append(row)

    def wait(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)

    try:
        plan_names=['control_integration_enabled','enable_drive','overtake_execution_enabled',
            'target_speed_topic','local_path_topic','global_path_topic','localization_topic','use_sim_time']
        control_names=['target_speed_topic','local_path_topic','localization_topic','ego_status_topic',
            'ctrl_cmd_topic','command_timeout_sec','control_rate_hz','use_sim_time']
        plan=get('/planning_node',plan_names);control=get('/control_node',control_names)
        report.update(parameters_before=dict(planning=plan,control=control))
        specs=[('ego',control['ego_status_topic'],EgoVehicleStatus),('odom',control['localization_topic'],Odometry),
            ('local',control['local_path_topic'],RosPath),('global',plan['global_path_topic'],RosPath),
            ('target',plan['target_speed_topic'],Float32),('cmd',control['ctrl_cmd_topic'],CtrlCmd),
            ('safety','/planning/control_safety_status',String),('steering','/control/steering_diagnostics',String),
            ('planning','/planning/state',String),('drive','/planning/drive_status',String),
            ('localization','/localization/status',String),('fsm','/planning/fsm_state',String)]
        for kind,topic,typ in specs:
            node.create_subscription(typ,topic,lambda msg,k=kind:observe(k,msg),qos_profile_sensor_data)
        wait(3.)
        topics=[t for _,t,_ in specs]
        report['graph']={t:dict(types=node.get_topic_names_and_types() and dict(node.get_topic_names_and_types()).get(t),
            publishers=[e.node_name for e in node.get_publishers_info_by_topic(t)],
            subscribers=[e.node_name for e in node.get_subscriptions_info_by_topic(t)]) for t in topics}
        owners={t:v['publishers'] for t,v in report['graph'].items()}
        require_stationary(plan,control,rows,owners)
        if 'control_node' not in report['graph'][plan['target_speed_topic']]['subscribers']:
            raise ValueError('CONTROL_TARGET_SUBSCRIPTION_MISSING')
        if 'MoraiSimNode' not in report['graph'][control['ctrl_cmd_topic']]['subscribers']:
            raise ValueError('MORAI_COMMAND_SUBSCRIPTION_MISSING')
        phase='GATE_ARMING';set_value('/planning_node','control_integration_enabled',True)
        phase='ARMED_STOP_HOLD';wait(5.)
        armed=[r for r in rows if r['phase']==phase and r['kind']=='safety']
        if not any(isinstance(r['value'],dict) and r['value'].get('armed') is True
                   and r['value'].get('state')=='STOP_REQUIRED'
                   and r['value'].get('selected_target_speed_kmh')==0 for r in armed):
            raise ValueError('ACTIVE_GATE_STOP_NOT_CONFIRMED')
        # Recheck fresh stationary / zero-target conditions before fault injection.
        require_stationary(get('/planning_node',plan_names),control,rows,owners)
        original_timeout=control['command_timeout_sec']
        phase='TIMEOUT_FAULT_ARMING';fault_applied=True
        set_value('/control_node','command_timeout_sec',0.)
        phase='STRICT_ZERO_TIMEOUT_FAULT';wait(3.)
        if not any(r['kind']=='cmd' and r['phase']==phase and r['brake']==.8 and r['accel']==0 for r in rows):
            raise ValueError('WATCHDOG_BRAKE_NOT_CONFIRMED')
        phase='TIMEOUT_RESTORE';set_value('/control_node','command_timeout_sec',original_timeout);fault_applied=False
        phase='RESTORED_STOP_HOLD';wait(4.)
        report['parameters_after']=dict(planning=get('/planning_node',plan_names),control=get('/control_node',control_names))
        if report['parameters_after']['planning']['enable_drive'] is not False:
            raise ValueError('DRIVE_STATE_CHANGED')
        if any(r['kind']=='target' and r['value']!=0 for r in rows) or any(r['kind']=='cmd' and r['accel']!=0 for r in rows):
            raise ValueError('NONZERO_MOTION_COMMAND_OBSERVED')
        report['status']='STATIONARY_COMMUNICATION_AND_FORCED_WATCHDOG_VERIFIED'
    except Exception as exc:
        report.update(status='INCOMPLETE',error=type(exc).__name__+':'+str(exc))
    finally:
        if fault_applied and original_timeout is not None:
            try:set_value('/control_node','command_timeout_sec',original_timeout)
            except Exception as exc:report['timeout_restore_error']=str(exc)
        report['gate_left_enabled_intentionally']=any(a['name']=='control_integration_enabled' and a['successful'] for a in report['parameter_actions'])
        report['rows']=rows
        (args.output/'record.json').write_text(json.dumps(report,indent=2,allow_nan=False))
        print(json.dumps({k:v for k,v in report.items() if k not in ('rows','graph')},indent=2))
        node.destroy_node();rclpy.try_shutdown();lock.close()
    return 0 if report['status']=='STATIONARY_COMMUNICATION_AND_FORCED_WATCHDOG_VERIFIED' else 1

if __name__=='__main__':raise SystemExit(main())
