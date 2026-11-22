"""Shared ownership checks for existing, non-actuating safety input nodes."""
import fcntl
from pathlib import Path

_held_locks=[]


def acquire_safety_lock(path='/tmp/edgenode_safety_shadow.lock'):
    handle=open(path,'a')
    try:fcntl.flock(handle,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except OSError:
        handle.close();raise RuntimeError('Safety input launch already owned by another process')
    _held_locks.append(handle)
    return handle


def attachment_plan(publishers,names,occupancy_topic='/perception/lane_occupancy'):
    """Reuse only an existing single expected owner; never start a duplicate."""
    for topic,owner in [('/planning/target_speed','planning_node'),('/ctrl_cmd','control_node'),
                        ('/planning/global_path','planning_node'),('/planning/local_path','planning_node')]:
        if publishers.get(topic)!=[owner]:raise RuntimeError('Retained command chain owner invalid: '+topic)
    result={}
    for topic,owner in [(occupancy_topic,'lane_occupancy_node'),
                        ('/planning/avoidance_shadow','avoidance_input_diagnostics'),
                        ('/planning/safety_input_status','safety_input_monitor')]:
        existing=publishers.get(topic,[])
        if not existing:
            if owner in names:raise RuntimeError(owner+' already running without required publisher')
            result[owner]=True
        elif existing==[owner] and owner in names:result[owner]=False
        else:raise RuntimeError('Safety input publisher duplicated or unexpected: '+topic)
    return result


def probe_attachment(occupancy_topic):
    """Graph + read-only parameter audit using a scoped Humble executor."""
    import time
    import rclpy
    from rclpy.context import Context
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python
    ctx=Context();probe=None;executor=None
    try:
        rclpy.init(args=[],context=ctx);probe=Node('safety_shadow_attachment_preflight',context=ctx)
        executor=SingleThreadedExecutor(context=ctx);executor.add_node(probe)
        end=time.monotonic()+2.
        while time.monotonic()<end:executor.spin_once(timeout_sec=.05)
        topics=['/planning/target_speed','/ctrl_cmd','/planning/global_path','/planning/local_path',
                occupancy_topic,'/planning/avoidance_shadow','/planning/safety_input_status']
        publishers={t:[e.node_name for e in probe.get_publishers_info_by_topic(t)] for t in topics}
        names={name for name,ns in probe.get_node_names_and_namespaces() if ns=='/'}
        plan=attachment_plan(publishers,names,occupancy_topic)
        client=probe.create_client(GetParameters,'/planning_node/get_parameters')
        if not client.wait_for_service(timeout_sec=2.):raise RuntimeError('Planning parameter service missing')
        keys=['enable_drive','control_integration_enabled','overtake_execution_enabled']
        future=client.call_async(GetParameters.Request(names=keys))
        executor.spin_until_future_complete(future,timeout_sec=3.)
        if not future.done() or future.exception():raise RuntimeError('Planning parameter audit failed')
        params=dict(zip(keys,[parameter_value_to_python(v) for v in future.result().values]))
        if params!={'enable_drive':False,'control_integration_enabled':True,'overtake_execution_enabled':False}:
            raise RuntimeError('Attach requires drive=false, gate=true, overtake=false: '+str(params))
        if any(plan.values()):acquire_safety_lock()
        return plan
    finally:
        if executor is not None:executor.shutdown()
        if probe is not None:probe.destroy_node()
        ctx.try_shutdown()
