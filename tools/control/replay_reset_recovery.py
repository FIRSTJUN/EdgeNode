#!/usr/bin/env python3
"""Replay saved sensor packets through Planning recovery; no ROS nodes/services.

Both old duplicate rejection and corrected handling use identical saved data and
real MGeo/Dijkstra. Only in-memory test state is changed, never live parameters.
"""
import argparse,csv,json,math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch


def replay(directory,map_dir,legacy_duplicates=False):
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Float32,String
    from rosidl_runtime_py.set_message import set_message_fields
    from edgenode_planning.planning_node import PlanningNode
    from edgenode_planning.auto_progress_recovery import AutoProgressRecovery
    from edgenode_planning.dijkstra_planner import DijkstraPlanner
    from edgenode_planning.map_matcher import MapMatcher
    from edgenode_planning.local_path_planner import LocalPathPlanner
    from edgenode_planning.corner_speed_planner import SpeedSlewLimiter
    events=[json.loads(line) for line in (directory/'messages.jsonl').open()]
    geometries={v['path_id']:v['points'] for line in (directory/'paths.jsonl').open() for v in [json.loads(line)]}
    metadata=json.loads((directory/'metadata.json').read_text());params=metadata['parameters_before']['/planning_node']
    first_path=next(e['message'] for e in events if e['topic']=='/planning/global_path')
    points=geometries[first_path['path_id']]
    planner=DijkstraPlanner(map_dir)
    waypoints=params.get('route_node_ids') or [params['goal_node_id']]
    candidates=[]
    for link_id,link in planner.links_by_id.items():
        if math.dist(points[0],link['points'][0])>1e-5:continue
        route=planner.plan_route(link_id,waypoints)
        if route and len(route['points'])==len(points) and all(math.dist(a,b)<1e-5 for a,b in zip(route['points'],points)):
            candidates.append(route)
    if len(candidates)!=1:raise ValueError('Cached route cannot be uniquely reconstructed')
    original=candidates[0]
    rows=list(csv.DictReader((directory/'aligned.csv').open()))
    initial=next(r for r in rows if r.get('local_path_index') and r.get('local_path_progress_m'))
    fake={'mono':1_000_000_000,'ros':0,'t':0.};logs=[]
    logger=SimpleNamespace(**{level:(lambda message,level=level:logs.append(dict(t_s=fake['t'],level=level,message=message)))
                             for level in ('info','warning','debug')})
    guard=AutoProgressRecovery();receive=guard.receive
    if legacy_duplicates:
        def old_receive(channel,msg,now,ros_now):
            if channel in ('gps','imu'):
                stamp=msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
                if stamp<=guard.last_stamps.get(channel,0):
                    guard.samples.pop(channel,None);guard.reset_stability();return
            receive(channel,msg,now,ros_now)
        guard.receive=old_receive
    node=SimpleNamespace(_auto_recovery=guard,_auto_check_ns=0,_auto_block_reason=None,
        _route_result=original,_route_key=(('waypoints',tuple(params['route_node_ids'])) if params.get('route_node_ids') else ('goal',params['goal_node_id'])),
        _progress_index=int(initial['local_path_index']),_progress_arc_m=float(initial['local_path_progress_m']),
        _previous_speed_mode=None,_recovery_pose=None,latest_pose=None,
        _recovery_pose_receive_ns=None,_recovery_pose_stamp_ns=None,_recovery_pose_frame=None,
        local_path_planner=LocalPathPlanner(),map_matcher=MapMatcher(map_dir),dijkstra_planner=planner,
        target_speed_limiter=SpeedSlewLimiter(),_speed_slew_override=False,
        get_parameter=lambda key:SimpleNamespace(value=params[key]),get_logger=lambda:logger,
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=fake['ros'])))
    before=(node._progress_index,node._progress_arc_m)
    types={'/localization/gps_odometry':('gps',Odometry),'/Imu':('imu',Imu),
           '/localization/gps_speed':('speed',Float32),'/localization/status':('status',String)}
    with patch('edgenode_planning.planning_node.time.monotonic_ns',lambda:fake['mono']):
        for event in events:
            fake.update(t=event['t_s'],mono=1_000_000_000+round(event['t_s']*1e9),ros=event['receive_ros_ns'])
            topic=event['topic']
            if topic in types:
                channel,kind=types[topic];msg=kind();set_message_fields(msg,event['message'])
                guard.receive(channel,msg,fake['mono'],fake['ros'])
            elif topic=='/localization/odometry':
                msg=Odometry();set_message_fields(msg,event['message']);PlanningNode.localization_callback(node,msg)
            elif topic=='/planning/current_link':node.map_matcher.previous_link_id=event['message']['data']
            PlanningNode.maybe_auto_recover_progress(node)
    pose=node._recovery_pose
    local=node.local_path_planner.extract(node._route_result['points'],*pose[:2],
        previous_index=node._progress_index,previous_arc_m=node._progress_arc_m)
    return dict(legacy_duplicates=legacy_duplicates,replanned=node._route_result is not original,
        old_start_link=original['start_link_id'],new_start_link=node._route_result['start_link_id'],
        old_progress=before,new_progress=[node._progress_index,node._progress_arc_m],
        local_start_distance_m=math.dist(local['points'][0][:2],pose[:2]) if local else None,
        goal_node_id=node._route_result['goal_node_id'],route_node_ids=waypoints,
        ignored_nonadvancing=guard.ignored_nonadvancing,logs=logs)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path)
    p.add_argument('--mgeo-dir',default='/workspace/local_data/kcity_mgeo');p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();result=dict(before=replay(a.directory,a.mgeo_dir,True),after=replay(a.directory,a.mgeo_dir,False))
    a.output.mkdir(parents=True,exist_ok=False)
    (a.output/'replay.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
    if not result['after']['replanned'] or result['after']['local_start_distance_m']>2:
        raise SystemExit('Replay did not recover safely')


if __name__=='__main__':main()
