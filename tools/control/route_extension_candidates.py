#!/usr/bin/env python3
"""Read-only route inspection and isolated RViz preview; never sets parameters."""
import argparse
import json
import math
from pathlib import Path
import time


def length(points):
    return math.fsum(math.dist(a[:2],b[:2]) for a,b in zip(points,points[1:]))


def audit(planner,route):
    links=[planner.links_by_id[k] for k in route['link_ids']]
    for a,b in zip(links,links[1:]):
        if a['to_node_idx'] != b['from_node_idx']:
            raise ValueError('disconnected directed nodes')
        if math.dist(a['points'][-1],b['points'][0]) > 1e-6:
            raise ValueError('geometric gap; refusing to join')
    headings=[]
    for link in links:
        pts=link['points']
        headings.append((math.atan2(pts[1][1]-pts[0][1],pts[1][0]-pts[0][0]),
                         math.atan2(pts[-1][1]-pts[-2][1],pts[-1][0]-pts[-2][0])))
    # Road bends may lie inside a link. Accumulate heading change until 25 deg,
    # grouping adjacent same-sign bends; counts are geometric, not traffic rules.
    bends=[]; sign=0; accumulated=0.;quiet_m=0.
    for a,b,c in zip(route['points'],route['points'][1:],route['points'][2:]):
        h1=math.atan2(b[1]-a[1],b[0]-a[0]);h2=math.atan2(c[1]-b[1],c[0]-b[0])
        delta=math.degrees(math.atan2(math.sin(h2-h1),math.cos(h2-h1)))
        if abs(delta)<.2:
            quiet_m+=math.dist(a[:2],b[:2])
            if quiet_m>=5.:
                if abs(accumulated)>=25: bends.append(accumulated)
                accumulated=0.;sign=0
            continue
        quiet_m=0.
        current=1 if delta>0 else -1
        if current!=sign:
            if abs(accumulated)>=25: bends.append(accumulated)
            accumulated=0.;sign=current
        accumulated+=delta
    if abs(accumulated)>=25: bends.append(accumulated)
    straights=[];run=0.;anchor=None
    for a,b in zip(route['points'],route['points'][1:]):
        h=math.atan2(b[1]-a[1],b[0]-a[0]);d=math.dist(a[:2],b[:2])
        if anchor is None: anchor=h
        if abs(math.degrees(math.atan2(math.sin(h-anchor),math.cos(h-anchor))))>5:
            straights.append(run);run=0.;anchor=h
        run+=d
    straights.append(run)
    return dict(length_m=length(route['points']),cost_m=route['total_cost_m'],
        link_count=len(links),left_bends=sum(v>0 for v in bends),right_bends=sum(v<0 for v in bends),
        longest_near_straight_m=max(straights,default=0),bends_deg=bends,
        end_node_error_m=math.dist(route['points'][-1],planner.nodes_by_id[route['goal_node_id']]['point']))


def snapshot(destination):
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Path as ROSPath,Odometry
    from std_msgs.msg import String
    from rcl_interfaces.srv import GetParameters
    rclpy.init(args=[])
    node=Node('edgenode_route_candidate_observer',start_parameter_services=False)
    latest={};received={}
    def callback(name,msg):latest[name]=msg;received[name]=time.monotonic()
    subscriptions=[node.create_subscription(kind,topic,lambda msg,key=key:callback(key,msg),10)
        for kind,topic,key in [(ROSPath,'/planning/global_path','path'),
                              (Odometry,'/localization/odometry','odom'),
                              (String,'/planning/current_link','current_link')]]
    try:
        client=node.create_client(GetParameters,'/planning_node/get_parameters')
        if not client.wait_for_service(timeout_sec=5):raise RuntimeError('Planning parameter read service unavailable')
        request=GetParameters.Request();request.names=['goal_node_id','route_node_ids','enable_drive']
        future=client.call_async(request);deadline=time.monotonic()+8
        while time.monotonic()<deadline and not (future.done() and all(k in latest for k in ('path','odom','current_link'))):
            rclpy.spin_once(node,timeout_sec=.05)
        if not future.done() or len(latest)<3:raise RuntimeError('Missing current Path/Odometry/link/parameters')
        values=future.result().values
        params=dict(goal_node_id=values[0].string_value,
                    route_node_ids=list(values[1].string_array_value),enable_drive=values[2].bool_value)
        msg=latest['path'];odom=latest['odom'];now=time.monotonic()
        result=dict(parameters=params,frame_id=msg.header.frame_id,
            points=[[p.pose.position.x,p.pose.position.y,p.pose.position.z] for p in msg.poses],
            current_link=latest['current_link'].data,
            vehicle_xyz=[odom.pose.pose.position.x,odom.pose.pose.position.y,odom.pose.pose.position.z],
            receive_ages_s={k:now-v for k,v in received.items()},
            captured_utc=__import__('datetime').datetime.now(__import__('datetime').timezone.utc).isoformat())
        destination.parent.mkdir(parents=True,exist_ok=True)
        with destination.open('x') as f:json.dump(result,f,indent=2)
        print(json.dumps({k:v for k,v in result.items() if k!='points'},indent=2))
    finally:node.destroy_node();rclpy.shutdown()


def analyze(snapshot_file,map_dir,output):
    from edgenode_planning.dijkstra_planner import DijkstraPlanner
    planner=DijkstraPlanner(map_dir);saved=json.loads(snapshot_file.read_text())
    points=saved['points'];goal=saved['parameters']['goal_node_id']
    if not points or goal not in planner.nodes_by_id:raise ValueError('Missing route/known goal')
    matches=[]
    for link_id,link in planner.links_by_id.items():
        if math.dist(link['points'][0],points[0])>1e-5:continue
        route=planner.plan(link_id,goal)
        if route and len(route['points'])==len(points) and all(math.dist(a,b)<1e-5 for a,b in zip(route['points'],points)):
            matches.append(route)
    if len(matches)!=1:raise ValueError('Cannot uniquely reconstruct cached start link: '+str(len(matches)))
    old=matches[0];old_audit=audit(planner,old);start=old['start_link_id']
    reachable=[];rejected=0
    current_link=saved['current_link']
    if planner.links_by_id[current_link]['from_node_idx'] != goal:
        raise ValueError('Current matched link does not depart the old goal; explicit route review required')
    for node_id in sorted(planner.nodes_by_id):
        if node_id==goal:continue
        continuation=planner.plan(current_link,node_id)
        if continuation is None:continue
        candidate=planner.plan_route(start,[goal,node_id])
        if candidate is None:continue
        # The old route must remain an exact prefix and continuation must follow
        # the current directed link; no shortcut, synthetic bridge or repeated link.
        if (candidate['link_ids'] != old['link_ids']+continuation['link_ids']
                or len(set(candidate['link_ids']))!=len(candidate['link_ids'])):
            rejected+=1;continue
        try:
            metrics=audit(planner,candidate)
            extension=audit(planner,continuation)
        except ValueError:rejected+=1;continue
        direct=planner.plan(start,node_id)
        metrics.update(goal_node_id=node_id,points=candidate['points'],link_ids=candidate['link_ids'],
                       preserves_old_prefix=True,extension_length_m=extension['length_m'],
                       extension_left_bends=extension['left_bends'],extension_right_bends=extension['right_bends'],
                       extension_longest_near_straight_m=extension['longest_near_straight_m'],
                       direct_goal_only_length_m=length(direct['points']) if direct else None,
                       original_start_waypoints=[goal,node_id],
                       current_start_goal_node_id=node_id)
        reachable.append(metrics)
    pool=[r for r in reachable if r['extension_length_m']>100]
    chosen=[]
    for target in (300,600,1000):
        eligible=[r for r in pool if r not in chosen and r['extension_left_bends'] and r['extension_right_bends']]
        if not eligible:eligible=[r for r in pool if r not in chosen]
        if eligible:
            chosen.append(min(eligible,key=lambda r:(
                abs(r['extension_length_m']-target)+max(0,60-r['extension_longest_near_straight_m']),r['goal_node_id'])))
    if not chosen:raise ValueError('No safe connected longer route candidate')
    summary=dict(snapshot=saved,start_link_id=start,current_goal=goal,current=old_audit,
                 current_start_xyz=points[0],current_end_xyz=points[-1],
                 goal_xyz=planner.nodes_by_id[goal]['point'],
                 reachable_goals=len(reachable),rejected_gaps_repeats_or_shortcuts=rejected,
                 vehicle_distance_to_current_goal_m=math.dist(saved['vehicle_xyz'][:2],points[-1][:2]),
                 current_goal_outgoing_links=[e['link_id'] for e in planner.graph.get(goal,[])],
                 candidates=chosen,
                 notes=['Lengths are XY geometry, not declared Dijkstra costs.',
                        'Turn counts group signed geometric bends of at least 25 deg; not junction classifications.',
                        'Route connectivity is verified, but traffic signals/vehicle dynamics are not validated.'])
    output.mkdir(parents=True,exist_ok=False)
    with (output/'candidates.json').open('x') as f:json.dump(summary,f,indent=2)
    print(json.dumps({k:v for k,v in summary.items() if k not in ('snapshot','candidates')},indent=2))
    for i,r in enumerate(chosen,1):print('CANDIDATE',i,json.dumps({k:v for k,v in r.items() if k not in ('points','link_ids')},ensure_ascii=False))


def preview(source):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from visualization_msgs.msg import Marker,MarkerArray
    from geometry_msgs.msg import Point
    rclpy.init(args=[]);node=Node('edgenode_route_candidates_preview',start_parameter_services=False)
    data=json.loads(source.read_text());frame=data['snapshot']['frame_id']
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
    pub=node.create_publisher(MarkerArray,'/diagnostics/route_candidates',qos)
    markers=MarkerArray()
    for i,route in enumerate(data['candidates']):
        marker=Marker();marker.header.frame_id=frame;marker.ns='candidate_'+str(i+1)
        marker.id=i;marker.type=Marker.LINE_STRIP;marker.action=Marker.ADD;marker.pose.orientation.w=1.
        marker.scale.x=.3;marker.color.r,marker.color.g,marker.color.b=[(0.,1.,1.),(1.,0.,1.),(1.,.6,0.)][i]
        marker.color.a=.85
        marker.points=[Point(x=float(p[0]),y=float(p[1]),z=float(p[2])+.1*i) for p in route['points']]
        markers.markers.append(marker)
        text=Marker();text.header.frame_id=frame;text.ns='goals';text.id=i;text.type=Marker.TEXT_VIEW_FACING
        text.action=Marker.ADD;text.pose.orientation.w=1.
        end=marker.points[-1];text.pose.position=Point(x=end.x,y=end.y,z=end.z+2.)
        text.scale.z=2.;text.color=marker.color
        text.text=f"{i+1}: {route['goal_node_id']} ({route['length_m']:.1f}m)"
        markers.markers.append(text)
    print('Preview only: /diagnostics/route_candidates; no Planning/Control parameter writes.',flush=True)
    try:
        while rclpy.ok():
            for marker in markers.markers:marker.header.stamp=node.get_clock().now().to_msg()
            pub.publish(markers);rclpy.spin_once(node,timeout_sec=1.)
    finally:node.destroy_node();rclpy.shutdown()


def main():
    parser=argparse.ArgumentParser(description=__doc__);sub=parser.add_subparsers(dest='mode',required=True)
    p=sub.add_parser('snapshot');p.add_argument('destination',type=Path)
    p=sub.add_parser('analyze');p.add_argument('snapshot',type=Path);p.add_argument('--mgeo-dir',required=True)
    p.add_argument('--output',required=True,type=Path)
    p=sub.add_parser('preview');p.add_argument('source',type=Path)
    a=parser.parse_args()
    if a.mode=='snapshot':snapshot(a.destination)
    elif a.mode=='analyze':analyze(a.snapshot,a.mgeo_dir,a.output)
    else:preview(a.source)


if __name__=='__main__':main()
