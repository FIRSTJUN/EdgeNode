#!/usr/bin/env python3
"""Replay unchanged real occupancy records, or smoke-test JSON diagnostic wiring."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'ros2_ws/src/edgenode_planning'))
sys.path.insert(0,str(ROOT/'ros2_ws/src/edgenode_perception'))


def replay(args):
    from edgenode_planning.dijkstra_planner import DijkstraPlanner
    from edgenode_planning.lane_geometry import LaneGeometry
    from edgenode_planning.lane_policy import map_fingerprint
    from edgenode_planning.adjacent_occupancy import AdjacentOccupancyAnalyzer
    from edgenode_perception.lane_maneuver_shadow import connect
    from edgenode_perception.lidar_visibility import in_sensor_view
    from edgenode_perception.apf_shadow import inside_polygon
    planner=DijkstraPlanner(args.map_dir);valid={x['link_id'] for edges in planner.graph.values() for x in edges}
    identity=map_fingerprint(args.map_dir);g=LaneGeometry(planner.links_by_id,valid)
    core=AdjacentOccupancyAnalyzer(g,identity['digest'],identity['files']['link_set.json'],{}, {},
        connector=connect,sensor_view=in_sensor_view,inside_polygon=inside_polygon,
        qualification_errors=['REAL_WIDTH_VEHICLE_LIDAR_QUALIFICATION_UNAVAILABLE'])
    records=json.loads(args.record.read_text());rows=[];states=Counter();source_ids=Counter();timing=[]
    for index,packet in enumerate(records):
        # The record contains no /planning/lane_structure snapshot. Do not
        # manufacture one, relocate tracks to link 404, or invent a route.
        current=packet.get('lanes',{}).get('current',{}).get('lane_id')
        if current:source_ids[current]+=1
        now=packet.get('generated_stamp_s',packet.get('stamp_s',0.))
        if not isinstance(now,(int,float)) or not math.isfinite(now):now=0.
        start=time.perf_counter_ns()
        result=core.evaluate(dict(current_link_id=current),packet,now,
            lane_receive_age=None,occupancy_receive_age=0.,source_exclusive=False)
        timing.append((time.perf_counter_ns()-start)/1e6)
        for r in result['candidates']:r['reason'].append('RECORDED_LANE_STRUCTURE_UNAVAILABLE')
        states.update(r['occupied_status'] for r in result['candidates'])
        rows.append(dict(record_index=index,source_stamp_s=packet.get('stamp_s'),result=result))
    report=dict(validation_kind='UNCHANGED_RECORDED_MORAI_OCCUPANCY; NO_SYNTHETIC_CANDIDATE_OR_EGO_POSE',
        source_file=str(args.record),source_sha256=hashlib.sha256(args.record.read_bytes()).hexdigest(),
        packet_count=len(records),source_current_links=dict(source_ids),occupied_states=dict(states),
        upstream_verified_packets=sum(p.get('verified') is True for p in records),
        exact_stamp_tf_packets=sum(p.get('tf_status')=='EXACT_STAMP' for p in records),
        packet_with_tracks=sum(bool(p.get('tracks')) for p in records),
        packet_with_ground_support=sum(bool(p.get('observed_ground_cells_base')) for p in records),
        packet_with_qualified_cells=sum(bool(p.get('simple_observed_cells_base')) for p in records),
        no_verified_width_or_current_candidate_snapshot=True,
        limitations=['No recorded lane_structure for target 403/404/405','Observed ground returns are not qualified free space','Upstream measurements/velocity/visibility unverified'],
        replay_gated_ms=dict(median=sorted(timing)[len(timing)//2],maximum=max(timing)),rows=rows)
    args.output.mkdir(parents=True,exist_ok=True);(args.output/'real_replay.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='rows'},indent=2))


def smoke(args):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    from edgenode_perception.adjacent_lane_occupancy_node import AdjacentLaneOccupancyNode
    output='/shadow/adjacent_occupancy_smoke'
    rclpy.init(args=['--ros-args','-p','output_topic:='+output,'-p','lane_structure_topic:=/shadow/adjacent_missing_lane',
                    '-p','occupancy_topic:=/shadow/adjacent_missing_occupancy','-p','map_dir:='+str(args.map_dir)])
    node=AdjacentLaneOccupancyNode();observer=rclpy.create_node('adjacent_occupancy_smoke_observer');packets=[]
    observer.create_subscription(String,output,lambda m:packets.append(json.loads(m.data)),5)
    executor=SingleThreadedExecutor();executor.add_node(node);executor.add_node(observer)
    start=time.monotonic()
    try:
        while time.monotonic()-start<2.:executor.spin_once(timeout_sec=.02)
        publishers=node.get_publisher_names_and_types_by_node(node.get_name(),'/')
        diagnostic=[name for name,_ in publishers if name not in ('/rosout','/parameter_events')]
        if diagnostic!=[output] or not packets or any(r['occupied_status']!='UNKNOWN' or r['review_action']!='STOP' for p in packets for r in p['candidates']):
            raise RuntimeError('SMOKE_ISOLATION_OR_UNKNOWN_STATE_FAILED')
        report=dict(status='PASS',mode='BOUNDED_READ_ONLY_INPUT_DIAGNOSTIC_SMOKE',packets=len(packets),
            diagnostic_publishers=diagnostic,raw_cloud_subscriptions=0,control_publishers=0,
            states=dict(Counter(r['occupied_status'] for p in packets for r in p['candidates'])))
        args.output.mkdir(parents=True,exist_ok=True);(args.output/'node_smoke.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2))
    finally:
        executor.shutdown();node.destroy_node();observer.destroy_node();rclpy.shutdown()


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--map-dir',type=Path,default=ROOT/'local_data/kcity_mgeo')
    p.add_argument('--record',type=Path,default=ROOT/'local_data/apf_input_audit/occupancy_live_fixed.json')
    p.add_argument('--output',type=Path,required=True);p.add_argument('--smoke',action='store_true');args=p.parse_args()
    smoke(args) if args.smoke else replay(args)


if __name__=='__main__':main()
