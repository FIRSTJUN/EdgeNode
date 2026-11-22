"""Verify the live coordinate stream against configured Dijkstra waypoints and replay earlier scans."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
from statistics import median

from edgenode_planning.current_path_occupancy import inspect_current_path
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.lane_geometry import LaneGeometry
from edgenode_planning.map_matcher import angle_difference_deg
from edgenode_planning.route_reconstruction import RouteReconstructor


def read_ros_echo(path):
    return [json.loads(line[7:-1]) for line in path.read_text().splitlines() if line.startswith("data: '")]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live', type=Path, required=True)
    parser.add_argument('--previous', type=Path, required=True)
    parser.add_argument('--map', type=Path, required=True)
    parser.add_argument('--waypoint', action='append', required=True)
    args = parser.parse_args()
    live = read_ros_echo(args.live)
    aligned = [row for row in live if row.get('spatial_context_aligned')]
    representative = next(row for row in aligned if row['route_reconstruction']['status'] == 'EXACT_UNIQUE')
    points = representative['global_points_xyz']
    planner = DijkstraPlanner(args.map)
    reconstructor = RouteReconstructor(planner)
    route = reconstructor.recover(points)
    planned = planner.plan_route(route['link_ids'][0], args.waypoint)
    geometry = LaneGeometry(planner.links_by_id, set(planner._link_costs))
    current = representative['diagnostic_map_match']['link_id']
    ego = representative['ego_map']
    source = geometry.project(current, ego[:2])
    length = float(geometry.curves[current][1][-1])
    theta = math.radians(source['heading'])
    source_nodes = set((planner.links_by_id[current]['from_node_idx'], planner.links_by_id[current]['to_node_idx']))
    neighbors = []
    for key in representative['mgeo_geometric_search']['geometric_candidate_ids']:
        link = planner.links_by_id[key]
        target = geometry.project(key, source['point'])
        dx = target['point'][0]-source['point'][0]
        dy = target['point'][1]-source['point'][1]
        neighbors.append(dict(link_id=key, from_node=link['from_node_idx'], to_node=link['to_node_idx'],
            shared_nodes=sorted(source_nodes & {link['from_node_idx'], link['to_node_idx']}),
            projection_distance_m=target['distance'],
            signed_lateral_m=-math.sin(theta)*dx+math.cos(theta)*dy,
            longitudinal_m=math.cos(theta)*dx+math.sin(theta)*dy,
            height_difference_m=target['point'][2]-source['point'][2],
            heading_difference_deg=angle_difference_deg(source['heading'], target['heading']),
            target_station_m=target['station'], accepted=False,
            entry_range='UNKNOWN', return_range='UNKNOWN'))
    previous = []
    for row in read_ros_echo(args.previous):
        if not row.get('spatial_context_aligned'):
            continue
        spatial = dict(row['spatial_occupancy'], occupied_voxels=row['spatial_occupied_voxels'])
        check = inspect_current_path(spatial, row['local_points_xyz'], row['ego_map'], spatial['stamp_s'])
        previous.append(dict(stamp_s=spatial['stamp_s'], centerline_status=check['centerline_status'],
            collision_status=check['collision_status'], phase_comparison='UNKNOWN_NO_GENERATED_PATH',
            route_binding='HISTORICAL_FULL_GLOBAL_XYZ_NOT_RECORDED', elapsed_ms=check['elapsed_ms']))
    out = args.live.parent
    (out/'historical_replay.json').write_text(json.dumps(previous, indent=2)+'\n')
    (out/'operating_route.json').write_text(json.dumps(dict(points=points, link_ids=route['link_ids'],
        node_ids=route['node_ids'], stamp_s=representative['inputs']['global']['stamp_s'],
        map_hash=representative['spatial_occupancy']['map_hash']), indent=2)+'\n')
    elapsed = [p['route_reconstruction']['elapsed_ms'] for p in aligned if 'route_reconstruction' in p]
    checks = [p['current_path_occupancy']['elapsed_ms'] for p in aligned]
    summary = dict(route=route, configured_waypoints=args.waypoint,
        configured_dijkstra_xyz_exact=bool(planned and planned['points'] == points),
        configured_dijkstra_links_exact=bool(planned and planned['link_ids'] == route['link_ids']),
        xyz_sha256=hashlib.sha256(json.dumps(points, separators=(',', ':')).encode()).hexdigest(),
        live_outputs=len(live), aligned_outputs=len(aligned),
        exact_unique_route_outputs=sum(p.get('route_reconstruction',{}).get('status') == 'EXACT_UNIQUE' for p in live),
        live_centerline=dict(Counter(p['current_path_occupancy']['centerline_status'] for p in aligned)),
        historical_centerline=dict(Counter(p['centerline_status'] for p in previous)),
        route_progress=representative['route_progress'], raw_match=representative['diagnostic_map_match'],
        operational_lane_reason=representative['operating_lane_reason'], current_link_length_m=length,
        distance_to_end_m=length-source['station'],
        supported_window_m=max(0., min(length-2., source['station']+geometry.HALF_WINDOW)
                              -max(2., source['station']-geometry.HALF_WINDOW)),
        required_overlap_m=geometry.MIN_OVERLAP,
        candidate_links=neighbors, accepted_adjacent_lanes=len(representative['mgeo_geometric_search']['neighbors']),
        generated_paths=sum(p.get('path_generation_status') == 'PATH_GENERATED' for p in live),
        phase_occupancy={name: 'UNKNOWN_NO_GENERATED_PATH' for name in ('ENTRY','PASS','RETURN')},
        collision_states=dict(Counter(p['collision_status'] for p in live)),
        reconstruction_first_ms=route['elapsed_ms'], reconstruction_live_median_ms=median(elapsed),
        current_path_overlap_median_ms=median(checks), current_path_overlap_max_ms=max(checks),
        execution_status='EXECUTION_NOT_AUTHORIZED')
    (out/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')


if __name__ == '__main__':
    main()
