#!/usr/bin/env python3
"""Read-only K-City tracking experiment; no rclpy or vehicle command publisher.

Run after sourcing the ROS workspace for Python package discovery. This model
assumes pose at rear axle, no tire slip/delay, and a specified wire polarity.
It cannot identify MORAI's actual steering polarity or validate vehicle dynamics.
"""
import argparse
import json
import math

from edgenode_control.pure_pursuit import PurePursuit
from edgenode_control.steering_command import to_morai_front_steer
from edgenode_planning.dijkstra_planner import DijkstraPlanner
from edgenode_planning.local_path_planner import LocalPathPlanner


def simulate(points, offset_m, heading_offset_deg, steering_sign, wire_left_sign,
             speed_kmh=5.0, seconds=700.0, dt=1.0 / 30):
    pursuit, local_planner = PurePursuit(), LocalPathPlanner()
    a, b = next((a, b) for a, b in zip(points, points[1:])
                if math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-6)
    path_yaw = math.atan2(b[1] - a[1], b[0] - a[0])
    x = a[0] - math.sin(path_yaw) * offset_m
    y = a[1] + math.cos(path_yaw) * offset_m
    yaw = path_yaw + math.radians(heading_offset_deg)
    index = arc = None
    max_error, left, right = 0.0, 0, 0
    cumulative = sum(math.hypot(b[0] - a[0], b[1] - a[1])
                     for a, b in zip(points, points[1:]))
    reason, step = 'duration_limit', 0
    for step in range(int(seconds / dt)):
        local = local_planner.extract(points, x, y, previous_index=index, previous_arc_m=arc)
        if local is None:
            reason = 'local_path_invalid'
            break
        index, arc = local['nearest_index'], local['progress_arc_m']
        if cumulative - arc < 0.25:
            reason = 'near_route_end'
            break
        result = pursuit.compute(local['points'], x, y, yaw)
        if result is None:
            reason = 'target_not_forward_or_invalid'
            break
        error = result['nearest_distance_m']
        max_error = max(max_error, error)
        i = result['nearest_segment_index']
        a, b = local['points'][i:i + 2]
        tangent = math.atan2(b[1] - a[1], b[0] - a[0])
        difference = tangent - yaw
        heading_error = abs(math.degrees(math.atan2(math.sin(difference), math.cos(difference))))
        if error > 2.0 or heading_error > 80.0:
            reason = 'tracking_safety_stop'
            break
        left += int(result['curvature'] > 0.005)
        right += int(result['curvature'] < -0.005)
        command = to_morai_front_steer(result['steering_normalized'], steering_sign, 0.70)
        wheel_angle = wire_left_sign * command * pursuit.max_wheel_angle_rad
        velocity = speed_kmh / 3.6
        yaw += velocity / pursuit.wheelbase_m * math.tan(wheel_angle) * dt
        x += velocity * math.cos(yaw) * dt
        y += velocity * math.sin(yaw) * dt
    return {'reason': reason, 'seconds': round(step * dt, 3),
            'progress_m': arc, 'route_length_m': cumulative,
            'max_error_m': max_error, 'last_error_m': local['nearest_distance_m'],
            'left_turn_steps': left, 'right_turn_steps': right,
            'steering_sign': steering_sign, 'assumed_wire_left_sign': wire_left_sign,
            'initial_offset_m': offset_m, 'initial_heading_offset_deg': heading_offset_deg}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mgeo-dir', default='/workspace/local_data/kcity_mgeo')
    parser.add_argument('--start-link', default='A219BS010404')
    parser.add_argument('--goal-node', default='A119BS010245')
    parser.add_argument('--seconds', type=float, default=700.0)
    args = parser.parse_args()
    planner = DijkstraPlanner(args.mgeo_dir)
    route = planner.plan(args.start_link, args.goal_node)
    if route is None:
        raise SystemExit('No directed route; no simulation performed')
    endpoint_errors = []
    gaps = []
    for i, link_id in enumerate(route['link_ids']):
        link = planner.links_by_id[link_id]
        for key, point in [('from_node_idx', link['points'][0]),
                           ('to_node_idx', link['points'][-1])]:
            node = planner.nodes_by_id[link[key]]['point']
            endpoint_errors.append(math.dist(point[:2], node[:2]))
        if i:
            previous = planner.links_by_id[route['link_ids'][i - 1]]['points'][-1]
            gaps.append(math.dist(previous[:2], link['points'][0][:2]))
    cases = [('aligned_assuming_right_positive_wire', 0.955, 0.0, -1.0, -1.0),
             ('wrong_wire_polarity', 0.955, 0.0, -1.0, 1.0),
             ('yaw_reversed_180_deg', 0.955, 180.0, -1.0, -1.0),
             ('already_off_route', 4.127, 0.0, -1.0, -1.0)]
    results = {name: simulate(route['points'], offset, yaw, sign, wire,
                              seconds=args.seconds)
               for name, offset, yaw, sign, wire in cases}
    print(json.dumps({'start_link': args.start_link, 'goal_node': args.goal_node,
                      'link_count': len(route['link_ids']), 'point_count': len(route['points']),
                      'max_endpoint_node_error_m': max(endpoint_errors),
                      'max_interlink_gap_m': max(gaps, default=0),
                      'cases': results}, indent=2))


if __name__ == '__main__':
    main()
