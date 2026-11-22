"""Plot the aligned MORAI scene and exercise the existing generator with a labeled obstacle."""
import argparse
from collections import Counter
import json
from pathlib import Path
from statistics import median
from time import perf_counter

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from evaluate_offline_avoidance import context, design
from edgenode_perception.apf_path_diagnostics import ContinuousReference
from edgenode_planning.continuous_adjacent import explore
from edgenode_planning.lane_geometry import LaneGeometry
from edgenode_planning.offline_avoidance import OfflineAvoidanceGenerator


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live', type=Path, required=True)
    parser.add_argument('--map', type=Path, required=True)
    args = parser.parse_args()
    packets = [json.loads(line[7:-1]) for line in args.live.read_text().splitlines() if line.startswith("data: '")]
    aligned = [p for p in packets if p.get('spatial_context_aligned') and 'right' in p.get('continuous_corridors', {})]
    row = aligned[-1]
    _, analyzer = context(args.map)
    route = dict(link_ids=row['route_reconstruction']['link_ids'], points=row['global_points_xyz'])
    ego = row['ego_map']
    local = analyzer.projector.extract(route['points'], *ego[:2], horizon_m=20., resample_spacing_m=2.)
    current, occurrence = analyzer._route_owner(route, local)[0]
    seed = 'A219BS010412'
    _, corridor = explore(analyzer, route, local, 'right', seed)
    shape = LaneGeometry({'route': {'points': route['points']}}, {'route'})
    synthetic_station = local['progress_arc_m'] + 45.
    point = shape.sample('route', synthetic_station)
    obstacle = dict(center_xy_m=list(point['point'][:2]), size_m=[4., 1.8], pass_clearance_m=.3,
                    route_station_m=synthetic_station, yaw_rad=np.radians(point['heading']).item())
    generator = OfflineAvoidanceGenerator(analyzer, ContinuousReference)
    attempts = {}
    for name, kwargs in [('single_link', {}), ('continuous_links', {'continuous_seed': ('right', seed)})]:
        started = perf_counter()
        result = generator.generate(route, local, ego, current, obstacle, design(), **kwargs)
        attempts[name] = dict(generation_status=result['generation_status'], reason=result['reason'],
            elapsed_ms=(perf_counter()-started)*1000, phases=result['phases'],
            points_xyz=result['points_xyz'], returned_global_station_m=result.get('returned_global_station_m'))
    cells = np.asarray(row['spatial_occupied_voxels']).reshape(-1, 3)
    yaw = ego[2]
    rotation = [[np.cos(yaw), np.sin(yaw)], [-np.sin(yaw), np.cos(yaw)]]
    xy = (np.unique(cells[:, :2], axis=0)+.5)*row['spatial_occupancy']['voxel_size_m'] @ rotation + ego[:2]
    fig, (overview, detail) = plt.subplots(1, 2, figsize=(13, 7), layout='constrained')
    for axis in (overview, detail):
        axis.plot(*np.asarray(route['points'])[:, :2].T, color='.65', label='Operating route')
        for i, key in enumerate(route['link_ids'][occurrence:occurrence+3]):
            axis.plot(*np.asarray(analyzer.links[key]['points'])[:, :2].T, color='royalblue',
                      linewidth=2, label='Source '+key[-3:])
        for key in corridor['target_link_ids']:
            axis.plot(*np.asarray(analyzer.links[key]['points'])[:, :2].T, '--', color='green',
                      label='Directed neighbor '+key[-3:])
        axis.scatter(*xy.T, s=4, alpha=.35, label='Actual LiDAR occupied cells')
        axis.scatter(*ego[:2], marker='^', color='red', label='MORAI ego')
        axis.scatter(*obstacle['center_xy_m'], marker='x', color='purple', label='Synthetic obstacle probe')
        axis.set(aspect='equal', xlabel='Map X (m)', ylabel='Map Y (m)')
        axis.grid(alpha=.2)
    detail.set(xlim=(ego[0]-22, ego[0]+14), ylim=(ego[1]-12, ego[1]+53),
               title='No return candidate: 414 diverges from 416')
    overview.legend(fontsize=7)
    fig.suptitle('K-City continuous-link diagnosis | EXECUTION_NOT_AUTHORIZED')
    fig.savefig(args.live.parent/'map.png', dpi=160)
    plt.close(fig)
    times = [p['continuous_corridors']['right']['elapsed_ms'] for p in aligned]
    occupied = Counter(p['current_path_occupancy']['centerline_status'] for p in aligned)
    summary = dict(source_route_link_ids=route['link_ids'], current_link_occurrence_index=occurrence,
        ego_map=ego, spatial_stamp_s=row['spatial_occupancy']['stamp_s'],
        live_outputs=len(packets), aligned_outputs=len(aligned),
        unique_aligned_scans=len({p['spatial_occupancy']['stamp_s'] for p in aligned}),
        live_centerline=dict(occupied), observed_track_outputs=sum(p.get('track_count', 0)>0 for p in aligned),
        real_placed_vehicle_verified=False, real_candidate_count=sum(p.get('path_generation_status') == 'PATH_GENERATED' for p in packets),
        real_phase_occupancy={phase: 'UNKNOWN_NO_GENERATED_PATH' for phase in ('ENTRY','PASS','RETURN')},
        real_collision_status='UNKNOWN', continuous_corridor=corridor,
        continuous_live_median_ms=median(times), continuous_live_max_ms=max(times),
        synthetic_obstacle_on_operating_route=obstacle, synthetic_generation_attempts=attempts,
        execution_status='EXECUTION_NOT_AUTHORIZED')
    (args.live.parent/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')


if __name__ == '__main__':
    main()
