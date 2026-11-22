"""Summarize recorded diagnostic packets and plot only matched geometry."""
import argparse
from collections import Counter
import json
from pathlib import Path
from statistics import median

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    directory = args.directory
    packets = [json.loads(line[7:-1]) for line in (directory/'live.log').read_text().splitlines()
               if line.startswith("data: '")]
    aligned = [packet for packet in packets if packet.get('spatial_context_aligned')]
    occupancies = [packet['current_path_occupancy'] for packet in aligned]
    states = Counter(o['centerline_status'] for o in occupancies)
    elapsed = [o['elapsed_ms'] for o in occupancies]
    summary = dict(outputs=len(packets), aligned_outputs=len(aligned), centerline_status=dict(states),
        aligned_distinct_scans=len({o['stamp_s'] for o in occupancies}),
        confirmed_adjacent_outputs=sum(bool(p.get('mgeo_geometric_search', {}).get('neighbors'))
            and p['mgeo_geometric_search'].get('current_link_confirmed', False) for p in aligned),
        generated_paths=sum(p.get('path_generation_status') == 'PATH_GENERATED' for p in packets),
        candidate_phase_checks=sum('candidate_spatial_comparison' in p for p in packets),
        strict_checks=sum('validation_elapsed_s' in p for p in packets),
        collision_states=dict(Counter(p['collision_status'] for p in packets)),
        reasons=dict(Counter(reason.split(':')[0] for p in packets for reason in p['reason'])),
        overlap_median_ms=median(elapsed) if elapsed else None,
        overlap_max_ms=max(elapsed) if elapsed else None)
    if aligned:
        row = next((p for p in reversed(aligned) if p['current_path_occupancy']['hits']), aligned[-1])
        ego = np.asarray(row['ego_map'])
        yaw = ego[2]
        cosine, sine = np.cos(yaw), np.sin(yaw)
        rotation = np.array([[cosine, sine], [-sine, cosine]])
        spatial = row['spatial_occupancy']
        cells = np.asarray(row['spatial_occupied_voxels']).reshape(-1, 3)
        size = spatial['voxel_size_m']
        xy = (np.unique(cells[:, :2], axis=0)+.5)*size @ rotation + ego[:2]
        fig, (ax, close) = plt.subplots(1, 2, figsize=(12, 6), layout='constrained')
        for axis in (ax, close):
            axis.scatter(*xy.T, s=5, label='Observed occupied cells', alpha=.5)
            path = np.asarray(row['local_points_xyz'])
            axis.plot(*path[:, :2].T, color='black', label='Current local path')
            for key, points in row.get('mgeo_candidate_points', {}).items():
                axis.plot(*np.asarray(points)[:, :2].T, '--', linewidth=1, label=key)
            axis.scatter(*ego[:2], marker='^', color='red', label='MORAI ego')
            hits = np.asarray([item['cell_xy'] for item in row['current_path_occupancy']['hits']]).reshape(-1, 2)
            if len(hits):
                axis.scatter(*(((hits+.5)*size) @ rotation + ego[:2]).T, color='orange', label='Centerline intersection')
            candidate = row.get('candidate_points_xyz')
            if candidate:
                path = np.asarray(candidate)
                axis.plot(*path[:, :2].T, color='purple', label='Avoidance candidate')
            axis.set(aspect='equal', xlabel='Map X (m)', ylabel='Map Y (m)')
            axis.grid(alpha=.25)
        ax.legend(fontsize=7)
        close.set(xlim=(ego[0]-12, ego[0]+12), ylim=(ego[1]-6, ego[1]+24), title='Local path and nearby MGeo links')
        fig.suptitle(f"MORAI scan {spatial['stamp_s']:.3f} | {row['current_path_occupancy']['centerline_status']}")
        fig.savefig(directory/'map.png', dpi=160)
        plt.close(fig)
        summary['representative_scan'] = dict(stamp_s=spatial['stamp_s'], ego_map=row['ego_map'],
            centerline=row['current_path_occupancy'], diagnostic_map_match=row.get('diagnostic_map_match'),
            global_route_identity_matches=row.get('global_route_identity_matches'),
            operating_lane_reason=row.get('operating_lane_reason'), mgeo=row.get('mgeo_geometric_search'),
            occupied_planar_cells=len(xy))
    summary['execution_status'] = 'EXECUTION_NOT_AUTHORIZED'
    (directory/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')


if __name__ == '__main__':
    main()
