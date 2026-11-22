"""Analyze one archived MORAI scan and compare it with an existing path preview."""
import argparse
import csv
import hashlib
import importlib.util
import json
from pathlib import Path
from statistics import median
from time import perf_counter
from unittest.mock import patch

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.distance import cdist

from edgenode_perception import lane_occupancy
from edgenode_perception.person_fusion import ground_clusters
from edgenode_planning.offline_avoidance import boxes
from edgenode_planning.spatial_occupancy import compare_spatial_occupancy, intersect_voxels


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('scan', 'scene', 'live', 'baseline', 'output'):
        parser.add_argument('--'+name, type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    with np.load(args.scan, allow_pickle=False) as capture:
        points, ego, matrix = (capture[k] for k in ('points', 'ego', 'matrix'))
        stamp = float(capture['stamp'])
        model, alignment = (json.loads(str(capture[k])) for k in ('model', 'alignment'))
    core = lane_occupancy.OccupancyMeasurements(model)
    groups = []
    cluster = lane_occupancy.clusters

    def process(measurements):
        try:
            measurements.process(points, ego, stamp, alignment, matrix)
        except ValueError as exc:
            if str(exc) != 'OCCUPANCY_OBSTACLE_BUDGET':
                raise
        else:
            raise ValueError('Expected archived overflow')

    with patch.object(lane_occupancy, 'clusters',
                      side_effect=lambda *a, **kw: cluster(*a, **kw, component_points=groups)):
        process(core)

    scene = json.loads(args.scene.read_text())
    path = scene['result']
    rotation = np.array([[np.cos(ego[2]), -np.sin(ego[2])],
                         [np.sin(ego[2]), np.cos(ego[2])]])
    map_xy = np.asarray(path['points_xyz'])[:, :2]
    base_xy = (map_xy-ego[:2]) @ rotation
    footprints = boxes(base_xy, np.asarray(path['headings_rad'])-ego[2],
                       path['design_model']['vehicle'], path['metrics']['footprint_inflation_m'])
    phases = {phase['name']: footprints[phase['start_index']:phase['end_index']+1]
              for phase in path['phases']}
    spatial = core.spatial_occupancy
    voxels = np.asarray(spatial['occupied_voxels'])
    start = perf_counter()
    phase_hits = {name: len(intersect_voxels(voxels, .35, rectangles))
                  for name, rectangles in phases.items()}
    overlap_ms = (perf_counter()-start)*1000
    evaluated = compare_spatial_occupancy(spatial, phases, stamp_s=stamp, now_s=stamp,
                                         footprint_verified=False, tf_verified=False)
    _, plane = ground_clusters(points, include_objects=False)
    centers = np.array([(g.min(axis=0)+g.max(axis=0))/2 for g in groups])
    distances = cdist(centers, centers)
    np.fill_diagonal(distances, np.inf)
    rows = []
    for i, group in enumerate(groups):
        center = centers[i]
        lo, hi = group.min(axis=0), group.max(axis=0)
        height = group @ np.asarray(plane['normal']) + plane['offset_m']
        rows.append(dict(component_id=i+1, point_count=len(group), x=center[0], y=center[1], z=center[2],
                         x_min=lo[0], x_max=hi[0], y_min=lo[1], y_max=hi[1], z_min=lo[2], z_max=hi[2],
                         length_x_m=hi[0]-lo[0], width_y_m=hi[1]-lo[1], height_z_m=hi[2]-lo[2],
                         range_xy_m=np.linalg.norm(center[:2]), bearing_deg=np.degrees(np.arctan2(center[1], center[0])),
                         ground_height_min_m=min(height), ground_height_max_m=max(height),
                         nearest_component_id=int(np.argmin(distances[i]))+1,
                         nearest_center_distance_m=min(distances[i]),
                         preview_min_sample_center_distance_m=float(cdist(group[:, :2], base_xy).min()),
                         preview_footprint_intersection=bool(len(intersect_voxels(
                             np.unique(np.floor(group/.35).astype(int), axis=0), .35, footprints)))))
    with (args.output/'components.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)

    fig, axes = plt.subplots(1, 3, figsize=(15, 5))
    for i, group in enumerate(groups):
        axes[0].scatter(group[:, 0], group[:, 1], s=1, color=plt.cm.tab20(i % 20))
    axes[0].scatter(0, 0, marker='^', color='black')
    axes[0].set(xlabel='base_link X (m)', ylabel='base_link Y (m)', title='116 observed components', aspect='equal')
    axes[1].scatter([row['range_xy_m'] for row in rows], [row['height_z_m'] for row in rows],
                    c=np.log1p([row['point_count'] for row in rows]), s=14)
    axes[1].set(xlabel='range (m)', ylabel='Z extent (m)', title='Component extent and support')
    occupied_xy = (voxels[:, :2]+.5)*.35
    axes[2].scatter(*occupied_xy.T, s=1, label='archived LiDAR voxels')
    axes[2].plot(*base_xy.T, label='historical path preview')
    axes[2].set(xlabel='base_link X (m)', ylabel='base_link Y (m)', title='Geometry overlay only', aspect='equal')
    axes[2].legend()
    fig.tight_layout()
    fig.savefig(args.output/'components.png', dpi=150)
    plt.close(fig)

    spec = importlib.util.spec_from_file_location('edgenode_perception._previous_occupancy', args.baseline)
    previous = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(previous)
    timing = {'before': [], 'after': []}
    for _ in range(16):
        for key, constructor in (('before', previous.OccupancyMeasurements), ('after', lane_occupancy.OccupancyMeasurements)):
            measurements = constructor(model)
            process(measurements)
            assert measurements.audit['component_support'] == core.audit['component_support']
            timing[key].append(measurements.audit)
    live = [json.loads(line[7:-1]) for line in args.live.read_text().splitlines() if line.startswith("data: '")]
    scans = {row['spatial_occupancy']['stamp_s']: row['spatial_occupancy']
             for row in live if 'spatial_occupancy' in row}
    scan_hashes = [
        dict({k: v for k, v in scan.items() if k != 'occupied_voxels'},
             occupied_voxel_sha256=hashlib.sha256(
                 np.asarray(sorted(scan['occupied_voxels']), dtype='<i8').tobytes()).hexdigest())
        for scan in scans.values()
    ]
    (args.output/'scan_hashes.json').write_text(json.dumps(scan_hashes, indent=2)+'\n')
    summary = dict(
        stamp_s=stamp, archive_sha256=hashlib.sha256(args.scan.read_bytes()).hexdigest(),
        archived_base_points_sha256=hashlib.sha256(points.astype('<f8').tobytes()).hexdigest(),
        audit=core.audit, occupied_voxels=len(voxels), occupied_planar_cells=len(np.unique(voxels[:, :2], axis=0)),
        preview_phase_hits=phase_hits, preview_overlap_ms=overlap_ms,
        min_preview_range_xy_m=float(np.linalg.norm(base_xy, axis=1).min()),
        preview_swept_min_range_lower_bound_m=float(np.linalg.norm(base_xy, axis=1).min()
            -np.linalg.norm(footprints-base_xy[:, None, :], axis=2).max()),
        comparison=evaluated, original_camera_pair_available=False,
        live_outputs=len(live), live_unique_spatial_scans=len(scans),
        live_unique_raw_payload_hashes=len({s['raw_payload_sha256'] for s in scans.values()}),
        live_unique_voxel_hashes=len({s['occupied_voxel_sha256'] for s in scan_hashes}),
        live_component_counts=sorted({s['component_count'] for s in scans.values()}),
        live_stamp_range_s=[min(scans), max(scans)] if scans else None,
        timing_medians_ms={key: {field: median(row[field] for row in values[1:])
                                 for field in values[0] if field.endswith('_ms')}
                           for key, values in timing.items()},
        execution_status='EXECUTION_NOT_AUTHORIZED')
    (args.output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')


if __name__ == '__main__':
    main()
