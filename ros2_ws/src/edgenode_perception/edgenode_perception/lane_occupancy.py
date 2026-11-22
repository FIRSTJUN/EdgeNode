"""Measured occupancy candidates. Point returns alone never certify free space."""
import math
from time import monotonic, perf_counter
import numpy as np
from .pedestrian_logic import clusters, projection
from .person_fusion import ground_clusters
from .occupancy_tracking import CompensatedTracker


class OccupancyMeasurements:
    def __init__(self, measurement_model=None):
        self.audit = {}
        self.spatial_occupancy = None
        self.tracker = CompensatedTracker()
        self.measurement_model=measurement_model or {}

    def process(self, points, ego, stamp, pose_motion=None, sensor_transform=None):
        self.spatial_occupancy = None
        started = perf_counter()
        q = np.asarray(points, float).reshape(-1, 3)
        self.audit = audit = dict(stamp_s=stamp, input_points=len(q), input_array_bytes=q.nbytes,
                                  object_limit=64, voxel_m=.35, minimum_support=1)
        if not np.isfinite(q).all() or not all(math.isfinite(x) for x in (*ego, stamp)):
            raise ValueError('NONFINITE_OCCUPANCY_INPUT')
        visibility_model=dict(self.measurement_model)
        if sensor_transform is not None:visibility_model['base_from_lidar']=np.asarray(sensor_transform).tolist()
        origin=np.asarray(visibility_model.get('base_from_lidar',np.eye(4)))[:3,3]
        if visibility_model.get('lidar_model'):
            limits=visibility_model['lidar_model'];distance=np.linalg.norm(q-origin,axis=1)
            q=q[(distance>=limits['min_range_m'])&(distance<=limits['max_effective_range_m'])]
        audit["range_filtered_points"] = len(q)
        _, plane = ground_clusters(q, include_objects=False)
        audit["ground_stage_ms"] = (perf_counter()-started)*1000
        if plane.get('status') != 'PLANE_ESTIMATED':
            raise ValueError('OCCUPANCY_GROUND_UNKNOWN')
        height = q @ np.asarray(plane['normal']) + plane['offset_m']
        # Preserve all non-ground object shapes (cars/walls included), unlike
        # person fusion's intentionally restricted person-shape clusters.
        vehicle=self.measurement_model.get('actual_vehicle',{})
        max_z=vehicle.get('top_extent_m',2.8)+.2
        above = q[(height > .14) & (q[:,2]<max_z)]
        bounds=(-vehicle['rear_extent_m'],vehicle['front_extent_m'],-vehicle['right_extent_m'],vehicle['left_extent_m']) if vehicle else (-2.8,2.8,-1.3,1.3)
        audit.update(above_ground_points=len(above), self_bounds=bounds, max_z_m=max_z,
                     max_range_m=self.measurement_model.get("lidar_model", {}).get("max_effective_range_m", 45.)+float(np.linalg.norm(origin)))
        cluster_started = perf_counter()
        occupied_voxels = []
        objects = clusters(above, ground_z=-math.inf, epsilon=.35, minimum=1,
            max_range=self.measurement_model.get('lidar_model',{}).get('max_effective_range_m',45.)+float(np.linalg.norm(origin)),self_bounds=bounds,max_z=max_z,audit=audit,occupied_voxels=occupied_voxels)
        spatial_started = perf_counter()
        audit.update(filter_and_ground_ms=(cluster_started-started)*1000,
                     clustering_ms=(spatial_started-cluster_started)*1000)
        self.spatial_occupancy = dict(
            frame_id='base_link', stamp_s=stamp, voxel_size_m=.35,
            occupied_voxels=np.asarray(occupied_voxels, dtype=int).tolist(), component_count=len(objects),
            tracking_status='UNAVAILABLE', coverage_status='UNKNOWN',
            occlusion_status='UNKNOWN', unobserved_space_status='UNKNOWN',
            collision_status='UNKNOWN', future_prediction_status='UNKNOWN',
            execution_status='EXECUTION_NOT_AUTHORIZED')
        audit['spatial_occupancy_ms'] = (perf_counter()-spatial_started)*1000
        self.spatial_occupancy["voxels_ready_monotonic_s"] = monotonic()
        signatures = {(tuple(obj["center"]), tuple(obj["size"]), obj["radius"]) for obj in objects}
        audit.update(object_count=len(objects), exact_duplicate_geometries=len(objects)-len(signatures),
                     singleton_components=audit["component_support"].count(1),
                     tracks_before=len(self.tracker.tracks), track_count=0, tracking_attempted=False,
                     obstacle_input_ms=(perf_counter()-started)*1000)
        if len(objects) > 64:
            self.spatial_occupancy["tracking_status"] = "OBSTACLE_BUDGET_EXCEEDED"
            raise ValueError('OCCUPANCY_OBSTACLE_BUDGET')
        model=dict(self.measurement_model)
        if model and pose_motion:
            motion=pose_motion['ego_speed_mps']+45*abs(pose_motion['ego_yaw_rate_radps'])
            sensor=model.get('lidar_model',{})
            duration=sensor.get('scan_duration_s',0)*max(1.,pose_motion.get('observed_scan_period_s',0)/max(sensor.get('scan_period_s',1.),1e-6))
            model['scan_motion_bound_m']=duration*motion
        audit["tracking_attempted"] = True
        track_started = perf_counter()
        audit["tracking_preparation_ms"] = (track_started-spatial_started)*1000 - audit["spatial_occupancy_ms"]
        records = self.tracker.update(objects,ego,stamp,model)
        self.spatial_occupancy["tracking_status"] = "TRACKS_AVAILABLE_UNQUALIFIED"
        audit.update(track_ms=(perf_counter()-track_started)*1000, track_count=len(records),
                     duplicate_track_ids=len(records)-len({track["id"] for track in records}),
                     motion_fit_count=sum(t["motion_candidate"].get("valid") is True for t in records))
        for track in records:
            track["measurement_stamp_s"] = stamp - track["age_s"]
        ground = q[abs(height) <= .10]
        cells = np.unique(np.floor(ground[:, :2] / .5).astype(int), axis=0)
        return dict(tracks=records, objects_base=objects, ground_plane=dict(plane,
            stamp_s=stamp, verified=False, evidence=''),
            observed_ground_cells_base=cells.tolist(), observed_cell_size_m=.5,
            simple_observed_cells_base=simple_observed_cells(ground,objects,model=visibility_model,plane=plane),
            # Observed returns are support, not a polygon of guaranteed visibility.
            coverage_polygon_m=[], prediction_horizon_s=0.)


def lane_states(map_context, ego, tracks):
    states = {side:dict(status='UNKNOWN', lane_id=None, verified=False,
                       confidence=0., obstacle_ids=[]) for side in ('current','left','right')}
    if map_context is None:
        return states
    match = map_context.matcher.match(ego[0], ego[1], math.degrees(ego[2]))
    if match is None:
        return states
    current = map_context.matcher.links_by_id[match['link_id']]
    links = dict(current=current['idx'], left=current.get('left_lane_change_dst_link_idx'),
                 right=current.get('right_lane_change_dst_link_idx'))
    for side, idx in links.items():
        lane = map_context.matcher.links_by_id.get(idx)
        states[side]['lane_id'] = idx
        if lane is None:
            continue
        path = [p[:2] for p in lane['points']]
        # Width is unknown: use a conservative candidate association only.
        ids = [t['id'] for t in tracks if projection(t['observed_map_xy_m'], path)[0]
               <= 3.25+t['radius_m']+t['uncertainty_m']]
        states[side].update(status='OCCUPIED_CANDIDATE' if ids else 'UNKNOWN',
                           obstacle_ids=ids, association='MAP_CENTERLINE_CANDIDATE')
    return states


def simple_observed_cells(ground, obstacles, model=None, plane=None, *, return_audit=False):
    """Return support cells, excluding measured obstacle cells and occluded wedges.

    This model is only eligible with independent visibility qualification. It
    never fills gaps, takes a convex hull, or propagates earlier scans as fresh.
    """
    ground=np.asarray(ground,float).reshape(-1,3)
    cells,counts=np.unique(np.floor(ground[:,:2]/.5).astype(int),axis=0,return_counts=True)
    qualified_counts=counts[counts>=4] if return_audit else None
    cells=cells[counts>=4]
    audit=dict(scope='MODEL_SUPPORT_TRACE_NOT_FREE_SPACE_CERTIFICATION',
        shadow_model='2D_INFLATED_DISK_WITHOUT_HEIGHT_TEST',
        minimum_support=4, support_cells=cells.tolist(), support_counts=qualified_counts.tolist(),
        obstacle_wedges=[], sensor_view_applied=False, fov_rejected_cells=[], observed_cells=[]) if return_audit else None
    if not len(cells):return audit if return_audit else []
    origin=np.asarray((model or {}).get('base_from_lidar',np.eye(4)))[:2,3]
    centers=(cells+.5)*.5-origin;ranges=np.linalg.norm(centers,axis=1);angles=np.arctan2(centers[:,1],centers[:,0])
    keep=np.ones(len(cells),bool)
    for index,obj in enumerate(obstacles):
        xy=np.asarray(obj['center'][:2])-origin;distance=np.linalg.norm(xy);radius=obj['radius']+.8
        delta=np.abs(np.arctan2(np.sin(angles-math.atan2(xy[1],xy[0])),np.cos(angles-math.atan2(xy[1],xy[0]))))
        half=math.asin(min(1.,(radius+.36)/max(distance,1e-6)))
        blocked=(delta<=half)&(ranges>=max(0.,distance-radius-.36))
        if return_audit:
            audit['obstacle_wedges'].append(dict(index=index,
                center_base=list(obj['center']), observed_size=list(obj['size']) if 'size' in obj else None,
                measured_radius_m=float(obj['radius']), fixed_radius_margin_m=.8,
                cell_margin_m=.36, effective_radius_m=float(radius+.36),
                sensor_center_distance_m=float(distance), half_angle_rad=float(half),
                minimum_range_m=float(max(0.,distance-radius-.36)),
                blocked_support_cells=cells[blocked].tolist(),
                newly_blocked_support_cells=cells[blocked&keep].tolist(),
                physical_occlusion_verified=False))
        keep &= ~blocked
    cells=cells[keep]
    if model and model.get('lidar_model') and plane:
        from .lidar_visibility import in_sensor_view
        visible=in_sensor_view(cells,model,plane)
        if return_audit:
            audit['sensor_view_applied']=True
            audit['fov_rejected_cells']=cells[~visible].tolist()
        cells=cells[visible]
    if return_audit:
        audit['observed_cells']=cells.tolist()
        return audit
    return cells.tolist()
