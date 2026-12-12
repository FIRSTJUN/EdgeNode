"""B-only extraction of sparse, elevated vehicle returns from MORAI LiDAR."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial import cKDTree
from shapely.geometry import MultiPoint, Polygon

from edgenode_perception.lidar_obstacles import (
    LidarObstacleConfig,
    detect_clusters,
    lidar_to_vehicle_xy,
    vehicle_to_world_xy,
)


@dataclass(frozen=True)
class HighBodyConfig:
    high_z_m: float = 0.35
    low_z_m: float = -0.35
    pair_distance_m: float = 1.0
    occluded_depth_m: float = 12.0
    distant_face_min_range_m: float = 45.0
    distant_face_min_width_m: float = 1.35
    distant_face_max_width_m: float = 3.5
    distant_face_max_depth_m: float = 0.75
    distant_face_max_radial_alignment: float = 0.5
    distant_face_low_min_z_m: float = -1.05
    distant_face_low_max_vertical_span_m: float = 0.15

    def __post_init__(self):
        values = (
            self.high_z_m, self.pair_distance_m, self.occluded_depth_m,
            self.distant_face_min_range_m,
            self.distant_face_min_width_m,
            self.distant_face_max_width_m,
            self.distant_face_max_depth_m,
            self.distant_face_low_max_vertical_span_m)
        if not all(math.isfinite(value) and value > 0.0 for value in values):
            raise ValueError('positive finite high-body parameters required')
        if not math.isfinite(self.low_z_m) or self.low_z_m >= self.high_z_m:
            raise ValueError('low body threshold must be below high threshold')
        if self.distant_face_min_width_m >= self.distant_face_max_width_m:
            raise ValueError('distant vehicle face width bounds are invalid')
        if not 0.0 < self.distant_face_max_radial_alignment < 1.0:
            raise ValueError('distant vehicle face alignment is invalid')
        if (not math.isfinite(self.distant_face_low_min_z_m)
                or self.distant_face_low_min_z_m >= self.high_z_m):
            raise ValueError('distant low vehicle face height is invalid')


@dataclass(frozen=True)
class HighBodyDetection:
    """OBB observation, measured collision solid and conservative occupancy."""

    observed_pieces: tuple
    observed_shape: Polygon
    collision_shape: Polygon
    occupancy_shape: Polygon


class HighBodyObstacleDetector:
    """Require vertically separated returns before creating a solid obstacle.

    Phase A's verified low-height detector is not changed. This independent B
    input recognizes a vehicle face only when high body and low body evidence
    occupy the same XY area. The unseen depth is extended away from Ego so a
    retained path cannot return through the occluded length of a bus or truck.
    """

    def __init__(self, config=None):
        self.config = config or HighBodyConfig()
        self.lidar_config = LidarObstacleConfig(
            roi_min_x=1.0,
            roi_max_x=100.0,
            roi_min_y=-8.0,
            roi_max_y=8.0,
            ground_z_threshold=-1.0,
            obstacle_height_filter_enabled=True,
            obstacle_max_z_m=1.5,
            oriented_footprints=True,
            native_geometry=True,
            ground_plane_filter_enabled=True,
            ground_plane_neighbor_m=1.5,
            ground_plane_max_slope=0.15,
            ground_plane_tolerance_m=0.04,
            ground_plane_min_seed_points=5,
            near_origin_radius_m=0.3,
            self_mask_min_x=-2.4,
            self_mask_max_x=2.0,
            self_mask_half_width_y=0.8,
            cluster_distance_m=0.8,
            min_cluster_points=5,
            min_footprint_extent_m=0.05,
        )

    def _distant_vehicle_face(self, patch):
        """Recognize a sparse, broad vehicle face after lower beams vanish."""
        patch = np.asarray(patch, dtype=float)
        if (
            patch.ndim != 2 or patch.shape[1] != 3 or not len(patch)
            or np.hypot(*np.mean(patch[:, :2], axis=0))
            < self.config.distant_face_min_range_m
        ):
            return False
        z_min = float(np.min(patch[:, 2]))
        z_max = float(np.max(patch[:, 2]))
        high_face = z_min >= self.config.high_z_m
        low_face = (
            z_min >= self.config.distant_face_low_min_z_m
            and z_max - z_min
            <= self.config.distant_face_low_max_vertical_span_m)
        if not high_face and not low_face:
            return False
        center = np.mean(patch[:, :2], axis=0)
        distance = float(np.hypot(*center))
        centered = patch[:, :2] - center
        _, _, axes = np.linalg.svd(centered, full_matrices=False)
        projected = centered @ axes.T
        extents = np.ptp(projected, axis=0)
        major, minor = sorted(map(float, extents), reverse=True)
        return (
            self.config.distant_face_min_width_m <= major
            <= self.config.distant_face_max_width_m
            and minor <= self.config.distant_face_max_depth_m
            and abs(float(axes[0] @ (center / distance)))
            <= self.config.distant_face_max_radial_alignment
        )

    def _relevant_points(self, points):
        """Discard returns that cannot participate in any high-body proof."""
        points = np.asarray(points, dtype=float)
        if points.ndim != 2 or points.shape[1] != 3:
            return np.empty((0, 3), dtype=float)
        points = points[np.isfinite(points).all(axis=1)]
        if not len(points):
            return points
        high = points[:, 2] >= self.config.high_z_m
        low = points[:, 2] >= self.config.distant_face_low_min_z_m
        distant = np.hypot(points[:, 0], points[:, 1]) >= (
            self.config.distant_face_min_range_m)
        relevant = high | (low & distant)
        if np.any(high) and np.any(low & ~distant):
            distance = cKDTree(points[high, :2]).query(
                points[low & ~distant, :2], k=1)[0]
            near_low_indices = np.flatnonzero(low & ~distant)
            relevant[near_low_indices[
                distance <= self.config.pair_distance_m
                + 2.0 * self.lidar_config.cluster_distance_m]] = True
        return points[relevant]

    def detect_with_surfaces(self, points, pose):
        if (
            len(pose) != 3
            or not all(math.isfinite(value) for value in pose)
        ):
            return ()
        points = self._relevant_points(points)
        patches = []
        clusters = detect_clusters(
            points, self.lidar_config, cluster_points=patches)
        if len(clusters) != len(patches):
            return ()
        records = []
        for cluster, patch in zip(clusters, patches):
            patch = np.asarray(patch, dtype=float)
            if patch.ndim != 2 or patch.shape[1] != 3 or not len(patch):
                return ()
            records.append((cluster, patch, (
                float(cluster.center_xyz[0]),
                float(cluster.center_xyz[1]),
            )))

        traditional_high = [
            row for row in records
            if np.max(row[1][:, 2]) >= self.config.high_z_m]
        distant_low = [
            row for row in records
            if self._distant_vehicle_face(row[1])
            and not any(
                math.dist(row[2], upper[2])
                <= self.config.pair_distance_m
                for upper in traditional_high)]
        high = traditional_high + distant_low
        low = [row for row in records if np.min(row[1][:, 2]) <= self.config.low_z_m]
        detections = []
        used = set()
        for upper in high:
            nearest = min(
                low,
                key=lambda lower: math.dist(upper[2], lower[2]),
                default=None,
            )
            paired = (
                nearest is not None
                and math.dist(upper[2], nearest[2])
                <= self.config.pair_distance_m)
            if not paired and not self._distant_vehicle_face(upper[1]):
                continue
            key = (
                tuple(sorted((id(upper[0]), id(nearest[0]))))
                if paired else (id(upper[0]),))
            if key in used:
                continue
            used.add(key)
            sensor_pieces = [tuple(upper[0].footprint_xy())]
            measured_rows = [upper]
            if paired and nearest is not upper:
                sensor_pieces.append(tuple(nearest[0].footprint_xy()))
                measured_rows.append(nearest)
            sensor_points = [
                point for piece in sensor_pieces for point in piece]
            measured_sensor_points = [
                tuple(map(float, point[:2]))
                for row in measured_rows
                for point in row[1]
            ]
            surface_center = np.mean(measured_sensor_points, axis=0)
            surface_range = float(np.hypot(*surface_center))
            if not math.isfinite(surface_range) or surface_range <= 0.0:
                continue
            occlusion_direction = surface_center / surface_range
            collision_sensor_points = measured_sensor_points + [
                (
                    x + self.config.occluded_depth_m * occlusion_direction[0],
                    y + self.config.occluded_depth_m * occlusion_direction[1],
                )
                for x, y in measured_sensor_points
            ]
            occupancy_sensor_points = sensor_points + [
                (
                    x + self.config.occluded_depth_m * occlusion_direction[0],
                    y + self.config.occluded_depth_m * occlusion_direction[1],
                )
                for x, y in sensor_points
            ]

            def world_point(point):
                vehicle = lidar_to_vehicle_xy(
                    point[0], point[1], self.lidar_config)
                return vehicle_to_world_xy(*vehicle, *pose)

            world_pieces = tuple(
                tuple(world_point(point) for point in piece)
                for piece in sensor_pieces)
            observed_shape = MultiPoint([
                point for piece in world_pieces for point in piece
            ]).convex_hull
            collision_shape = MultiPoint([
                world_point(point) for point in collision_sensor_points
            ]).convex_hull
            occupancy_shape = MultiPoint([
                world_point(point) for point in occupancy_sensor_points
            ]).convex_hull
            if (
                isinstance(observed_shape, Polygon)
                and not observed_shape.is_empty
                and observed_shape.is_valid
                and observed_shape.area > 0.0
                and isinstance(collision_shape, Polygon)
                and not collision_shape.is_empty
                and collision_shape.is_valid
                and collision_shape.area > 0.0
                and isinstance(occupancy_shape, Polygon)
                and not occupancy_shape.is_empty
                and occupancy_shape.is_valid
                and occupancy_shape.area > 0.0
            ):
                detections.append(HighBodyDetection(
                    observed_pieces=world_pieces,
                    observed_shape=observed_shape,
                    collision_shape=collision_shape,
                    occupancy_shape=occupancy_shape,
                ))
        return tuple(detections)

    def detect(self, points, pose):
        return tuple(
            detection.collision_shape
            for detection in self.detect_with_surfaces(points, pose))
