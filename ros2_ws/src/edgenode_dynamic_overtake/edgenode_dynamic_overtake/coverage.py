"""Measured raw LiDAR ray support; an empty track list is not free space."""

import math

import numpy as np


class RaySupport:
    def __init__(self, xyz, source_ns):
        xyz = np.asarray(xyz, dtype=float)
        if (
            xyz.ndim != 2
            or xyz.shape[1] != 3
            or type(source_ns) is not int
            or source_ns <= 0
        ):
            raise ValueError('finite XYZ source frame required')
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        order = np.argsort(np.arctan2(xyz[:, 1], xyz[:, 0]))
        self.xyz = xyz[order]
        self.ranges = np.linalg.norm(self.xyz[:, :2], axis=1)
        self.azimuth = np.arctan2(self.xyz[:, 1], self.xyz[:, 0])
        self.source_ns = source_ns

    def support(
        self, target_xy, *, now_ns, angular_tolerance_rad=0.006,
        minimum_belt_z=-0.9, maximum_belt_z=-0.4,
    ):
        if not -0.05 <= (now_ns - self.source_ns) / 1e9 <= 0.6:
            return {'proven': False, 'reason': 'RAW_RAY_SOURCE_STALE'}
        distance = float(np.linalg.norm(target_xy))
        if distance <= 0.0:
            return {'proven': False, 'reason': 'INVALID_RAY_TARGET'}
        azimuth = math.atan2(target_xy[1], target_xy[0])
        indices = []
        for turn in (-2.0 * math.pi, 0.0, 2.0 * math.pi):
            low, high = np.searchsorted(
                self.azimuth,
                (azimuth - angular_tolerance_rad + turn,
                 azimuth + angular_tolerance_rad + turn))
            indices.extend(range(low, high))
        index = np.asarray(indices, dtype=int)
        index = index[self.ranges[index] >= distance + 1.0]
        z = self.xyz[index, 2] * distance / self.ranges[index]
        good = index[(z >= minimum_belt_z) & (z <= maximum_belt_z)]
        return {
            'proven': len(good) >= 2,
            'reason': (
                'MEASURED_BODY_BELT_RAY_SUPPORT'
                if len(good) >= 2 else 'BODY_BELT_RAY_SUPPORT_UNPROVEN'),
            'ray_count': len(good),
            'target_sensor_xy': list(map(float, target_xy)),
            'minimum_endpoint_range_m': (
                float(self.ranges[good].min()) if len(good) else None),
        }
