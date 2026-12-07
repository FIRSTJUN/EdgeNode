"""Tracking eligibility for complete surfaces in the fixed rear ROI."""

import math

import numpy as np


def complete_rear_surfaces(
    observations, ego, offset_x_m, roi_max_x_m=-3.0, edge_margin_m=0.25,
):
    if ego is None or edge_margin_m < 0.0:
        raise ValueError(
            'D rear tracking requires source Ego pose and nonnegative crop margin')
    forward = np.array((math.cos(ego[2]), math.sin(ego[2])))
    origin = np.asarray(ego[:2])
    accepted, clipped = [], []
    for observed in observations:
        vertices = np.asarray(
            [point for piece in observed.footprints for point in piece])
        maximum = float(np.max((vertices - origin) @ forward)) - offset_x_m
        (accepted if maximum < roi_max_x_m - edge_margin_m else clipped).append(
            observed)
    return accepted, clipped
