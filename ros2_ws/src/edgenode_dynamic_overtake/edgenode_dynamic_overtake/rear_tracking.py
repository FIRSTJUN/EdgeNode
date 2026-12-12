"""Tracking-only eligibility of complete rear ROI surfaces.

Every raw point remains in the collision scene. A face clipped at the ROI
edge cannot stand in for a physical vehicle face in the position estimator.
"""
import math
import numpy as np


def complete_rear_surfaces(observations, ego, offset_x_m, roi_max_x_m=-3., edge_margin_m=.25):
    if ego is None or edge_margin_m < 0:
        raise ValueError('D rear tracking requires source Ego pose and nonnegative crop margin')
    forward = np.array((math.cos(ego[2]), math.sin(ego[2])))
    origin = np.asarray(ego[:2])
    accepted, clipped = [], []
    for observed in observations:
        vertices = np.asarray([p for piece in observed.footprints for p in piece])
        maximum = float(np.max((vertices-origin) @ forward))-offset_x_m
        (accepted if maximum < roi_max_x_m-edge_margin_m else clipped).append(observed)
    return accepted, clipped


def original_scene(main, roof, rear):
    """All original solids, including tracking-ineligible clipped components."""
    ms, rs, bs = (frame['status']['source_stamp_ns'] for frame in (main, roof, rear))
    if rs != bs or abs(rs-ms) > 20_000_000:
        raise ValueError('D original three-view physical epoch mismatch')
    return dict(source_ns=ms, points=main['points']+roof['points']+rear['points'],
                supplemental_start_index=len(main['points']), supplemental_source_ns=rs,
                supplemental_frames=[dict(role=role, source_ns=frame['status']['source_stamp_ns'],
                    obstacle_digest=frame['status']['obstacle_digest'], point_count=len(frame['points']))
                    for role, frame in (('roof_front', roof), ('roof_rear', rear))])
