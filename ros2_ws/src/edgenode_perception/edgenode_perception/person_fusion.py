"""Pure geometry for diagnostic person fusion. No ground-truth input or controls."""
import math
import numpy as np
from .pedestrian_logic import clusters, projection


def validate_detections(payload):
    if payload.get('schema') != 1 or payload.get('status') not in ('OK', 'NO_DETECTIONS'):
        raise ValueError('PERSON_DETECTOR_NOT_READY')
    w, h = payload['image_size']
    if (not isinstance(w, int) or not isinstance(h, int) or w <= 0 or h <= 0
            or not isinstance(payload['source_stamp_ns'], int) or payload['source_stamp_ns'] <= 0
            or not payload['frame_id'] or not payload.get('model_connected')):
        raise ValueError('INVALID_PERSON_HEADER')
    for item in payload['detections']:
        a, b, c, d = item['box_xyxy']
        confidence = item['confidence']
        if (item['class_id'] != 0 or item['class_name'] != 'person'
                or not all(math.isfinite(x) for x in (a, b, c, d, confidence))
                or not 0 <= a < c <= w or not 0 <= b < d <= h or not 0 <= confidence <= 1):
            raise ValueError('INVALID_PERSON_DETECTION')
    return payload


def validate_calibration(raw):
    if raw.get('schema') != 1 or not raw.get('evidence'):
        raise ValueError('CALIBRATION_PROVENANCE_MISSING')
    k = np.asarray(raw['intrinsic'], dtype=float).reshape(3, 3)
    optical = np.asarray(raw['optical_from_camera'], dtype=float).reshape(3, 3)
    if (not np.isfinite(k).all() or not np.isfinite(optical).all()
            or k[0, 0] <= 0 or k[1, 1] <= 0 or not np.allclose(k[2], [0, 0, 1])
            or not 0 <= k[0, 2] <= raw['image_width'] or not 0 <= k[1, 2] <= raw['image_height']
            or not np.allclose(optical @ optical.T, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(optical), 1.)
            or raw['image_width'] <= 0 or raw['image_height'] <= 0
            or not raw.get('camera_frame') or any(abs(x) > 1e-9 for x in raw.get('distortion', [0.]))):
        raise ValueError('CALIBRATION_INVALID_OR_DISTORTED')
    return k, optical


def ground_clusters(points, *, include_objects=True):
    """Estimate a near-horizontal road plane; failure forbids person confirmation.

    Unlike a fixed sensor-height threshold this works in the transformed body frame.
    A plane is a local hypothesis; slopes/curbs/merged objects need separate testing.
    """
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    p = p[np.isfinite(p).all(axis=1)]
    p = p[(np.linalg.norm(p[:, :2], axis=1) < 45.) & (p[:, 2] < 3.) &
          ~((abs(p[:, 0]) < 2.8) & (abs(p[:, 1]) < 1.3))]
    low = p[(p[:, 0] > 3) & (p[:, 0] < 30) & (abs(p[:, 1]) < 12)
            & (p[:, 2] > -2.) & (p[:, 2] < .5)]
    if len(low) < 100:
        return [], dict(status='GROUND_UNKNOWN', reason='INSUFFICIENT_ROAD_POINTS')
    rng = np.random.default_rng(0)
    sample = low[::max(1, len(low)//1200)]
    best, best_mask = None, None
    for _ in range(48):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        normal = np.cross(b-a, c-a)
        length = np.linalg.norm(normal)
        if length < 1e-8:
            continue
        normal /= length
        if normal[2] < 0:
            normal = -normal
        if normal[2] < math.cos(math.radians(12)):
            continue
        offset = -normal @ a
        mask = abs(sample @ normal+offset) < .10
        if best_mask is None or mask.sum() > best_mask.sum():
            best, best_mask = (normal, offset), mask
    if best is None or best_mask.mean() < .45 or np.ptp(sample[best_mask, 0]) < 8 or np.ptp(sample[best_mask, 1]) < 4:
        return [], dict(status='GROUND_UNKNOWN', reason='PLANE_SUPPORT_OR_SPAN_INSUFFICIENT')
    support = sample[best_mask]
    center = support.mean(axis=0)
    _, _, vectors = np.linalg.svd(support-center, full_matrices=False)
    normal = vectors[-1]
    if normal[2] < 0:
        normal = -normal
    if normal[2] < math.cos(math.radians(12)):
        return [], dict(status='GROUND_UNKNOWN', reason='REFINED_PLANE_TILT')
    offset = -normal @ center
    height = p @ normal+offset
    above = p[(height > .14) & (height < 2.6)]
    objects = clusters(above, ground_z=-math.inf, epsilon=.35, minimum=4) if include_objects else []
    # Geometry gate removes road-connected walls/cars from person association.
    objects = [o for o in objects if .5 <= o['size'][2] <= 2.5
               and .10 <= max(o['size'][:2]) <= 1.8 and min(o['size'][:2]) <= 1.2]
    return objects, dict(status='PLANE_ESTIMATED', normal=normal.tolist(), offset_m=float(offset),
                         support_fraction=float(best_mask.mean()), above_ground_points=len(above))


def box_iou(a, b):
    w, h = max(0., min(a[2], b[2])-max(a[0], b[0])), max(0., min(a[3], b[3])-max(a[1], b[1]))
    intersection = w*h
    union = (a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-intersection
    return intersection/union if union > 0 else 0.


def associate_clusters(objects, boxes, optical_from_base, intrinsic):
    projected, links = [], []
    for i, obj in enumerate(objects):
        center, half = np.array(obj['center']), np.array(obj['size'])/2
        corners = np.array([center+half*[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
        camera = corners @ optical_from_base[:3, :3].T+optical_from_base[:3, 3]
        if np.any(camera[:, 2] <= .1):
            projected.append(None)
            continue
        uvw = camera @ intrinsic.T
        uv = uvw[:, :2]/uvw[:, 2:3]
        rectangle = [float(uv[:, 0].min()), float(uv[:, 1].min()), float(uv[:, 0].max()), float(uv[:, 1].max())]
        projected.append(rectangle)
        for j, box in enumerate(boxes):
            overlap = box_iou(rectangle, box['box_xyxy'])
            if overlap >= .15:
                links.append((i, j, overlap))
    # Ambiguous clusters or duplicate boxes never produce a positive label.
    matches = []
    for i, j, score in links:
        if sum(a == i for a, _, _ in links) == 1 and sum(b == j for _, b, _ in links) == 1:
            matches.append(dict(cluster_index=i, box_index=j, projection_iou=score,
                                projected_box=projected[i], confidence=boxes[j]['confidence']))
    return matches, projected


def relative_ttc(position, velocity, radius, *, horizon=6.):
    """Constant relative translation against an expanded vehicle rectangle.

    None means no intersection within horizon, not infinite numerical TTC.
    Vehicle rotation/curved trajectories must be rejected by the caller.
    """
    if not all(math.isfinite(v) for v in (*position, *velocity, radius)) or radius < 0:
        raise ValueError('INVALID_TTC_INPUT')
    lower, upper = (-1.5-radius, -.95-radius), (2.8+radius, .95+radius)
    enter, leave = 0., horizon
    for p, v, lo, hi in zip(position, velocity, lower, upper):
        if abs(v) < 1e-6:
            if not lo <= p <= hi:
                return None
        else:
            a, b = (lo-p)/v, (hi-p)/v
            enter, leave = max(enter, min(a, b)), min(leave, max(a, b))
    return float(enter) if enter <= leave and leave >= 0 and enter <= horizon else None


def pedestrian_risk(track, ego, yaw, ego_velocity, yaw_rate, path, now, measurement_valid):
    unknown = dict(status='UNKNOWN', ttc_s=None, motion='UNKNOWN', path_conflict=None)
    if (not measurement_valid or not track.pedestrian or track.hits < 3 or track.uncertainty > .5
            or not 0 <= now-track.seen <= .5 or len(path) < 2
            or not all(math.isfinite(v) for p in path for v in p)
            or not all(math.isfinite(v) for v in (*ego, yaw, *ego_velocity, yaw_rate))
            or abs(yaw_rate) > .1):
        return unknown
    # The relative slab model is unsuitable for a bending ego trajectory.
    headings = [math.atan2(b[1]-a[1], b[0]-a[0]) for a, b in zip(path, path[1:]) if math.dist(a, b) > .01]
    if not headings or (math.hypot(*ego_velocity) > .5 and
                        any(abs(math.atan2(math.sin(h-yaw), math.cos(h-yaw))) > .15 for h in headings[:8])):
        return unknown
    c, s = math.cos(yaw), math.sin(yaw)
    age = now-track.seen
    predicted_x, predicted_y = track.x+track.vx*age, track.y+track.vy*age
    dx, dy = predicted_x-ego[0], predicted_y-ego[1]
    position = (c*dx+s*dy, -s*dx+c*dy)
    velocity = (c*track.vx+s*track.vy-ego_velocity[0], -s*track.vx+c*track.vy-ego_velocity[1])
    radius = track.radius+.5+track.uncertainty
    ttc = relative_ttc(position, velocity, radius)
    conflict = any(projection((predicted_x+track.vx*t, predicted_y+track.vy*t), path)[0] <= .95+radius
                   for t in np.arange(0., 6.01, .2))
    return dict(status='COLLISION_RISK' if conflict and ttc is not None else 'PATH_OCCUPIED' if conflict else 'CLEAR',
                ttc_s=ttc if conflict else None, path_conflict=bool(conflict),
                motion='STATIONARY' if math.hypot(track.vx, track.vy) < .25 else 'MOVING',
                relative_velocity_mps=list(velocity))


def fit_velocity(history):
    """Short-window map-position fit; uncertain motion never yields a valid speed."""
    if len(history) < 4:
        return dict(valid=False, reason='INSUFFICIENT_TRACK_HISTORY')
    values = np.asarray(history, dtype=float)
    if not np.isfinite(values).all() or np.any(np.diff(values[:, 0]) <= 0):
        return dict(valid=False, reason='INVALID_TRACK_HISTORY')
    times = values[:, 0]-values[-1, 0]
    span = times[-1]-times[0]
    if span < .3:
        return dict(valid=False, reason='TRACK_TIME_SPAN_TOO_SHORT')
    design = np.c_[times, np.ones(len(times))]
    coefficients, _, _, _ = np.linalg.lstsq(design, values[:, 1:3], rcond=None)
    residual = float(np.sqrt(np.mean(np.sum((design @ coefficients-values[:, 1:3])**2, axis=1))))
    velocity = coefficients[0]
    valid = residual <= .15 and np.linalg.norm(velocity) <= 5.
    return dict(valid=bool(valid), reason='OK' if valid else 'TRACK_MOTION_UNCERTAIN',
                map_velocity_mps=velocity.tolist(), residual_m=residual, span_s=float(span), samples=len(times))
