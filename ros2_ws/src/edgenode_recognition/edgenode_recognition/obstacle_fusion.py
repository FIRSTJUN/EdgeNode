"""Ground removal, spatial grouping, and one-to-one camera association."""
import math

import numpy as np
from scipy import ndimage


def clusters(points):
    points = points[np.isfinite(points).all(axis=1)]
    x, y, z = points.T
    points = points[(x > 2.7) & (x < 30) & (np.abs(y) < 10) & (z > -1) & (z < 4)]
    low = points[points[:, 2] < .35]
    if len(low) < 30:
        raise ValueError('insufficient ground returns')
    sample = low[::max(1, len(low)//500)]
    rng = np.random.default_rng(0)
    best = None
    best_count = 0
    for _ in range(45):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        normal = np.cross(b-a, c-a)
        if abs(normal[2]) < .1:
            continue
        slope = -normal[:2]/normal[2]
        if np.linalg.norm(slope) > .20:
            continue
        offset = a[2]-a[:2]@slope
        count = np.count_nonzero(np.abs(sample[:, 2]-sample[:, :2]@slope-offset)<.10)
        if abs(offset) < .65 and count > best_count:
            best = slope, offset
            best_count = count
    if best is None or best_count < max(20, len(sample)//4):
        raise ValueError('road plane not resolved')
    slope, offset = best
    points = points[points[:, 2]-points[:, :2]@slope-offset > .19]
    cells = np.floor((points[:, :2]+[0, 10])/.30).astype(int)
    grid = np.zeros((101, 68), dtype=bool)
    grid[cells[:, 0], cells[:, 1]] = True
    labels, count = ndimage.label(ndimage.binary_dilation(grid, iterations=1), structure=np.ones((3,3)))
    point_labels = labels[cells[:, 0], cells[:, 1]]
    return [group for i in range(1, count+1) if len(group := points[point_labels==i]) >= 4]


def project(points, camera_position, pitch, intrinsic):
    x, y, z = (points-camera_position).T
    pitch = math.radians(pitch)
    forward = math.cos(pitch)*x-math.sin(pitch)*z
    down = -math.sin(pitch)*x-math.cos(pitch)*z
    valid = forward > .1
    fx, fy, cx, cy = intrinsic
    return np.column_stack((cx-fx*y[valid]/forward[valid], cy+fy*down[valid]/forward[valid]))


def is_ego_hood(detection, image_size):
    """Discard the Sonata hood misclassified as a full-width external car."""
    x1, y1, x2, y2 = detection['box']
    width, height = image_size
    return (detection['label'] == 'car' and x2 - x1 >= .9 * width
            and y1 >= .55 * height and y2 >= .98 * height)


def associate(detections, groups, projection):
    """Retain unmatched LiDAR clusters and unmatched image boxes."""
    by_group = [[] for _ in groups]
    by_detection = [[] for _ in detections]
    for group_index, pixels in enumerate(projection):
        if len(pixels) < 4:
            continue
        lo, hi = np.percentile(pixels, [5, 95], axis=0)
        extent = np.maximum(hi - lo, 0.)
        for detection_index, detection in enumerate(detections):
            x1, y1, x2, y2 = detection['box']
            box_lo, box_hi = np.array([x1, y1]), np.array([x2, y2])
            inside = np.all((pixels >= box_lo) & (pixels <= box_hi), axis=1)
            support = float(inside.mean())
            intersection = np.maximum(np.minimum(hi, box_hi) - np.maximum(lo, box_lo), 0.)
            coverage = float(intersection.prod() / (box_hi - box_lo).prod())
            if inside.sum() < 4 or support < .30 or coverage < .08:
                continue
            union = extent.prod() + (box_hi - box_lo).prod() - intersection.prod()
            score = float(support * intersection.prod() / union)
            by_group[group_index].append((score, detection_index, support))
            by_detection[detection_index].append((score, group_index, support))

    def unique_best(options):
        if not options:
            return None
        ranked = sorted(options, reverse=True)
        if len(ranked) > 1 and ranked[1][0] >= .8 * ranked[0][0]:
            return None
        return ranked[0]

    matched = {}
    for group_index, options in enumerate(by_group):
        best = unique_best(options)
        if best is None:
            continue
        _, detection_index, support = best
        detection_best = unique_best(by_detection[detection_index])
        if detection_best is not None and detection_best[1] == group_index:
            matched[group_index] = (detection_index, support)
    used = {detection_index for detection_index, _ in matched.values()}
    rows = []
    for gi, points in enumerate(groups):
        lo, hi = points.min(axis=0), points.max(axis=0)
        center = (lo+hi)/2
        match = matched.get(gi)
        det = detections[match[0]] if match else {}
        rows.append(dict(label=det.get('label','unknown'), confidence=det.get('confidence'),
                         box=det.get('box'), range_m=float(np.linalg.norm(points[:,:2],axis=1).min()),
                         position_m=center.tolist(),
                         agreement='matched' if match else 'lidar_only',
                         projection_support=match[1] if match else None, lidar_points=len(points)))
    for di, det in enumerate(detections):
        if di not in used:
            rows.append(dict(det,range_m=None,position_m=None,agreement='camera_only'))
    return rows
