"""Explicit, ROS-independent recovery on one verified directed route occurrence.

Normal monotonic progression is deliberately unchanged. Recovery never replans,
selects a different link or guesses which occurrence of a repeated link is intended.
"""
import math

from edgenode_planning.local_path_planner import LocalPathPlanner


class ProgressRecoveryError(ValueError):
    """A rejected recovery must leave the caller's progress untouched."""


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def angle_error(a, b):
    return abs(math.degrees(math.atan2(math.sin(a-b), math.cos(a-b))))


def recover_progress(route, links_by_id, matched_link_id, pose, *, max_heading_deg=80.0,
                     horizon_m=20.0, resample_spacing_m=2.0, search_back=3, search_forward=10):
    """Validate a candidate and its next local extraction before returning state.

    Distances are hard-bounded to 2 m. Heading cannot exceed 80 degrees or the
    caller's stricter existing matching limit. Returned index/arc are a pair in
    original global geometry, never indices in the resampled local Path.
    """
    if len(pose) != 3 or not all(finite(value) for value in pose):
        raise ProgressRecoveryError('INVALID_POSE')
    if not finite(max_heading_deg) or not 0 < max_heading_deg <= 80:
        raise ProgressRecoveryError('INVALID_HEADING_LIMIT')
    if not isinstance(route, dict) or not isinstance(route.get('points'), list):
        raise ProgressRecoveryError('NO_GLOBAL_ROUTE')
    link_ids, points = route.get('link_ids'), route['points']
    if not isinstance(link_ids, (list, tuple)) or matched_link_id not in link_ids:
        raise ProgressRecoveryError('MATCHED_LINK_NOT_IN_ROUTE')
    if link_ids.count(matched_link_id) != 1:
        raise ProgressRecoveryError('AMBIGUOUS_REPEATED_LINK')
    # Reproduce Dijkstra's point concatenation and retain segment ownership.
    # Do not use a spatially nearby segment from a different return/crossing leg.
    built, owners = [], []
    for link_id in link_ids:
        link = links_by_id.get(link_id)
        geometry = link.get('points') if isinstance(link, dict) else None
        if not isinstance(geometry, (list, tuple)) or len(geometry) < 2:
            raise ProgressRecoveryError('INVALID_LINK_GEOMETRY')
        for i, point in enumerate(geometry):
            if not isinstance(point, (list, tuple)) or len(point) != 3 or not all(finite(v) for v in point):
                raise ProgressRecoveryError('INVALID_LINK_GEOMETRY')
            point = list(point)
            if built and i == 0 and math.dist(built[-1][:2], point[:2]) > 1e-6:
                raise ProgressRecoveryError('DISCONNECTED_ROUTE_GEOMETRY')
            if not built or point != built[-1]:
                if built:
                    owners.append(link_id)
                built.append(point)
    if built != points:
        raise ProgressRecoveryError('ROUTE_GEOMETRY_MISMATCH')
    x, y, yaw = pose
    candidates, arc, nearby = [], 0.0, False
    for i, (a, b, owner) in enumerate(zip(points, points[1:], owners)):
        dx, dy = b[0]-a[0], b[1]-a[1]
        length = math.hypot(dx, dy)
        if not finite(length):
            raise ProgressRecoveryError('INVALID_ROUTE_LENGTH')
        segment_arc = arc
        arc += length
        if length <= 1e-9:
            continue
        if owner == matched_link_id:
            ux, uy = dx/length, dy/length
            along = max(0.0, min(length, (x-a[0])*ux+(y-a[1])*uy))
            distance = math.hypot(x-a[0]-along*ux, y-a[1]-along*uy)
            heading = angle_error(math.atan2(dy, dx), yaw)
            nearby = nearby or distance <= 2.0
            if distance <= 2.0 and heading <= max_heading_deg:
                candidates.append((distance, segment_arc+along, i, heading))
    if not candidates:
        raise ProgressRecoveryError('PATH_DIRECTION_MISMATCH' if nearby else 'PATH_TOO_FAR')
    candidates.sort()
    distance, selected_arc, index, heading = candidates[0]
    # Equal-distance nonadjacent occurrences inside one unusual self-crossing link
    # are also ambiguous; adjacent shared-vertex ties describe the same arc.
    if any(abs(other[0]-distance) <= 1e-6 and abs(other[1]-selected_arc) > 1e-6
           for other in candidates[1:]):
        raise ProgressRecoveryError('AMBIGUOUS_PROJECTION')
    local = LocalPathPlanner().extract(points, x, y, horizon_m=horizon_m,
        previous_index=index, previous_arc_m=selected_arc, search_back=search_back,
        search_forward=search_forward, resample_spacing_m=resample_spacing_m)
    if local is None or len(local['points']) < 2:
        raise ProgressRecoveryError('RECOVERED_LOCAL_PATH_UNUSABLE')
    if abs(local['progress_arc_m']-selected_arc) > 1e-6:
        raise ProgressRecoveryError('RECOVERED_PROGRESS_AMBIGUOUS')
    if (local['nearest_distance_m'] > 2.0
            or math.dist(local['points'][0][:2], (x, y)) > 2.0):
        raise ProgressRecoveryError('RECOVERED_LOCAL_PATH_TOO_FAR')
    a = local['points'][0]
    b = next((p for p in local['points'][1:] if math.dist(a[:2], p[:2]) > 1e-9), None)
    if b is None or angle_error(math.atan2(b[1]-a[1], b[0]-a[0]), yaw) > max_heading_deg:
        raise ProgressRecoveryError('RECOVERED_LOCAL_DIRECTION_MISMATCH')
    return {'index': local['nearest_index'], 'arc_m': local['progress_arc_m'],
            'distance_m': local['nearest_distance_m'], 'heading_error_deg': heading,
            'matched_link_id': matched_link_id, 'local_points': local['points']}
