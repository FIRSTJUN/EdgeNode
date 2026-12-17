"""Project camera persons onto the currently selected driving path."""

import math

from .person_risk_zone import INNER_HALF_WIDTH, OUTER_HALF_WIDTH


def _project(points, query):
    station = 0.0
    best = None
    for first, second in zip(points, points[1:]):
        dx, dy = second[0] - first[0], second[1] - first[1]
        length = math.hypot(dx, dy)
        if length <= 1e-9:
            continue
        fraction = max(0.0, min(1.0,
            ((query[0]-first[0])*dx + (query[1]-first[1])*dy) / length**2))
        nearest = (first[0] + fraction*dx, first[1] + fraction*dy)
        offset = (query[0]-nearest[0], query[1]-nearest[1])
        distance2 = offset[0]**2 + offset[1]**2
        lateral = (dx*offset[1] - dy*offset[0]) / length
        candidate = (distance2, station + fraction*length, lateral,
                     (dx/length, dy/length), nearest)
        if best is None or candidate[:2] < best[:2]:
            best = candidate
        station += length
    return best


def world_position(pose, forward_m, image_lateral_m):
    """Convert original image convention (negative=left) to ENU vehicle left."""
    left_m = -image_lateral_m
    cosine, sine = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0] + cosine*forward_m - sine*left_m,
            pose[1] + sine*forward_m + cosine*left_m)


class PersonPathRiskTracker:
    def __init__(self):
        self.previous = None

    def reset(self):
        self.previous = None

    def evaluate(self, candidates, path, pose, speed_kmh, stamp_ns):
        if (len(path) < 2 or not all(math.isfinite(value) for value in pose)
                or not isinstance(stamp_ns, int) or stamp_ns <= 0):
            return None
        ego = _project(path, pose[:2])
        if ego is None:
            return None
        rows = []
        for candidate in candidates:
            distance = candidate['distance_m']
            lateral = candidate['image_lateral_m']
            if not all(math.isfinite(value) for value in (distance, lateral)):
                continue
            world = world_position(pose, distance, lateral)
            projected = _project(path, world)
            if projected is None:
                continue
            _, person_station, path_lateral, tangent, nearest = projected
            rows.append({
                **candidate,
                'world_xy': world,
                'path_along_m': person_station - ego[1],
                'path_lateral_m': path_lateral,
                'path_nearest_xy': nearest,
                'path_tangent_xy': tangent,
            })
        if not rows:
            return None

        # Track the most path-relevant person; all other people remain
        # conservatively direction-unknown for this frame.
        primary = min(rows, key=lambda row: (
            abs(row['path_lateral_m']) > INNER_HALF_WIDTH,
            abs(row['path_lateral_m']), row['distance_m']))
        lateral_velocity = None
        direction = 'UNKNOWN'
        if self.previous is not None:
            previous_stamp, previous_world, previous_lateral = self.previous
            dt = (stamp_ns - previous_stamp) / 1e9
            displacement = math.dist(primary['world_xy'], previous_world)
            if 0 < dt <= 0.5 and displacement <= 1.0 + 4.0*dt:
                lateral_velocity = (
                    primary['path_lateral_m'] - previous_lateral) / dt
                if abs(lateral_velocity) < 0.15:
                    direction = 'STATIONARY_OR_ALONG'
                elif primary['path_lateral_m'] * lateral_velocity < 0:
                    direction = 'TOWARD_PATH'
                else:
                    direction = 'AWAY_FROM_PATH'
        self.previous = (stamp_ns, primary['world_xy'],
                         primary['path_lateral_m'])

        speed_mps = max(0.5, speed_kmh / 3.6)
        any_collision = False
        for row in rows:
            is_primary = row is primary
            row_direction = direction if is_primary else 'UNKNOWN'
            velocity = lateral_velocity if is_primary else None
            along = row['path_along_m']
            lateral = row['path_lateral_m']
            ahead = -1.0 <= along <= max(row['distance_m'] + 8.0, 10.0)
            predicted_lateral = lateral
            if velocity is not None:
                arrival = min(5.0, max(0.0, along / speed_mps))
                predicted_lateral += velocity * arrival
            collision = ahead and (
                abs(lateral) <= INNER_HALF_WIDTH
                or (abs(lateral) <= OUTER_HALF_WIDTH
                    and row_direction != 'AWAY_FROM_PATH')
                or (row_direction == 'TOWARD_PATH'
                    and abs(predicted_lateral) <= INNER_HALF_WIDTH))
            row.update(direction=row_direction,
                       path_lateral_velocity_mps=velocity,
                       predicted_path_lateral_m=predicted_lateral,
                       collision_risk=collision)
            any_collision = any_collision or collision
        hazardous = min(rows, key=lambda row: (
            not row['collision_risk'],
            min(row['distance_m'], max(0.1, row['path_along_m'])),
            abs(row['path_lateral_m']), row['distance_m']))
        hazardous['any_collision_risk'] = any_collision
        hazardous['person_count'] = len(rows)
        return hazardous
