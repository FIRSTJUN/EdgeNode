"""Atomic, leased extension input. All speeds are km/h; geometry is map XYZ."""
import hashlib
import json
import math


def path_id(points):
    return hashlib.sha256(json.dumps([[float(v) for v in p] for p in points],
                                    separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def current(packet, now, received, monotonic_s):
    return (isinstance(packet, dict) and finite(now) and finite(received)
            and 0 <= monotonic_s - received <= .5
            and all(finite(packet.get(k)) for k in ('stamp_s', 'valid_until_s'))
            and 0 < packet['stamp_s'] <= now <= packet['valid_until_s'] <= packet['stamp_s'] + .5)


def select_input(packet, *, now, received, monotonic_s, normal_points, normal_speed, owner_valid):
    """Selection may only reduce main's speed. Invalid enabled input means stop."""
    try:
        if not owner_valid or not current(packet, now, received, monotonic_s):
            raise ValueError('SELECTION_STALE_OR_OWNER_INVALID')
        if packet.get('frame_id') != 'map' or packet.get('normal_path_hash') != path_id(normal_points):
            raise ValueError('REFERENCE_CHANGED')
        speed = packet['target_speed_kmh']
        points = packet['points_xyz']
        if not finite(speed) or speed < 0 or not finite(normal_speed):
            raise ValueError('SPEED_INVALID')
        if not isinstance(points, list) or not 2 <= len(points) <= 10000:
            raise ValueError('PATH_INVALID')
        if any(not isinstance(p, (list, tuple)) or len(p) != 3 or not all(finite(v) for v in p) for p in points):
            raise ValueError('PATH_INVALID')
        if packet.get('path_hash') != path_id(points):
            raise ValueError('PATH_HASH_INVALID')
        return points, min(normal_speed, speed), 'SELECTED'
    except (ValueError, KeyError, TypeError, OverflowError) as exc:
        return normal_points, 0., str(exc)
