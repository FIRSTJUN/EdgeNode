"""Strict PointCloud2 layout and rigid-transform checks; no mounting offsets."""
import math
import numpy as np


def canonical_frame(frame):
    if not isinstance(frame, str) or not frame or any(c.isspace() for c in frame):
        raise ValueError('INVALID_FRAME_ID')
    normalized = frame.lstrip('/')
    if not normalized or '//' in normalized or normalized.endswith('/'):
        raise ValueError('INVALID_FRAME_ID')
    return normalized


def transform_matrix(transform, target, source):
    if (canonical_frame(transform.header.frame_id) != canonical_frame(target)
            or canonical_frame(transform.child_frame_id) != canonical_frame(source)):
        raise ValueError('TF_FRAME_MISMATCH')
    t, q = transform.transform.translation, transform.transform.rotation
    translation = np.array([t.x, t.y, t.z], dtype=float)
    quaternion = np.array([q.x, q.y, q.z, q.w], dtype=float)
    norm = float(np.linalg.norm(quaternion))
    if not np.isfinite(translation).all() or not np.isfinite(quaternion).all() or abs(norm-1.) > .001:
        raise ValueError('INVALID_TF_GEOMETRY')
    x, y, z, w = quaternion/norm
    rotation = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                         [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                         [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    matrix = np.eye(4)
    matrix[:3, :3], matrix[:3, 3] = rotation, translation
    return matrix


def validate_cloud(msg, budget=120000):
    if msg.width <= 0 or msg.height <= 0:
        raise ValueError('EMPTY_CLOUD')
    if msg.width*msg.height > budget:
        raise ValueError('POINT_BUDGET_EXCEEDED')
    if (msg.point_step < 12 or msg.row_step < msg.width*msg.point_step
            or len(msg.data) != msg.row_step*msg.height):
        raise ValueError('INVALID_CLOUD_LAYOUT')
    fields = {}
    for field in msg.fields:
        if field.name in fields:
            raise ValueError('DUPLICATE_POINT_FIELD')
        fields[field.name] = field
    occupied = set()
    for name in ('x', 'y', 'z'):
        field = fields.get(name)
        if field is None or field.datatype not in (7, 8) or field.count != 1:
            raise ValueError('INVALID_XYZ_FIELDS')
        size = 4 if field.datatype == 7 else 8
        indexes = set(range(field.offset, field.offset+size))
        if field.offset < 0 or field.offset+size > msg.point_step or occupied & indexes:
            raise ValueError('INVALID_XYZ_OFFSETS')
        occupied |= indexes


def rigid_points(points, matrix):
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    p = p[np.isfinite(p).all(axis=1)]
    if not len(p):
        raise ValueError('NO_FINITE_POINTS')
    q = p @ matrix[:3, :3].T + matrix[:3, 3]
    if not np.isfinite(q).all():
        raise ValueError('NONFINITE_TRANSFORMED_POINTS')
    return p, q
