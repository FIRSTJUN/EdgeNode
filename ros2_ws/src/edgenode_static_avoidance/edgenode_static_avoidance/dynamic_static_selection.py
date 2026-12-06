"""Exact source-frame classification for Phase B candidate selection.

This module never removes a raw collision solid.  It only identifies which
raw footprint pieces may start a new static-avoidance plan in ABC mode.
"""
from dataclasses import dataclass
import json
import math

from shapely.geometry import Polygon

from edgenode_planning.sensor_readiness import READY, footprint_digest


@dataclass(frozen=True)
class _FrameRecord:
    source_stamp_ns: int
    obstacle_digest: str
    memberships: frozenset
    pieces: tuple
    received_steady_ns: int


@dataclass(frozen=True)
class _TrackingRecord:
    source_stamp_ns: int
    obstacle_digest: str
    high_body_digest: str | None
    static_memberships: tuple
    static_high_body_memberships: tuple
    received_steady_ns: int


class ExactStaticTargetSelector:
    """Pair C classifications to their immutable raw LiDAR frame identity."""

    def __init__(self, timeout_ns, sync_ns):
        if (
            type(timeout_ns) is not int
            or type(sync_ns) is not int
            or timeout_ns <= 0
            or sync_ns <= 0
            or sync_ns > timeout_ns
        ):
            raise ValueError('valid exact-classification timing limits required')
        self.timeout_ns = timeout_ns
        self.sync_ns = sync_ns
        self.frames = {}
        self.high_body_frames = {}
        self.tracking = {}
        self.last_reason = 'NO_EXACT_SOURCE_PAIR'
        self.last_source_stamp_ns = None
        self.last_static_piece_count = 0

    @staticmethod
    def _fresh_source(now_ns, source_ns, timeout_ns):
        return -50_000_000 <= now_ns - source_ns <= timeout_ns

    @staticmethod
    def _trim(records):
        while len(records) > 16:
            oldest = min(records, key=lambda identity: identity[0])
            del records[oldest]

    def receive_frame(self, payload, now_ns, steady_now_ns):
        try:
            if len(payload) > 262144:
                raise ValueError('oversized frame')
            envelope = json.loads(payload)
            status = envelope['status']
            points = envelope['points']
            objects = envelope['objects']
            if (
                envelope['schema_version'] != 1
                or envelope['frame_id'] != 'map'
                or status['state'] not in READY
                or type(status['source_stamp_ns']) is not int
                or status['source_stamp_ns'] <= 0
                or not self._fresh_source(
                    now_ns, status['source_stamp_ns'], self.timeout_ns)
                or not isinstance(points, list)
                or len(points) % 8
                or not isinstance(objects, list)
            ):
                raise ValueError('invalid source frame')
            source_ns = status['source_stamp_ns']
            digest = status['obstacle_digest']
            if (
                not isinstance(digest, str)
                or footprint_digest('map', source_ns, points) != digest
            ):
                raise ValueError('frame identity mismatch')

            pieces = []
            for start in range(0, len(points), 8):
                raw_piece = points[start:start + 8]
                if any(
                    not isinstance(point, (list, tuple))
                    or len(point) != 2
                    or not all(
                        isinstance(value, (int, float))
                        and not isinstance(value, bool)
                        and math.isfinite(value)
                        for value in point)
                    for point in raw_piece
                ):
                    raise ValueError('invalid raw footprint piece')
                shape = Polygon(raw_piece).convex_hull
                if (
                    shape.geom_type != 'Polygon'
                    or shape.is_empty
                    or not shape.is_valid
                    or shape.area <= 0.0
                ):
                    raise ValueError('invalid raw footprint polygon')
                pieces.append(shape)

            used = set()
            memberships = set()
            for obj in objects:
                indices = obj['footprint_indices']
                if (
                    not isinstance(indices, list)
                    or not indices
                    or any(
                        type(index) is not int
                        or index < 0
                        or index >= len(pieces)
                        or index in used
                        for index in indices)
                ):
                    raise ValueError('invalid object membership')
                key = tuple(sorted(indices))
                used.update(indices)
                memberships.add(key)
            if used != set(range(len(pieces))) or len(memberships) != len(objects):
                raise ValueError('incomplete object membership')

            identity = (source_ns, digest)
            self.frames[identity] = _FrameRecord(
                source_ns, digest, frozenset(memberships), tuple(pieces),
                steady_now_ns)
            self._trim(self.frames)
            return True
        except (KeyError, TypeError, ValueError, OverflowError, json.JSONDecodeError):
            return False

    def receive_high_body(self, payload, now_ns, steady_now_ns):
        try:
            if len(payload) > 262144:
                raise ValueError('oversized high-body frame')
            envelope = json.loads(payload)
            source_ns = envelope['source_stamp_ns']
            digest = envelope['observation_digest']
            points = envelope['points']
            objects = envelope['objects']
            if (
                envelope['schema_version'] != 1
                or envelope['frame_id'] != 'map'
                or type(source_ns) is not int
                or source_ns <= 0
                or not self._fresh_source(now_ns, source_ns, self.timeout_ns)
                or not isinstance(digest, str)
                or not isinstance(points, list)
                or len(points) % 8
                or not isinstance(objects, list)
                or footprint_digest('map', source_ns, points) != digest
            ):
                raise ValueError('invalid high-body source frame')

            pieces = []
            for start in range(0, len(points), 8):
                piece = points[start:start + 8]
                if any(
                    not isinstance(point, (list, tuple))
                    or len(point) != 2
                    or not all(
                        isinstance(value, (int, float))
                        and not isinstance(value, bool)
                        and math.isfinite(value)
                        for value in point)
                    for point in piece
                ):
                    raise ValueError('invalid high-body measured piece')
                shape = Polygon(piece).convex_hull
                if (
                    shape.geom_type != 'Polygon'
                    or shape.is_empty
                    or not shape.is_valid
                    or shape.area <= 0.0
                ):
                    raise ValueError('invalid high-body measured polygon')
                pieces.append(shape)

            used = set()
            memberships = set()
            for obj in objects:
                indices = obj['footprint_indices']
                if (
                    not isinstance(indices, list)
                    or not indices
                    or any(
                        type(index) is not int
                        or index < 0
                        or index >= len(pieces)
                        or index in used
                        for index in indices)
                ):
                    raise ValueError('invalid high-body membership')
                key = tuple(sorted(indices))
                used.update(indices)
                memberships.add(key)
            if used != set(range(len(pieces))) or len(memberships) != len(objects):
                raise ValueError('incomplete high-body membership')

            identity = (source_ns, digest)
            self.high_body_frames[identity] = _FrameRecord(
                source_ns, digest, frozenset(memberships), tuple(pieces),
                steady_now_ns)
            self._trim(self.high_body_frames)
            return True
        except (KeyError, TypeError, ValueError, OverflowError, json.JSONDecodeError):
            return False

    def receive_tracking(self, payload, now_ns, steady_now_ns):
        try:
            if len(payload) > 1048576:
                raise ValueError('oversized tracking result')
            result = json.loads(payload)
            source_ns = result['source_stamp_ns']
            digest = result['source_obstacle_digest']
            high_body_digest = result.get('source_high_body_digest')
            if (
                result['schema_version'] != 1
                or result['mode'] != 'C_LIDAR_TRACKING_ONLY'
                or result['ready'] is not True
                or result['reason']
                or type(source_ns) is not int
                or source_ns <= 0
                or not isinstance(digest, str)
                or len(digest) != 64
                or high_body_digest is not None
                and (
                    not isinstance(high_body_digest, str)
                    or len(high_body_digest) != 64
                )
                or not self._fresh_source(now_ns, source_ns, self.timeout_ns)
                or not isinstance(result['tracks'], list)
            ):
                raise ValueError('invalid tracking result')

            static_memberships = []
            static_high_body_memberships = []
            for track in result['tracks']:
                if not isinstance(track, dict):
                    raise ValueError('invalid track row')
                if (
                    track.get('motion') != 'STATIC'
                    or track.get('usable') is not True
                    or track.get('missed') is not False
                    or track.get('velocity_valid') is not True
                    or track.get('observed_ns') != source_ns
                    or track.get('state_source_ns') != source_ns
                ):
                    continue
                keys = track.get('source_object_keys')
                high_body_keys = track.get('source_high_body_keys', [])
                if (
                    not isinstance(keys, list)
                    or not isinstance(high_body_keys, list)
                    or not keys and not high_body_keys
                ):
                    raise ValueError('static track lacks exact source membership')
                for raw_key in keys:
                    if (
                        not isinstance(raw_key, list)
                        or not raw_key
                        or len(set(raw_key)) != len(raw_key)
                        or any(type(index) is not int or index < 0
                               for index in raw_key)
                    ):
                        raise ValueError('invalid source object key')
                    static_memberships.append(tuple(sorted(raw_key)))
                for raw_key in high_body_keys:
                    if (
                        high_body_digest is None
                        or not isinstance(raw_key, list)
                        or not raw_key
                        or len(set(raw_key)) != len(raw_key)
                        or any(type(index) is not int or index < 0
                               for index in raw_key)
                    ):
                        raise ValueError('invalid high-body source key')
                    static_high_body_memberships.append(
                        tuple(sorted(raw_key)))

            identity = (source_ns, digest)
            self.tracking[identity] = _TrackingRecord(
                source_ns, digest, high_body_digest,
                tuple(dict.fromkeys(static_memberships)),
                tuple(dict.fromkeys(static_high_body_memberships)),
                steady_now_ns)
            self._trim(self.tracking)
            return True
        except (KeyError, TypeError, ValueError, OverflowError, json.JSONDecodeError):
            return False

    def static_targets(
        self, now_ns, steady_now_ns, current_source_ns,
        current_obstacle_digest,
    ):
        """Return only confirmed-static pieces; raw collision input is separate."""
        self.last_source_stamp_ns = None
        self.last_static_piece_count = 0
        if (
            type(current_source_ns) is not int
            or current_source_ns <= 0
            or not isinstance(current_obstacle_digest, str)
        ):
            self.last_reason = 'INVALID_CURRENT_FRAME_IDENTITY'
            return ()
        candidates = []
        for identity in self.frames.keys() & self.tracking.keys():
            source_ns, _ = identity
            frame = self.frames[identity]
            tracking = self.tracking[identity]
            if (
                source_ns > current_source_ns
                or current_source_ns - source_ns > self.sync_ns
                or (
                    source_ns == current_source_ns
                    and identity[1] != current_obstacle_digest
                )
                or not self._fresh_source(now_ns, source_ns, self.timeout_ns)
                or not 0 <= steady_now_ns - frame.received_steady_ns <= self.timeout_ns
                or not 0 <= steady_now_ns - tracking.received_steady_ns <= self.timeout_ns
            ):
                continue
            candidates.append((source_ns, identity))
        if not candidates:
            self.last_reason = 'NO_EXACT_SOURCE_PAIR'
            return ()

        _, identity = max(candidates)
        frame = self.frames[identity]
        tracking = self.tracking[identity]
        selected = set()
        for membership in tracking.static_memberships:
            if membership not in frame.memberships:
                self.last_reason = 'TRACK_MEMBERSHIP_NOT_IN_SOURCE_FRAME'
                return ()
            selected.update(membership)
        high_body_frame = None
        selected_high_body = set()
        if tracking.static_high_body_memberships:
            high_identity = (
                tracking.source_stamp_ns, tracking.high_body_digest)
            high_body_frame = self.high_body_frames.get(high_identity)
            if (
                high_body_frame is None
                or not 0 <= steady_now_ns - high_body_frame.received_steady_ns
                <= self.timeout_ns
            ):
                if not selected:
                    self.last_reason = 'HIGH_BODY_SOURCE_FRAME_UNAVAILABLE'
                    return ()
                high_body_frame = None
            else:
                for membership in tracking.static_high_body_memberships:
                    if membership not in high_body_frame.memberships:
                        self.last_reason = 'HIGH_BODY_MEMBERSHIP_NOT_IN_SOURCE_FRAME'
                        return ()
                    selected_high_body.update(membership)
        self.last_source_stamp_ns = frame.source_stamp_ns
        if not selected and not selected_high_body:
            self.last_reason = 'NO_CONFIRMED_STATIC_TARGET'
            return ()
        self.last_reason = ''
        self.last_static_piece_count = len(selected) + len(selected_high_body)
        targets = [frame.pieces[index] for index in sorted(selected)]
        if high_body_frame is not None:
            targets.extend(
                high_body_frame.pieces[index]
                for index in sorted(selected_high_body))
        return tuple(targets)
