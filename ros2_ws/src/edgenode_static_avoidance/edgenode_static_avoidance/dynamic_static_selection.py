"""Exact source-frame classification for Phase B candidate selection.

This module never removes a raw collision solid.  It only identifies which
raw footprint pieces may start a new static-avoidance plan in ABC mode.
"""
from dataclasses import dataclass
import json
import math

from shapely.geometry import GeometryCollection, Polygon

from edgenode_planning.sensor_readiness import READY, footprint_digest


class MovingEvidence:
    """Require sustained translation before giving up a static approach."""

    def __init__(self):
        self.history = {}
        self.fixed_surface = set()

    def update(self, payload):
        source = payload['source_stamp_ns']
        session = payload.get('tracker_session_id')
        current, confirmed = {}, set()
        self.fixed_surface = set()
        for row in payload.get('tracks', ()):
            if row.get('observed_ns') != source or row.get('missed'):
                continue
            key = session, row['id']
            surface = row.get('observed_surface_center_xy')
            heading = (row.get('lane') or {}).get('link_heading')
            if not surface or heading is None:
                continue
            angle = math.radians(heading)
            axis = math.cos(angle), math.sin(angle)
            position = row['center_xy']
            moving = row.get('motion') == 'MOVING' and row.get('usable')
            samples = self.history.get(key, [])
            if samples and not 0 <= source - samples[-1][0] <= 350_000_000:
                samples = []
            samples.append((source, position, surface, moving))
            while len(samples) > 1 and source - samples[1][0] >= 600_000_000:
                samples.pop(0)
            current[key] = samples
            if source - samples[0][0] < 600_000_000:
                continue
            # A different visible corner can move the fitted car centre
            # sideways. Compare the measured LiDAR surface along the lane.
            along = [x*axis[0] + y*axis[1] for _, _, (x, y), _ in samples]
            if (max(along) - min(along) <= .45
                    and math.dist(samples[0][2], surface) <= .45):
                self.fixed_surface.add(row['id'])
                continue
            shift = along[-1] - along[0]
            fitted = sum((a-b)*t for a, b, t in zip(position, samples[0][1], axis))
            if (all(item[3] for item in samples) and abs(shift) > .45
                    and abs(fitted) > .45 and shift*fitted > 0):
                confirmed.add(row['id'])
        self.history = current
        return confirmed


@dataclass(frozen=True)
class _FrameRecord:
    source_stamp_ns: int
    obstacle_digest: str
    memberships: frozenset
    pieces: tuple
    conservative_occupancies: tuple
    received_steady_ns: int


@dataclass(frozen=True)
class _StaticTrackRecord:
    identifier: int
    memberships: tuple
    high_body_memberships: tuple


@dataclass(frozen=True)
class _TrackingRecord:
    source_stamp_ns: int
    obstacle_digest: str
    high_body_digest: str | None
    tracker_session_id: str
    static_tracks: tuple
    pending_tracks: tuple
    retained_static_identifiers: tuple
    pending_identifiers: tuple
    moving_identifiers: tuple
    nonstatic_identifiers: tuple
    received_steady_ns: int


@dataclass(frozen=True)
class _OccupancyMemory:
    source_stamp_ns: int
    shape: Polygon


@dataclass(frozen=True)
class StaticTarget:
    """One C-confirmed object with measured and conservative geometry."""

    identifier: int
    observed_shapes: tuple
    occupancy_shapes: tuple
    source_stamp_ns: int
    obstacle_digest: str
    high_body_digest: str | None
    memberships: tuple
    high_body_memberships: tuple
    tracker_session_id: str = ''

    @property
    def identity(self):
        return self.tracker_session_id, self.identifier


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
        self._occupancy_memory = {}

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
            memberships = []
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
                memberships.append(key)
            if (
                used != set(range(len(pieces)))
                or len(set(memberships)) != len(objects)
            ):
                raise ValueError('incomplete object membership')

            identity = (source_ns, digest)
            self.frames[identity] = _FrameRecord(
                source_ns, digest, frozenset(memberships), tuple(pieces), (),
                steady_now_ns)
            self._trim(self.frames)
            return True
        except (KeyError, TypeError, ValueError, OverflowError, json.JSONDecodeError):
            return False

    def receive_high_body(
        self, payload, now_ns, steady_now_ns,
        conservative_occupancies,
    ):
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
            memberships = []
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
                memberships.append(key)
            if (
                used != set(range(len(pieces)))
                or len(set(memberships)) != len(objects)
                or not isinstance(conservative_occupancies, (list, tuple))
                or len(conservative_occupancies) != len(objects)
                or any(
                    not isinstance(shape, Polygon)
                    or shape.is_empty
                    or not shape.is_valid
                    or shape.area <= 0.0
                    for shape in conservative_occupancies
                )
            ):
                raise ValueError('incomplete high-body membership')

            identity = (source_ns, digest)
            self.high_body_frames[identity] = _FrameRecord(
                source_ns, digest, frozenset(memberships), tuple(pieces),
                tuple(zip(memberships, conservative_occupancies)),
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
            tracker_session_id = result.get('tracker_session_id', '')
            if (
                result['schema_version'] != 1
                or result['mode'] != 'C_LIDAR_TRACKING_ONLY'
                or result['ready'] is not True
                or result['reason']
                or type(source_ns) is not int
                or source_ns <= 0
                or not isinstance(digest, str)
                or len(digest) != 64
                or not isinstance(tracker_session_id, str)
                or len(tracker_session_id) > 128
                or high_body_digest is not None
                and (
                    not isinstance(high_body_digest, str)
                    or len(high_body_digest) != 64
                )
                or not self._fresh_source(now_ns, source_ns, self.timeout_ns)
                or not isinstance(result['tracks'], list)
            ):
                raise ValueError('invalid tracking result')

            static_tracks = []
            pending_tracks = []
            retained_static_identifiers = set()
            pending_identifiers = set()
            moving_identifiers = set()
            claimed_memberships = set()
            claimed_high_body_memberships = set()
            claimed_identifiers = set()
            nonstatic_identifiers = set()
            for track in result['tracks']:
                if not isinstance(track, dict):
                    raise ValueError('invalid track row')
                identifier = track.get('id')
                current_observation = (
                    type(identifier) is int
                    and identifier > 0
                    and track.get('missed') is False
                    and track.get('observed_ns') == source_ns
                    and track.get('state_source_ns') == source_ns
                )
                retained_unknown = (
                    type(identifier) is int
                    and identifier > 0
                    and track.get('motion') == 'UNKNOWN'
                    and track.get('missed') is True
                    and track.get('state_source_ns') == source_ns
                    and type(track.get('observed_ns')) is int
                    and track['observed_ns'] < source_ns
                    and type(track.get('expires_ns')) is int
                    and source_ns <= track['expires_ns']
                )
                retained_static = (
                    type(identifier) is int
                    and identifier > 0
                    and track.get('motion') == 'STATIC'
                    and track.get('missed') is True
                    and track.get('state_source_ns') == source_ns
                    and type(track.get('observed_ns')) is int
                    and track['observed_ns'] < source_ns
                    and type(track.get('expires_ns')) is int
                    and source_ns <= track['expires_ns']
                    and isinstance(track.get('lane'), dict)
                    and isinstance(track['lane'].get('link_id'), str)
                    and bool(track['lane']['link_id'])
                )
                high_body_keys = track.get('source_high_body_keys', [])
                if (
                    current_observation
                    and high_body_keys
                    and not self._remember_exact_high_body(
                        tracker_session_id, identifier, source_ns,
                        high_body_digest, high_body_keys)
                ):
                    raise ValueError('invalid exact high-body occupancy')
                if retained_static:
                    retained_static_identifiers.add(identifier)
                pending_track = (
                    (current_observation or retained_unknown)
                    and track.get('motion') == 'UNKNOWN'
                    and isinstance(track.get('lane'), dict)
                    and isinstance(track['lane'].get('link_id'), str)
                    and track['lane']['link_id']
                    and (
                        isinstance(track.get('source_object_keys'), list)
                        and bool(track['source_object_keys'])
                        or isinstance(track.get('source_high_body_keys'), list)
                        and bool(track['source_high_body_keys'])
                    )
                )
                if pending_track:
                    memberships = self._parse_memberships(
                        track.get('source_object_keys'))
                    high_memberships = self._parse_memberships(
                        track.get('source_high_body_keys', []))
                    if (
                        memberships is None
                        or high_memberships is None
                        or not memberships and not high_memberships
                        or any(key in claimed_memberships
                               for key in memberships)
                        or any(key in claimed_high_body_memberships
                               for key in high_memberships)
                    ):
                        raise ValueError('invalid pending source membership')
                    claimed_memberships.update(memberships)
                    claimed_high_body_memberships.update(high_memberships)
                    pending_tracks.append(_StaticTrackRecord(
                        identifier, memberships, high_memberships))
                    pending_identifiers.add(identifier)
                if (
                    current_observation
                    and track.get('motion') == 'MOVING'
                    and track.get('usable') is True
                    and track.get('velocity_valid') is True
                ):
                    moving_identifiers.add(identifier)
                if (
                    current_observation
                    and track.get('motion') == 'MOVING'
                ):
                    nonstatic_identifiers.add(identifier)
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
                    type(identifier) is not int
                    or identifier <= 0
                    or identifier in claimed_identifiers
                    or not isinstance(keys, list)
                    or not isinstance(high_body_keys, list)
                    or not keys and not high_body_keys
                ):
                    raise ValueError('static track lacks exact source membership')
                memberships = []
                for raw_key in keys:
                    if (
                        not isinstance(raw_key, list)
                        or not raw_key
                        or len(set(raw_key)) != len(raw_key)
                        or any(type(index) is not int or index < 0
                               for index in raw_key)
                    ):
                        raise ValueError('invalid source object key')
                    membership = tuple(sorted(raw_key))
                    if membership in claimed_memberships:
                        raise ValueError('raw membership has multiple owners')
                    claimed_memberships.add(membership)
                    memberships.append(membership)
                high_body_memberships = []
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
                    membership = tuple(sorted(raw_key))
                    if membership in claimed_high_body_memberships:
                        raise ValueError('high-body membership has multiple owners')
                    claimed_high_body_memberships.add(membership)
                    high_body_memberships.append(membership)
                claimed_identifiers.add(identifier)
                static_tracks.append(_StaticTrackRecord(
                    identifier, tuple(memberships),
                    tuple(high_body_memberships)))

            identity = (source_ns, digest)
            self.tracking[identity] = _TrackingRecord(
                source_ns, digest, high_body_digest,
                tracker_session_id, tuple(static_tracks),
                tuple(pending_tracks),
                tuple(sorted(retained_static_identifiers)),
                tuple(sorted(pending_identifiers)),
                tuple(sorted(moving_identifiers)),
                tuple(sorted(nonstatic_identifiers)), steady_now_ns)
            self._trim(self.tracking)
            return True
        except (KeyError, TypeError, ValueError, OverflowError, json.JSONDecodeError):
            return False

    def classification_pending(
        self, now_ns, steady_now_ns, current_source_ns,
        current_obstacle_digest,
    ):
        """Report a recent lane-matched C track still proving motion."""
        return self.classification_state(
            now_ns, steady_now_ns, current_source_ns,
            current_obstacle_digest) == 'PENDING'

    def pending_identity(
        self, now_ns, steady_now_ns, current_source_ns,
        current_obstacle_digest,
    ):
        """Return one unambiguous C identity while its motion proof is pending."""
        if (
            type(current_source_ns) is not int
            or current_source_ns <= 0
            or not isinstance(current_obstacle_digest, str)
        ):
            return None
        candidates = []
        for (source_ns, digest), tracking in self.tracking.items():
            if (
                source_ns > current_source_ns
                or current_source_ns - source_ns > self.timeout_ns
                or source_ns == current_source_ns
                and digest != current_obstacle_digest
                or not self._fresh_source(now_ns, source_ns, self.timeout_ns)
                or not 0 <= steady_now_ns - tracking.received_steady_ns
                <= self.timeout_ns
                or len(tracking.pending_identifiers) != 1
            ):
                continue
            candidates.append((source_ns, tracking))
        if not candidates:
            return None
        tracking = max(candidates, key=lambda row: row[0])[1]
        return tracking.tracker_session_id, tracking.pending_identifiers[0]

    def pending_target(
        self, now_ns, steady_now_ns, current_source_ns,
        current_obstacle_digest,
    ):
        """Return exact geometry for precomputation, never STATIC authority."""
        if (
            type(current_source_ns) is not int
            or current_source_ns <= 0
            or not isinstance(current_obstacle_digest, str)
        ):
            return None
        candidates = []
        for identity in self.frames.keys() & self.tracking.keys():
            source_ns, digest = identity
            frame = self.frames[identity]
            tracking = self.tracking[identity]
            if (
                source_ns > current_source_ns
                or current_source_ns - source_ns > self.sync_ns
                or source_ns == current_source_ns
                and digest != current_obstacle_digest
                or not self._fresh_source(now_ns, source_ns, self.timeout_ns)
                or not 0 <= steady_now_ns - frame.received_steady_ns
                <= self.timeout_ns
                or not 0 <= steady_now_ns - tracking.received_steady_ns
                <= self.timeout_ns
                or len(tracking.pending_tracks) != 1
            ):
                continue
            candidates.append((source_ns, identity))
        if not candidates:
            return None
        _, identity = max(candidates)
        frame = self.frames[identity]
        tracking = self.tracking[identity]
        track = tracking.pending_tracks[0]
        observed = []
        occupancy = []
        for membership in track.memberships:
            if membership not in frame.memberships:
                return None
            shapes = [frame.pieces[index] for index in membership]
            observed.extend(shapes)
            occupancy.extend(shapes)
        high_body_frame = self.high_body_frames.get((
            tracking.source_stamp_ns, tracking.high_body_digest))
        if high_body_frame is not None:
            for membership in track.high_body_memberships:
                if membership not in high_body_frame.memberships:
                    return None
                observed.extend(
                    high_body_frame.pieces[index] for index in membership)
        memory = self._occupancy_memory.get((
            tracking.tracker_session_id, track.identifier))
        if memory is not None:
            occupancy.append(memory.shape)
        if not observed or not occupancy:
            return None
        return StaticTarget(
            track.identifier, tuple(observed), tuple(occupancy),
            frame.source_stamp_ns, frame.obstacle_digest,
            tracking.high_body_digest, track.memberships,
            track.high_body_memberships, tracking.tracker_session_id)

    def classification_state(
        self, now_ns, steady_now_ns, current_source_ns,
        current_obstacle_digest,
    ):
        """Keep approach ownership through bounded frame-arrival skew."""
        if (
            type(current_source_ns) is not int
            or current_source_ns <= 0
            or not isinstance(current_obstacle_digest, str)
        ):
            return 'UNAVAILABLE'
        candidates = []
        for (source_ns, digest), tracking in self.tracking.items():
            if (
                source_ns > current_source_ns
                or current_source_ns - source_ns > self.timeout_ns
                or (
                    source_ns == current_source_ns
                    and digest != current_obstacle_digest
                )
                or not self._fresh_source(now_ns, source_ns, self.timeout_ns)
                or not 0 <= steady_now_ns - tracking.received_steady_ns <= self.timeout_ns
            ):
                continue
            if (
                tracking.static_tracks
                or tracking.retained_static_identifiers
                or tracking.pending_identifiers
                or tracking.moving_identifiers
            ):
                candidates.append((source_ns, tracking))
        if not candidates:
            return 'UNAVAILABLE'
        tracking = max(candidates, key=lambda row: row[0])[1]
        if tracking.static_tracks or tracking.retained_static_identifiers:
            return 'STATIC'
        if tracking.pending_identifiers:
            return 'PENDING'
        if tracking.moving_identifiers:
            return 'MOVING'
        return 'UNAVAILABLE'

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
        for identifier in tracking.nonstatic_identifiers:
            self._occupancy_memory.pop(
                (tracking.tracker_session_id, identifier), None)
        high_body_frame = None
        if any(track.high_body_memberships for track in tracking.static_tracks):
            high_identity = (
                tracking.source_stamp_ns, tracking.high_body_digest)
            high_body_frame = self.high_body_frames.get(high_identity)
            if (
                high_body_frame is None
                or not 0 <= steady_now_ns - high_body_frame.received_steady_ns
                <= self.timeout_ns
            ):
                high_body_frame = None
        self.last_source_stamp_ns = frame.source_stamp_ns
        targets = []
        piece_count = 0
        high_body_occupancies = (
            dict(high_body_frame.conservative_occupancies)
            if high_body_frame is not None else {})
        for track in tracking.static_tracks:
            observed = []
            occupancy = []
            conservative_occupancy = []
            for membership in track.memberships:
                if membership not in frame.memberships:
                    self.last_reason = 'TRACK_MEMBERSHIP_NOT_IN_SOURCE_FRAME'
                    return ()
                shapes = [frame.pieces[index] for index in membership]
                observed.extend(shapes)
                occupancy.extend(shapes)
                piece_count += len(shapes)
            retained_high_body_memberships = []
            if high_body_frame is not None:
                for membership in track.high_body_memberships:
                    if membership not in high_body_frame.memberships:
                        self.last_reason = 'HIGH_BODY_MEMBERSHIP_NOT_IN_SOURCE_FRAME'
                        return ()
                    observed.extend(
                        high_body_frame.pieces[index] for index in membership)
                    conservative = high_body_occupancies.get(membership)
                    if conservative is None:
                        self.last_reason = 'HIGH_BODY_OCCUPANCY_UNAVAILABLE'
                        return ()
                    conservative_occupancy.append(conservative)
                    retained_high_body_memberships.append(membership)
                    piece_count += len(membership)
            if observed:
                remembered = self._remember_conservative_occupancy(
                    (tracking.tracker_session_id, track.identifier),
                    frame.source_stamp_ns, conservative_occupancy)
                if remembered is None or not occupancy and not remembered:
                    self.last_reason = 'INVALID_OBJECT_OCCUPANCY_MEMORY'
                    return ()
                targets.append(StaticTarget(
                    track.identifier, tuple(observed),
                    tuple(occupancy) + remembered,
                    frame.source_stamp_ns, frame.obstacle_digest,
                    tracking.high_body_digest,
                    track.memberships,
                    tuple(retained_high_body_memberships),
                    tracking.tracker_session_id))
        if not targets:
            if any(
                track.high_body_memberships and not track.memberships
                for track in tracking.static_tracks
            ):
                self.last_reason = 'HIGH_BODY_SOURCE_FRAME_UNAVAILABLE'
                return ()
            self.last_reason = 'NO_CONFIRMED_STATIC_TARGET'
            return ()
        self.last_reason = ''
        self.last_static_piece_count = piece_count
        return tuple(targets)

    def _remember_conservative_occupancy(
        self, identity, source_stamp_ns, shapes,
    ):
        """Retain only exact-ID high-body occupancy across sparse frames."""
        if shapes and any(
            not isinstance(shape, Polygon)
            or shape.is_empty
            or not shape.is_valid
            or shape.area <= 0.0
            for shape in shapes
        ):
            return None
        previous = self._occupancy_memory.get(identity)
        if previous is not None and source_stamp_ns < previous.source_stamp_ns:
            return (previous.shape,)
        if shapes:
            shape = GeometryCollection(shapes).convex_hull
            if previous is not None and source_stamp_ns > previous.source_stamp_ns:
                shape = GeometryCollection((previous.shape, shape)).convex_hull
            if (
                not isinstance(shape, Polygon)
                or shape.is_empty
                or not shape.is_valid
                or shape.area <= 0.0
            ):
                return None
            self._occupancy_memory[identity] = _OccupancyMemory(
                source_stamp_ns, shape)
        elif previous is None:
            return ()
        while len(self._occupancy_memory) > 32:
            oldest = min(
                self._occupancy_memory,
                key=lambda key: self._occupancy_memory[key].source_stamp_ns)
            del self._occupancy_memory[oldest]
        return (self._occupancy_memory[identity].shape,)

    def _remember_exact_high_body(
        self, tracker_session_id, identifier, source_ns,
        high_body_digest, raw_memberships,
    ):
        if (
            type(identifier) is not int
            or identifier <= 0
            or not isinstance(high_body_digest, str)
            or not isinstance(raw_memberships, list)
        ):
            return False
        frame = self.high_body_frames.get((source_ns, high_body_digest))
        if frame is None:
            return True
        occupancies = dict(frame.conservative_occupancies)
        shapes = []
        for raw_membership in raw_memberships:
            if (
                not isinstance(raw_membership, list)
                or not raw_membership
                or len(set(raw_membership)) != len(raw_membership)
                or any(type(index) is not int or index < 0
                       for index in raw_membership)
            ):
                return False
            membership = tuple(sorted(raw_membership))
            shape = occupancies.get(membership)
            if membership not in frame.memberships or shape is None:
                return False
            shapes.append(shape)
        return self._remember_conservative_occupancy(
            (tracker_session_id, identifier), source_ns, shapes) is not None

    @staticmethod
    def _parse_memberships(raw_memberships):
        if not isinstance(raw_memberships, list):
            return None
        result = []
        for raw_membership in raw_memberships:
            if (
                not isinstance(raw_membership, list)
                or not raw_membership
                or len(set(raw_membership)) != len(raw_membership)
                or any(type(index) is not int or index < 0
                       for index in raw_membership)
            ):
                return None
            result.append(tuple(sorted(raw_membership)))
        return tuple(result)
