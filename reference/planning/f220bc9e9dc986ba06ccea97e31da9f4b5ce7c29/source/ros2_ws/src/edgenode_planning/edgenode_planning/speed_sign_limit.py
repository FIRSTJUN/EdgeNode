"""Apply only speed signs explicitly reviewed for an ego route and lane."""

from dataclasses import dataclass, replace
from hashlib import sha256
from math import dist
import json
import re
from pathlib import Path

from .traffic_light_candidates import iou
from .traffic_light_gate import finite, route_digest


SPEEDS = {'sign_30': (0, 30.), 'sign_50': (1, 50.)}
MAX_AGE_NS = 500_000_000
CONFIRMATION = {30.: (.70, 1), 50.: (.80, 3)}


@dataclass(frozen=True)
class Binding:
    sign_id: str
    link_id: str
    cap: float
    start_m: float
    end_m: float
    roi: tuple
    station_m: float | None = None


def rectangle(box, width, height):
    return (isinstance(box, list) and len(box) == 4 and all(finite(v) for v in box)
            and 0 <= box[0] < box[2] <= width and 0 <= box[1] < box[3] <= height)


class SpeedSignLimit:
    def __init__(self, config_file, mgeo_dir=None, *, hold_distance_m=None):
        if hold_distance_m is not None and (not finite(hold_distance_m) or hold_distance_m <= 0):
            raise ValueError('speed sign hold distance must be positive')
        self.hold_distance_m = hold_distance_m
        self.route_link_stations = {}
        self.hold_end_m = None
        self.hold_progress_m = None
        self.hold_pose_stamp = None
        self.hold_frozen = False
        self.last_confirmed = None
        self.completed_signs = set()
        self.bindings = ()
        self.route_bindings = ()
        self.schema = None
        self.route = None
        self.last_stamp = 0
        self.pending = None
        self.count = 0
        self.latest = None
        self.active = None
        self.conflict_cap = None
        self.reason = 'NO_REVIEWED_BINDINGS'
        try:
            data = json.loads(Path(config_file).read_text())
            schema = data['schema']
            if type(schema) is not int or schema not in (1, 2) or not isinstance(data['bindings'], list):
                raise ValueError('invalid binding file')
            if schema == 1 and not re.fullmatch(r'[a-f0-9]{64}', data['route_sha256']):
                raise ValueError('invalid route digest')
            if schema == 2 and sha256((Path(mgeo_dir) / 'link_set.json').read_bytes()).hexdigest() != data['link_set_sha256']:
                raise ValueError('reviewed map changed')
            bindings = []
            for row in data['bindings']:
                if (row['lane_reviewed'] is not True
                        or not rectangle(row['roi_xyxy_normalized'], 1., 1.)
                        or not all(isinstance(row[k], str) and row[k] for k in ('sign_id', 'link_id'))
                        or not all(finite(row[k]) for k in ('start_arc_m', 'end_arc_m'))
                        or not 0 <= row['start_arc_m'] < row['end_arc_m']):
                    raise ValueError('invalid sign binding')
                station = row.get('sign_arc_m')
                if (station is not None and
                        (not finite(station) or station < row['end_arc_m'])):
                    raise ValueError('invalid sign station')
                bindings.append(Binding(row['sign_id'], row['link_id'], SPEEDS[row['class_name']][1],
                                        row['start_arc_m'], row['end_arc_m'],
                                        tuple(row['roi_xyxy_normalized']), station))
            if len({binding.sign_id for binding in bindings}) != len(bindings):
                raise ValueError('duplicate sign IDs')
        except (OSError, ValueError, TypeError, KeyError):
            return
        self.bindings = tuple(bindings)
        self.schema = schema
        self.expected_digest = data.get('route_sha256')

    def bind(self, route):
        if self.active is None:
            self.last_confirmed = None
        elif self.hold_distance_m is not None:
            self.hold_frozen = True
        self.route = route
        self.completed_signs.clear()
        self.route_link_stations = {}
        self.reject('ROUTE_CHANGED')
        self.route_bindings = ()
        if not route:
            return
        if self.schema == 1:
            try:
                if route_digest(route['points']) == self.expected_digest:
                    self.route_bindings = self.bindings
            except (KeyError, ValueError, TypeError):
                pass
            return
        stations = [0.]
        for a, b in zip(route['points'], route['points'][1:]):
            stations.append(stations[-1] + dist(a[:2], b[:2]))
        matches = []
        for link, (first, last) in zip(route['link_ids'], route['link_point_ranges'], strict=True):
            offset, end = stations[first], stations[last]
            self.route_link_stations.setdefault(link, []).append((offset, end))
            for binding in self.bindings:
                if binding.link_id == link and binding.end_m <= end - offset + 1e-6:
                    station = binding.station_m
                    if station is not None:
                        if station <= end - offset + 1e-6:
                            station += offset
                        else:
                            station = None
                    matches.append(replace(binding, start_m=offset + binding.start_m,
                                           end_m=offset + binding.end_m, station_m=station))
        self.route_bindings = tuple(matches)

    def observe(self, raw):
        self.latest = raw

    def reject(self, reason):
        self.pending = None
        self.count = 0
        self.reason = reason

    def update(self, route, progress, link, distance, heading_diff, now, *,
               pose_stamp=None, speed_kmh=None, release_allowed=False):
        previous = self.active
        self._detect(route, progress, link, distance, heading_diff, now)
        if self.hold_distance_m is None or self.active is None:
            return
        if self.active is not previous:
            station = self.active.station_m
            self.hold_end_m = station + self.hold_distance_m if station is not None else None
            self.hold_progress_m, self.hold_pose_stamp = progress, pose_stamp
            self.hold_frozen = self.hold_end_m is None or pose_stamp is None
            return
        self._advance_hold(progress, link, distance, heading_diff, now, pose_stamp,
                           speed_kmh, release_allowed)

    def _advance_hold(self, progress, link, distance, heading_diff, now, pose_stamp,
                      speed_kmh, release_allowed):
        if self.hold_frozen:
            return
        ranges = self.route_link_stations.get(link, ())
        if (not all(finite(v) for v in (progress, distance, heading_diff, speed_kmh, pose_stamp))
                or not 0 <= distance <= 1. or abs(heading_diff) > 15.
                or not 0 <= now - pose_stamp <= 350_000_000
                or sum(start - .5 <= progress <= end + .5 for start, end in ranges) != 1
                or pose_stamp < self.hold_pose_stamp):
            self.hold_frozen = True
            return
        if pose_stamp == self.hold_pose_stamp:
            return
        delta = progress - self.hold_progress_m
        elapsed = (pose_stamp - self.hold_pose_stamp) / 1e9
        self.hold_pose_stamp = pose_stamp
        # Elapsed time only bounds a localization jump. Expiry uses route station.
        if elapsed > .5 or delta < -.5 or delta > max(0., speed_kmh) / 3.6 * elapsed + .5:
            self.hold_frozen = True
            return
        if speed_kmh < .3:
            if abs(delta) > .5:
                self.hold_frozen = True
            return
        self.hold_progress_m = max(self.hold_progress_m, progress)
        # An unresolved downstream 30 must never be bypassed by expiring to 50.
        if (release_allowed and self.hold_progress_m >= self.hold_end_m
                and self.conflict_cap is None and self.reason != 'SAME_SIGN_CLASS_CONFLICT'
                and not any(b.cap < 50. and b.start_m > self.active.start_m
                            and b.start_m <= progress < (b.station_m + self.hold_distance_m
                                                        if b.station_m is not None else float('inf'))
                            for b in self.route_bindings)):
            self.completed_signs.add(self.active.sign_id)
            self.active = None
            self.reject('DISTANCE_HOLD_COMPLETE')

    def _detect(self, route, progress, link, distance, heading_diff, now):
        raw, self.latest = self.latest, None
        if not self.bindings:
            return
        if route is not self.route:
            self.bind(route)
        if (not self.route_bindings or not all(finite(v) for v in (progress, distance, heading_diff))
                or not 0 <= distance <= 1.0 or abs(heading_diff) > 15.):
            self.reject('ROUTE_OR_EGO_LANE_UNVERIFIED')
            return
        matches = [b for b in self.route_bindings if b.link_id == link and b.start_m <= progress < b.end_m]
        if len(matches) != 1:
            self.reject('NO_UNIQUE_REVIEWED_LANE_BINDING')
            return
        binding = matches[0]
        if raw is None:
            if self.pending and now - self.pending[1] > MAX_AGE_NS:
                self.reject('DETECTION_STALE')
            return
        try:
            frame = json.loads(raw)
            sec, nanos = frame['timestamp_sec'], frame['timestamp_nanosec']
            if type(sec) is not int or type(nanos) is not int or sec < 0 or not 0 <= nanos < 10**9:
                raise ValueError
            stamp = sec * 10**9 + nanos
            if stamp <= self.last_stamp or not 0 <= now - stamp <= MAX_AGE_NS:
                self.reject('DETECTION_STALE_OR_REPLAYED')
                return
            self.last_stamp = stamp
            if (frame['frame_id'] != 'Camera-1' or frame['image_width'] != 640
                    or frame['image_height'] != 480 or not isinstance(frame['detections'], list)):
                raise ValueError
            candidates = []
            outside = []
            x1, y1, x2, y2 = binding.roi
            for row in frame['detections']:
                name = row['class_name']
                if name not in SPEEDS:
                    continue
                box = row['bbox_xyxy_px']
                confidence = row['confidence']
                if (not rectangle(box, 640, 480) or not finite(confidence)
                        or not 0 <= confidence <= 1.0 or type(row['class_id']) is not int
                        or row['class_id'] != SPEEDS[name][0]):
                    raise ValueError
                if confidence < .65:
                    continue
                if x1 <= box[0] / 640 < box[2] / 640 <= x2 and y1 <= box[1] / 480 < box[3] / 480 <= y2:
                    candidates.append((SPEEDS[name][1], box, confidence))
                else:
                    outside.append((SPEEDS[name][1], box, confidence))
        except (TypeError, KeyError, ValueError, RecursionError):
            self.reject('DETECTION_INVALID')
            return
        # Both class hypotheses reach the guard, including boxes that straddle the
        # lane ROI boundary. A conflict cannot confirm or increase a speed limit.
        if any(speed != other_speed and iou(box, other_box) >= .5
               for speed, box, _ in candidates
               for other_speed, other_box, _ in candidates + outside):
            if self.active and self.active.cap > 30:
                self.conflict_cap = 30.
            self.reject('SAME_SIGN_CLASS_CONFLICT')
            return
        if (binding.cap == 30 and self.active and self.active.cap > 30
                and any(speed == 50 for speed, _, _ in candidates)):
            self.conflict_cap = 30.
            self.reject('REVIEWED_30_CONTRADICTION')
            return
        candidates = [(speed, box) for speed, box, confidence in candidates
                      if confidence >= CONFIRMATION[speed][0]]
        if len(candidates) != 1 or candidates[0][0] != binding.cap:
            self.reject('NO_UNAMBIGUOUS_MATCHING_SIGN')
            return
        _, box = candidates[0]
        if (not self.pending or self.pending[0] != binding.sign_id
                or stamp - self.pending[1] > MAX_AGE_NS or iou(self.pending[2], box) < .30):
            self.count = 0
        self.pending = (binding.sign_id, stamp, box)
        self.count += 1
        self.reason = 'CONFIRMING'
        if self.count >= CONFIRMATION[binding.cap][1]:
            if self.hold_distance_m is not None and binding.sign_id in self.completed_signs:
                self.reject('SIGN_ALREADY_COMPLETED')
                return
            if self.active is None or self.active.sign_id != binding.sign_id:
                self.active = binding
            self.last_confirmed = self.active
            self.conflict_cap = None
            self.reason = 'LIMIT_CONFIRMED'

    def limit(self, target):
        if self.conflict_cap is not None:
            return min(target, self.conflict_cap)
        return min(target, self.active.cap) if self.active else target

    def diagnostics(self):
        return dict(reason=self.reason, cap_kmh=self.limit(float("inf")) if self.active else None,
                    sign_id=self.active.sign_id if self.active else None, confirming_frames=self.count,
                    hold_start_m=self.active.station_m if self.active else None,
                    hold_end_m=self.hold_end_m, hold_progress_m=self.hold_progress_m,
                    hold_frozen=self.hold_frozen)
