"""Confirm progress through a reviewed school-zone exit on the active route."""

import hashlib
import json
import math
from pathlib import Path

import yaml


class SchoolZoneExit:
    def __init__(self, path, mgeo_dir):
        self.boundary = None
        self.route = None
        self.station = None
        self.link_lengths = {}
        self.clear_observations()
        if path:
            try:
                link_path = Path(mgeo_dir) / 'link_set.json'
                config = yaml.safe_load(Path(path).read_text())
                raw = link_path.read_bytes()
                digest = hashlib.sha256(raw).hexdigest()
                station = config['station_m']
                if (config['link_set_sha256'] == digest
                        and type(station) in (int, float)
                        and math.isfinite(station) and station > 2.
                        and all(isinstance(config[key], str) and config[key]
                                for key in ('link', 'predecessor'))):
                    self.boundary = config
                    for row in json.loads(raw):
                        points = row.get('points', ())
                        if (isinstance(row.get('idx'), str)
                                and isinstance(points, list) and len(points) >= 2):
                            length = sum(math.dist(a[:2], b[:2])
                                         for a, b in zip(points, points[1:]))
                            if math.isfinite(length) and length > 0.:
                                self.link_lengths[row['idx']] = length
            except (OSError, yaml.YAMLError, json.JSONDecodeError,
                    KeyError, TypeError, ValueError):
                pass

    def clear_observations(self):
        self.previous = None
        self.seen_inside = False

    def bind(self, route):
        self.route = route
        self.station = None
        self.clear_observations()
        if self.boundary is None or not route:
            return
        links = route['link_ids']
        pair = [self.boundary['predecessor'], self.boundary['link']]
        matching = [i for i in range(1, len(links))
                    if list(links[i-1:i+1]) == pair]
        if len(matching) != 1:
            return
        target_index = matching[0]
        offset = self.boundary['station_m']
        target_length = self.link_lengths.get(self.boundary['link'])
        preceding = [self.link_lengths.get(link) for link in links[:target_index]]
        if (target_length is None or any(length is None for length in preceding)
                or offset + 2. >= target_length):
            return
        self.station = sum(preceding) + offset

    def update(self, *, route, local, pose, stamp, now, speed, link, state, active):
        if route is not self.route:
            self.bind(route)
        if (self.station is None or not active or state not in
                ('SCHOOL_ZONE_RED_CONFIRMED', 'EXIT_CANDIDATE')
                or link != self.boundary['link'] or local is None
                or len(local['points']) < 2 or stamp is None
                or not 0 <= now - stamp <= 350_000_000
                or speed is None or not math.isfinite(speed)
                or not 0 <= speed <= 50.):
            self.clear_observations()
            return False
        a, b = local['points'][:2]
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        error = yaw - pose[2]
        if (math.dist(a[:2], pose[:2]) > .60
                or abs(math.atan2(math.sin(error), math.cos(error)))
                > math.radians(20.)):
            self.clear_observations()
            return False
        progress = local['progress_arc_m']
        if self.previous is not None:
            prev_stamp, prev_progress = self.previous
            dt = (stamp - prev_stamp) / 1e9
            if (dt == 0 or not 0 < dt <= .55
                    or not -.20 <= progress - prev_progress
                    <= .4 + speed / 3.6 * dt):
                self.clear_observations()
                return False
        self.previous = stamp, progress
        if (self.station - 12. <= progress <= self.station - 2.
                and state == 'SCHOOL_ZONE_RED_CONFIRMED'):
            self.seen_inside = True
        return (self.seen_inside and state == 'EXIT_CANDIDATE'
                and self.station <= progress <= self.station + 8.)
