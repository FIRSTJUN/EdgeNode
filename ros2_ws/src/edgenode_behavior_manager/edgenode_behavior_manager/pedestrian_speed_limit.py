"""Fail-safe, source-stamped pedestrian upper bound for selected plans."""

import json
import math


class PedestrianSpeedLimit:
    def __init__(self, source='pedestrian', timeout_sec=0.75,
                 maximum_cap_kmh=80.0):
        if (not isinstance(source, str) or not source
                or not math.isfinite(timeout_sec) or timeout_sec <= 0
                or not math.isfinite(maximum_cap_kmh)
                or maximum_cap_kmh <= 0):
            raise ValueError('invalid pedestrian speed-cap configuration')
        self.source = source
        self.timeout_ns = int(timeout_sec * 1e9)
        self.maximum_cap_kmh = float(maximum_cap_kmh)
        self.last_stamp_ns = -1
        self.received_ns = None
        self.active = True
        self.active_cap_kmh = 0.0
        self.state = 'HOLD'
        self.reason = 'NO_INPUT'

    @staticmethod
    def finite(value):
        return (not isinstance(value, bool)
                and isinstance(value, (int, float))
                and math.isfinite(value))

    def observe(self, raw, now_ns):
        try:
            frame = json.loads(raw)
            if (frame.get('schema') != 1
                    or frame.get('source') != self.source
                    or not isinstance(frame.get('active'), bool)
                    or frame.get('state') not in (
                        'CLEAR', 'APPROACH', 'DECELERATING',
                        'HOLD', 'CLEAR_CONFIRMING')):
                raise ValueError
            stamp = frame['published_stamp_ns']
            if (type(stamp) is not int or stamp <= self.last_stamp_ns
                    or not 0 <= now_ns-stamp <= self.timeout_ns):
                self.reason = 'STALE_OR_REPLAYED_INPUT'
                return False
            cap = frame.get('cap_kmh')
            if frame['active']:
                if (not self.finite(cap) or cap < 0
                        or cap > self.maximum_cap_kmh):
                    raise ValueError
                cap = float(cap)
            elif cap is not None or frame['state'] != 'CLEAR':
                raise ValueError
        except (TypeError, ValueError, KeyError, json.JSONDecodeError):
            self.reason = 'INVALID_INPUT'
            return False
        self.last_stamp_ns = stamp
        self.received_ns = int(now_ns)
        self.active = frame['active']
        self.active_cap_kmh = cap if self.active else None
        self.state = frame['state']
        self.reason = str(frame.get('reason') or
                          ('ACTIVE' if self.active else 'CLEAR'))
        return True

    def cap(self, now_ns):
        # Missing or stale pedestrian supervision is never interpreted as
        # clearance while this optional module is enabled.
        if (self.received_ns is None
                or now_ns-self.received_ns > self.timeout_ns):
            self.reason = 'INPUT_STALE_HOLD'
            return 0.0
        return self.active_cap_kmh if self.active else None

    def limit(self, target_speed_kmh, now_ns):
        if (not self.finite(target_speed_kmh) or target_speed_kmh < 0):
            raise ValueError('target speed must be finite and nonnegative')
        cap = self.cap(now_ns)
        return (float(target_speed_kmh) if cap is None
                else min(float(target_speed_kmh), cap))
