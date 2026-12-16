"""Fail-closed traffic-light speed ceiling for the selected atomic plan."""

import json
import math


class TrafficLightSpeedLimit:
    def __init__(self, timeout_sec=0.75, maximum_cap_kmh=60.0):
        if (not math.isfinite(timeout_sec) or timeout_sec <= 0
                or not math.isfinite(maximum_cap_kmh)
                or maximum_cap_kmh <= 0):
            raise ValueError('invalid traffic-light speed-cap configuration')
        self.timeout_ns = int(timeout_sec * 1e9)
        self.maximum_cap_kmh = float(maximum_cap_kmh)
        self.received_ns = None
        self.last_stamp_ns = -1
        self.active_cap_kmh = 0.0
        self.reason = 'NO_INPUT'

    def observe(self, raw, now_ns):
        try:
            frame = json.loads(raw)
            stamp = frame['published_stamp_ns']
            cap = frame['cap_kmh']
            if (frame.get('schema') != 1
                    or frame.get('source') != 'traffic_light'
                    or frame.get('active') is not True
                    or frame.get('state') not in ('CLEAR', 'HOLD')
                    or type(stamp) is not int
                    or stamp <= self.last_stamp_ns
                    or not 0 <= now_ns - stamp <= self.timeout_ns
                    or isinstance(cap, bool)
                    or not isinstance(cap, (int, float))
                    or not math.isfinite(cap)
                    or not 0 <= cap <= self.maximum_cap_kmh):
                raise ValueError
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            self.reason = 'INVALID_OR_STALE_INPUT'
            return False
        self.last_stamp_ns = stamp
        self.received_ns = int(now_ns)
        self.active_cap_kmh = float(cap)
        self.reason = str(frame.get('reason') or frame['state'])
        return True

    def cap(self, now_ns):
        if (self.received_ns is None
                or now_ns - self.received_ns > self.timeout_ns):
            self.reason = 'INPUT_STALE_HOLD'
            return 0.0
        return self.active_cap_kmh

    def limit(self, target_speed_kmh, now_ns):
        if (isinstance(target_speed_kmh, bool)
                or not isinstance(target_speed_kmh, (int, float))
                or not math.isfinite(target_speed_kmh)
                or target_speed_kmh < 0):
            raise ValueError('target speed must be finite and nonnegative')
        return min(float(target_speed_kmh), self.cap(now_ns))
