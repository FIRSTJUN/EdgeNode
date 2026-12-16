"""Validated, monotonic speed-cap input for optional camera behaviors.

The perception/behavior module owns recognition and state. This class is the
only seam exposed to Planning: a source-stamped upper bound that can lower, but
never raise, the target selected by the existing planner.
"""

import json
import math


class SpeedSignLimit:
    """Validate one independent speed-cap provider and apply it monotonically."""

    def __init__(self, source, timeout_sec=0.75, maximum_cap_kmh=30.0):
        if not isinstance(source, str) or not source:
            raise ValueError('speed-cap source must be nonempty')
        if (not math.isfinite(timeout_sec) or timeout_sec <= 0.0
                or not math.isfinite(maximum_cap_kmh)
                or maximum_cap_kmh <= 0.0):
            raise ValueError('speed-cap limits must be finite and positive')
        self.source = source
        self.timeout_ns = int(timeout_sec * 1e9)
        self.maximum_cap_kmh = float(maximum_cap_kmh)
        self.last_stamp_ns = -1
        self.received_ns = None
        self.active = False
        self.active_cap_kmh = None
        self.state = 'UNSEEN'
        self.reason = 'NO_INPUT'

    @staticmethod
    def _finite(value):
        return (not isinstance(value, bool)
                and isinstance(value, (int, float))
                and math.isfinite(value))

    def observe(self, raw, now_ns):
        """Accept a fresh provider heartbeat; invalid input never clears a cap."""
        try:
            frame = json.loads(raw)
            if (frame.get('schema') != 1
                    or frame.get('source') != self.source
                    or not isinstance(frame.get('active'), bool)
                    or not isinstance(frame.get('state'), str)):
                raise ValueError
            stamp_ns = frame['published_stamp_ns']
            if (type(stamp_ns) is not int or stamp_ns <= self.last_stamp_ns
                    or not 0 <= now_ns - stamp_ns <= self.timeout_ns):
                self.reason = 'STALE_OR_REPLAYED_INPUT'
                return False
            cap = frame.get('cap_kmh')
            if frame['active']:
                if (not self._finite(cap) or cap <= 0.0
                        or cap > self.maximum_cap_kmh):
                    raise ValueError
                cap = float(cap)
            elif cap is not None:
                raise ValueError
        except (TypeError, ValueError, KeyError, json.JSONDecodeError):
            self.reason = 'INVALID_INPUT'
            return False

        self.last_stamp_ns = stamp_ns
        self.received_ns = int(now_ns)
        self.active = frame['active']
        self.active_cap_kmh = cap if self.active else None
        self.state = frame['state']
        default_reason = 'ACTIVE' if self.active else 'CLEAR'
        self.reason = str(frame.get('reason') or default_reason)
        return True

    def cap(self, now_ns):
        """Return the cap, keeping an already-active restriction on input loss."""
        if not self.active:
            return None
        if self.received_ns is None or now_ns - self.received_ns > self.timeout_ns:
            self.reason = 'ACTIVE_INPUT_STALE'
        return self.active_cap_kmh

    def limit(self, target_speed_kmh, now_ns):
        if not self._finite(target_speed_kmh) or target_speed_kmh < 0.0:
            raise ValueError('target speed must be finite and nonnegative')
        cap = self.cap(now_ns)
        return float(target_speed_kmh) if cap is None else min(float(target_speed_kmh), cap)

    def diagnostics(self, now_ns):
        cap = self.cap(now_ns)
        age = None if self.received_ns is None else max(
            0.0, (now_ns - self.received_ns) / 1e9)
        return {
            'source': self.source,
            'state': self.state,
            'active': self.active,
            'cap_kmh': cap,
            'input_age_sec': age,
            'reason': self.reason,
        }
