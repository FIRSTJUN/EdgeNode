"""Independent school-zone speed bound for the existing Planning output."""

import math


class SchoolZoneLimit:
    ACTIVE = frozenset(('SCHOOL_ZONE_WAITING_FOR_RED', 'SCHOOL_ZONE_RED_CONFIRMED',
                        'EXIT_CANDIDATE'))
    INACTIVE = frozenset(('NORMAL', 'EXIT_CONFIRMED'))

    def __init__(self, speed_kmh):
        if not math.isfinite(speed_kmh) or not 0 < speed_kmh <= 30.0:
            raise ValueError('school_zone_cap_kmh must be in (0, 30]')
        self.speed_kmh = speed_kmh
        self.latched = False
        self.state = None
        self.observed_ns = None

    def observe(self, state, now_ns):
        if state not in self.ACTIVE | self.INACTIVE:
            self.observed_ns = None
            return
        if state in self.ACTIVE:
            self.latched = True
        elif state == 'EXIT_CONFIRMED':
            self.latched = False
        self.state = state
        self.observed_ns = now_ns

    def cap(self, now_ns):
        fresh = (self.observed_ns is not None
                 and 0 <= now_ns - self.observed_ns <= 1_500_000_000)
        return self.speed_kmh if self.latched or not fresh else None

    def limit(self, target_kmh, now_ns):
        cap = self.cap(now_ns)
        return min(target_kmh, cap) if cap is not None else target_kmh
