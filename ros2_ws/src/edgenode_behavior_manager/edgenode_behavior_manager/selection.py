"""Pure selection state; it never creates a stop or changes a target speed."""
from dataclasses import dataclass
import math


NORMAL = 'phase_a_normal'
STATIC = 'phase_b_static'
DYNAMIC = 'phase_d_dynamic'


@dataclass(frozen=True)
class StaticCandidate:
    active: bool
    valid: bool
    path_point_count: int
    target_speed_kmh: float
    received_ns: int
    handoff_ready: bool = False
    motion_ready: bool = False

    @property
    def usable(self) -> bool:
        return (
            self.motion_ready
            and
            self.active
            and self.valid
            and self.path_point_count >= 2
            and math.isfinite(self.target_speed_kmh)
            and self.target_speed_kmh > 0.0
        )

    @property
    def safe_handoff(self) -> bool:
        return self.handoff_ready and self.valid and not self.active


@dataclass(frozen=True)
class DynamicCandidate:
    active: bool
    valid: bool
    path_point_count: int
    target_speed_kmh: float
    received_ns: int
    handoff_ready: bool = False

    @property
    def usable(self) -> bool:
        return (
            self.active and self.valid and self.path_point_count >= 2
            and math.isfinite(self.target_speed_kmh)
            and self.target_speed_kmh >= 0.0
        )

    @property
    def safe_handoff(self) -> bool:
        return self.handoff_ready and self.valid and not self.active


class ExclusiveSelector:
    """Switch to B on a usable plan and back only on explicit safe handoff."""

    def __init__(self, candidate_timeout_ns: int):
        if candidate_timeout_ns <= 0:
            raise ValueError('candidate timeout must be positive')
        self.candidate_timeout_ns = candidate_timeout_ns
        self.selected = NORMAL
        self.static_candidate = None
        self.dynamic_candidate = None

    def accept_static(self, candidate: StaticCandidate) -> str:
        self.static_candidate = candidate
        if self.selected == NORMAL and candidate.usable:
            self.selected = STATIC
        elif self.selected == STATIC and candidate.safe_handoff:
            self.selected = NORMAL
        return self.selected

    def accept_dynamic(self, candidate: DynamicCandidate) -> str:
        self.dynamic_candidate = candidate
        if self.selected == NORMAL and candidate.usable:
            self.selected = DYNAMIC
        elif self.selected == DYNAMIC and candidate.safe_handoff:
            self.selected = NORMAL
        return self.selected

    def poll(self, now_ns: int) -> str:
        # A stale/missing B sample must not put the vehicle back onto A's
        # obstacle-conflicting path. The downstream 0.6 s command watchdog
        # already provides the existing stop authority.
        return self.selected
