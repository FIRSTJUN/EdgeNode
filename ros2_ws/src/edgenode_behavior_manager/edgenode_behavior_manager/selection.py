"""Pure selection state; it never creates a stop or changes a target speed."""
from dataclasses import dataclass
import math


NORMAL = 'phase_a_normal'
STATIC = 'phase_b_static'


@dataclass(frozen=True)
class StaticCandidate:
    active: bool
    valid: bool
    path_point_count: int
    target_speed_kmh: float
    received_ns: int

    @property
    def usable(self) -> bool:
        return (
            self.active
            and self.valid
            and self.path_point_count >= 2
            and math.isfinite(self.target_speed_kmh)
            and self.target_speed_kmh >= 0.0
        )


class ExclusiveSelector:
    """Select B only while its explicit candidate is valid and fresh."""

    def __init__(self, candidate_timeout_ns: int):
        if candidate_timeout_ns <= 0:
            raise ValueError('candidate timeout must be positive')
        self.candidate_timeout_ns = candidate_timeout_ns
        self.selected = NORMAL
        self.static_candidate = None

    def accept_static(self, candidate: StaticCandidate) -> str:
        self.static_candidate = candidate
        self.selected = STATIC if candidate.usable else NORMAL
        return self.selected

    def poll(self, now_ns: int) -> str:
        candidate = self.static_candidate
        if (
            self.selected == STATIC
            and (candidate is None or now_ns - candidate.received_ns > self.candidate_timeout_ns)
        ):
            self.selected = NORMAL
        return self.selected
