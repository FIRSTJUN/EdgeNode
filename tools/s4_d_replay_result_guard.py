"""Pure fail-closed helpers for D replay result qualification."""

from __future__ import annotations

import math
from typing import Any


def finite_number(value: Any, default: float = math.inf) -> float:
    try:
        converted = float(value)
    except (TypeError, ValueError):
        return default
    return converted if math.isfinite(converted) else default


def audit_actor_speed_mps(actor: Any) -> float:
    """Return infinity for any malformed actor instead of masking trial exit."""
    if not isinstance(actor, dict):
        return math.inf
    velocity = actor.get("velocity")
    if not isinstance(velocity, dict):
        return math.inf
    values = [finite_number(velocity.get(axis)) for axis in ("x", "y", "z")]
    if not all(math.isfinite(value) for value in values):
        return math.inf
    return math.sqrt(sum(value * value for value in values))


def dictionary_or_empty(value: Any) -> dict[str, Any]:
    return value if isinstance(value, dict) else {}
