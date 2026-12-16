"""Stopping-distance model imported unchanged from perception@d016199."""

import math


REACTION_TIME_S = 1.0
DECELERATION_MPS2 = 3.4
SAFETY_MARGIN_M = 3.0


def calculate_stopping_distance(speed_kmh):
    if (isinstance(speed_kmh, bool)
            or not isinstance(speed_kmh, (int, float))
            or not math.isfinite(speed_kmh) or speed_kmh < 0):
        return None
    speed_mps = speed_kmh / 3.6
    reaction = speed_mps * REACTION_TIME_S
    braking = speed_mps ** 2 / (2 * DECELERATION_MPS2)
    return {
        'speed_kmh': speed_kmh,
        'speed_mps': speed_mps,
        'reaction_distance_m': reaction,
        'braking_distance_m': braking,
        'safety_margin_m': SAFETY_MARGIN_M,
        'stopping_distance_m': reaction + braking + SAFETY_MARGIN_M,
    }


def maximum_safe_speed_kmh(distance_m, extra_margin_m=2.5):
    """Invert the same stopping-distance model; never creates a lower bound."""
    if (isinstance(distance_m, bool)
            or not isinstance(distance_m, (int, float))
            or not math.isfinite(distance_m)):
        return None
    available = distance_m - SAFETY_MARGIN_M - extra_margin_m
    if available <= 0:
        return 0.0
    acceleration = DECELERATION_MPS2
    speed_mps = (-acceleration * REACTION_TIME_S
                 + math.sqrt((acceleration * REACTION_TIME_S) ** 2
                             + 2 * acceleration * available))
    return max(0.0, speed_mps * 3.6)
