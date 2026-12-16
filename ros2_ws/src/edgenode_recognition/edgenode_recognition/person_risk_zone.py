"""Original path-width risk bands, evaluated against the selected path."""

import math


INNER_HALF_WIDTH = 1.5
OUTER_HALF_WIDTH = 2.5


def classify_zone(data):
    status = data.get('status')
    position_status = data.get('position_status')
    if position_status == 'STALE_DATA':
        return 'UNCERTAIN'
    if status == 'NO_DETECTION':
        return 'NO_OBSERVATION'
    if status == 'NEAR_RANGE':
        return 'NEAR_UNCERTAIN'
    if status == 'FAR_OR_UNCERTAIN':
        return 'FAR_OR_UNCERTAIN'
    if status != 'VALID_RANGE' or position_status != 'ESTIMATED':
        return 'UNCERTAIN'
    lateral = data.get('lateral_distance_m')
    if (isinstance(lateral, bool) or not isinstance(lateral, (int, float))
            or not math.isfinite(lateral)):
        return 'UNCERTAIN'
    lateral = abs(lateral)
    if lateral <= INNER_HALF_WIDTH:
        return 'IN_PATH'
    if lateral <= OUTER_HALF_WIDTH:
        return 'BOUNDARY'
    return 'OUTSIDE_CANDIDATE'
