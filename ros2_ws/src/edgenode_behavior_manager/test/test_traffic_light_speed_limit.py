import json

from edgenode_behavior_manager.traffic_light_speed_limit import (
    TrafficLightSpeedLimit,
)


def frame(stamp, cap, state='CLEAR'):
    return json.dumps({
        'schema': 1, 'source': 'traffic_light',
        'published_stamp_ns': stamp, 'active': True,
        'cap_kmh': cap, 'state': state, 'reason': 'test',
    })


def test_traffic_cap_is_fail_closed_and_preserves_lower_targets():
    limit = TrafficLightSpeedLimit(timeout_sec=.75, maximum_cap_kmh=60.)
    assert limit.limit(40., 1_000_000_000) == 0.
    assert limit.observe(frame(1_000_000_000, 30.), 1_000_000_000)
    assert [limit.limit(value, 1_100_000_000)
            for value in (0., 20., 40., 60.)] == [0., 20., 30., 30.]
    assert limit.observe(frame(1_200_000_000, 0., 'HOLD'), 1_200_000_000)
    assert limit.limit(60., 1_200_000_000) == 0.
    assert limit.limit(60., 2_000_000_001) == 0.
