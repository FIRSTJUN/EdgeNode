import json

from edgenode_planning.speed_sign_limit import SpeedSignLimit


def packet(stamp, *, active=True, cap=30.0, state='INSIDE', source='construction'):
    return json.dumps({
        'schema': 1,
        'source': source,
        'published_stamp_ns': stamp,
        'active': active,
        'cap_kmh': cap if active else None,
        'state': state,
        'reason': 'TEST',
    })


def test_limit_is_only_a_ceiling_and_preserves_stop_and_existing_low_speed():
    gate = SpeedSignLimit('construction')
    now = 1_000_000_000
    assert gate.observe(packet(now), now)
    assert gate.limit(60.0, now) == 30.0
    assert gate.limit(40.0, now) == 30.0
    assert gate.limit(20.0, now) == 20.0
    assert gate.limit(0.0, now) == 0.0


def test_inactive_provider_has_no_effect():
    gate = SpeedSignLimit('construction')
    now = 1_000_000_000
    assert gate.observe(packet(now, active=False, cap=None, state='CLEAR'), now)
    assert gate.limit(60.0, now) == 60.0


def test_replay_or_invalid_higher_cap_cannot_clear_or_raise_active_limit():
    gate = SpeedSignLimit('construction')
    now = 1_000_000_000
    assert gate.observe(packet(now), now)
    assert not gate.observe(packet(now), now + 1)
    assert not gate.observe(packet(now + 2, cap=31.0), now + 2)
    assert gate.limit(60.0, now + 2) == 30.0


def test_active_cap_is_sticky_on_provider_gap_but_clear_is_not():
    gate = SpeedSignLimit('construction', timeout_sec=0.5)
    now = 1_000_000_000
    assert gate.observe(packet(now), now)
    assert gate.limit(60.0, now + 2_000_000_000) == 30.0
    assert gate.diagnostics(now + 2_000_000_000)['reason'] == 'ACTIVE_INPUT_STALE'

    clear = SpeedSignLimit('construction', timeout_sec=0.5)
    assert clear.observe(packet(now, active=False, cap=None, state='CLEAR'), now)
    assert clear.limit(60.0, now + 2_000_000_000) == 60.0
