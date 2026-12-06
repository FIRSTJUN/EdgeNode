import math

from edgenode_behavior_manager.selection import (
    ExclusiveSelector, NORMAL, STATIC, StaticCandidate)


def candidate(**overrides):
    values = dict(
        active=True,
        valid=True,
        path_point_count=20,
        target_speed_kmh=20.0,
        received_ns=1_000_000_000,
    )
    values.update(overrides)
    return StaticCandidate(**values)


def test_absent_or_inactive_static_module_cannot_take_control():
    selector = ExclusiveSelector(350_000_000)
    assert selector.poll(2_000_000_000) == NORMAL
    assert selector.accept_static(candidate(active=False)) == NORMAL


def test_invalid_candidate_cannot_take_control():
    selector = ExclusiveSelector(350_000_000)
    assert selector.accept_static(candidate(valid=False)) == NORMAL
    assert selector.accept_static(candidate(path_point_count=1)) == NORMAL
    assert selector.accept_static(candidate(target_speed_kmh=math.nan)) == NORMAL
    assert selector.accept_static(candidate(target_speed_kmh=0.0)) == NORMAL


def test_fresh_valid_candidate_is_exclusive_and_stale_never_returns_to_a():
    selector = ExclusiveSelector(350_000_000)
    assert selector.accept_static(candidate()) == STATIC
    assert selector.poll(1_349_999_999) == STATIC
    assert selector.poll(1_350_000_001) == STATIC
    assert selector.accept_static(candidate(valid=False)) == STATIC


def test_only_explicit_safe_handoff_returns_to_normal():
    selector = ExclusiveSelector(350_000_000)
    assert selector.accept_static(candidate()) == STATIC
    assert selector.accept_static(candidate(
        active=False, valid=True, path_point_count=0,
        target_speed_kmh=0.0, handoff_ready=True)) == NORMAL


def test_selector_never_changes_candidate_speed():
    plan = candidate(target_speed_kmh=17.25)
    selector = ExclusiveSelector(350_000_000)
    assert selector.accept_static(plan) == STATIC
    assert selector.static_candidate.target_speed_kmh == 17.25
