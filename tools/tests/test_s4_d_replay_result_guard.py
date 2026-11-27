import math

import pytest

from s4_d_replay_result_guard import (
    audit_actor_speed_mps,
    dictionary_or_empty,
    finite_number,
)


@pytest.mark.parametrize("actor", [
    None,
    {},
    {"velocity": None},
    {"velocity": {}},
    {"velocity": {"x": 0, "y": 0}},
    {"velocity": {"x": "bad", "y": 0, "z": 0}},
    {"velocity": {"x": math.nan, "y": 0, "z": 0}},
    {"velocity": {"x": math.inf, "y": 0, "z": 0}},
])
def test_malformed_actor_is_fail_closed(actor):
    assert audit_actor_speed_mps(actor) == math.inf


def test_valid_actor_speed_is_exact():
    assert audit_actor_speed_mps(
        {"velocity": {"x": 3, "y": 4, "z": 12}}) == 13.0


def test_numeric_string_is_finite_but_non_numeric_is_default():
    assert finite_number("1.25") == 1.25
    assert finite_number("bad", 7.0) == 7.0


def test_dictionary_or_empty_never_propagates_none():
    value = {"success": True}
    assert dictionary_or_empty(value) is value
    assert dictionary_or_empty(None) == {}
