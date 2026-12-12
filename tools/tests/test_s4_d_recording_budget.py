import pytest
from s4_d_recording_budget import estimate


def test_recording_prediction_includes_largest_rate_closure_and_stop_reserve():
    p=estimate([30_000_000,50_000_000],140.)
    assert p['estimated_recording_bytes']==12_750_000_000
    assert p['required_initial_free_bytes']==12_750_000_000+round(2.5*1024**3)


def test_short_capture_still_requires_original_eight_gib_initial_space():
    assert estimate([100.],1.)['required_initial_free_bytes']==8*1024**3


@pytest.mark.parametrize('rates,seconds',[([],10.),([0.],10.),([1.],0.)])
def test_missing_measurement_or_invalid_duration_is_not_admission(rates,seconds):
    with pytest.raises(AssertionError):estimate(rates,seconds)
