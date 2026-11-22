"""Bounded tracking/smoothness regressions for ten offline scenario families."""
import importlib.util
from pathlib import Path
import pytest

spec=importlib.util.spec_from_file_location('offline_steering_comparison',Path(__file__).parent/'offline/compare_steering.py')
comparison=importlib.util.module_from_spec(spec);spec.loader.exec_module(comparison)
CASES={row[0]:row for row in comparison.scenarios()}


@pytest.mark.parametrize('name',list(CASES))
def test_selected_candidate_tracks_each_scenario_without_losing_steering_range(name):
    name,points,turns,speeds,offset=CASES[name];speed=speeds[1]
    original,_=comparison.simulate(name,points,turns,speed,offset,'baseline')
    selected,_=comparison.simulate(name,points,turns,speed,offset,'C')
    assert selected['failure'] is None and selected['completed']
    assert selected['max_steering']<=.70
    # Explicit model acceptance limits: small lag may cost tracking error, but
    # smoothing must not introduce a lane-sized excursion or excessive jerk.
    assert selected['tracking_error_rms_m']<=original['tracking_error_rms_m']+.08
    assert selected['tracking_error_max_m']<=original['tracking_error_max_m']+.20
    assert selected['steering_jerk_peak']<=original['steering_jerk_peak']*1.10
    if name=='straight':assert selected['steering_rms']<=original['steering_rms']*.60
