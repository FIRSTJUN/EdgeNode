"""Performance acceptance is separate from live safety and rejects clear regressions."""
import copy
import importlib.util
from pathlib import Path

spec=importlib.util.spec_from_file_location('validate_straight_lookahead',Path(__file__).with_name('validate_straight_lookahead.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def base():
    return dict(corner_max_error_m=.02,straight_max_error_m=.1,
                straight=dict(lateral_rms_m=.02),corner=dict(lateral_rms_m=.01,saturation_fraction=0.,rms=.1),
                corner_recovery_seconds=[.5],curve_lookahead_mismatch_steps=0)


def test_micrometre_difference_alone_is_not_clear_degradation():
    before=base();after=copy.deepcopy(before);after['corner_max_error_m']+=.000002
    assert not m.assess(before,after)


def test_peak_rms_saturation_recovery_and_curve_mode_are_checked_together():
    before=base();after=copy.deepcopy(before)
    after.update(corner_max_error_m=.04,curve_lookahead_mismatch_steps=1,
                 corner_recovery_seconds=[1.])
    after['corner'].update(lateral_rms_m=.02,saturation_fraction=.1,rms=.2)
    assert set(m.assess(before,after))=={'corner_max_error_m','corner_lateral_rms',
        'corner_saturation','corner_recovery','curve_lookahead','corner_steering_rms'}


def test_missing_corner_recovery_cannot_pass():
    before=base();after=copy.deepcopy(before);after['corner_recovery_seconds']=[None]
    assert 'corner_recovery' in m.assess(before,after)


def test_clear_straight_lateral_rms_degradation_is_not_hidden_by_smooth_steering():
    before=base();after=copy.deepcopy(before);after['straight']['lateral_rms_m']=.03
    assert 'straight_lateral_rms' in m.assess(before,after)
