"""The offline model must actually sample curves before judging corner regression."""
import importlib.util
from pathlib import Path

spec=importlib.util.spec_from_file_location('compare_straight_lookahead',Path(__file__).with_name('compare_straight_lookahead.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def test_corner_model_reports_nonzero_curve_samples_and_checks_release():
    result=m.simulate(m.road(10.,-1),True)
    assert result['corner']['samples']>0
    assert result['straight']['samples']>0
    assert result['extended_steps']>0
    assert result['corner_max_error_m']<2


def test_global_reference_error_uses_segments_behind_clipped_local_start():
    points=[[float(i),0.,0.] for i in range(21)]
    distance,heading=m.reference_error(points,9.98,.01,10)
    assert abs(distance-.01)<1e-12
    assert heading==0


def test_curve_intervals_find_both_turns_with_straight_between_them():
    from validate_straight_lookahead import s_road
    intervals=m.curve_intervals(s_road())
    assert len(intervals)==2
    assert intervals[1][0]-intervals[0][1]>100
