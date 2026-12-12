"""Offline continuation of S4: production steering and braking speed envelope.

These models never initialize ROS or authorize a MORAI speed increase.
"""
import json
from pathlib import Path

import pytest

from edgenode_planning.speed_planner import SpeedPlanner
from test_speed_planner import curvature_profile_path


def speed_planner(**overrides):
    parameters = dict(cruise_speed_kmh=60., sharp_curve_speed_kmh=30.,
                      preview_distance_m=80., anticipatory=True)
    parameters.update(overrides)
    return SpeedPlanner(**parameters)


@pytest.mark.parametrize('curvature,mode,ceiling', [
    (0., 'NORMAL', 60.), (.05, 'NORMAL', 60.), (.12, 'SHARP_CURVE', 30.),
])
def test_current_curve_uses_configured_two_mode_target(curvature, mode, ceiling):
    points = curvature_profile_path([(curvature, 80., .25)])
    result = speed_planner().plan(points, measured_speed_kmh=50.)
    assert result['speed_mode'] == mode
    assert 0. < result['target_speed_kmh'] <= ceiling + 1e-9
    assert result['target_speed_kmh'] == pytest.approx(ceiling)


@pytest.mark.parametrize('curvature', [.12])
def test_curve_approach_brakes_progressively_and_keeps_the_declared_envelope(curvature):
    planner = speed_planner()
    speeds = []
    for distance in (70., 50., 30., 15., 5., 0.):
        result = planner.plan(curvature_profile_path([(0., distance, .25), (curvature, 40., .25)]),
                              measured_speed_kmh=60.)
        speeds.append(result['target_speed_kmh'])
        if (result['target_speed_kmh'] < 60. and
                result['target_speed_kmh']>
                    result['constraint_speed_kmh']+1e-9):
            target=result['target_speed_kmh']/3.6
            limit=result['constraint_speed_kmh']/3.6
            required=target*.6+(target*target-limit*limit)/(2.*2.)
            assert required<=result['braking_constraint_distance_m']+1e-8
    assert speeds[0] == 60.
    assert speeds == sorted(speeds, reverse=True)
    assert speeds[-1] == pytest.approx(30.)


def test_normal_target_has_no_independent_admission_ceiling():
    recommendation = speed_planner().plan(curvature_profile_path([(0., 80., .5)]),
                                          measured_speed_kmh=15.)['target_speed_kmh']
    assert recommendation == 60.


def test_tracking_envelope_slows_the_basic_curve_and_recovers_to_sixty():
    planner = speed_planner(tracking_lateral_acceleration_mps2=1.5)
    curve = planner.plan(curvature_profile_path([(.02, 80., .25)]),
                         measured_speed_kmh=44.708)
    straight = planner.plan(curvature_profile_path([(0., 80., .25)]),
                            measured_speed_kmh=30.)
    assert curve['constraint_reason'] == 'TRACKING_CURVATURE'
    assert curve['target_speed_kmh'] == pytest.approx(3.6 * (1.5 / .02) ** .5)
    assert straight['target_speed_kmh'] == 60.


def test_recorded_short_corner_requests_braking_before_the_actual_tracking_failure():
    data = json.loads((Path(__file__).parent/'fixtures/kcity_short_corner_speed.json').read_text())
    result = speed_planner().plan(data['points'], measured_speed_kmh=data['measured_speed_kmh'])
    assert data['previous_recommendation_kmh'] == 50.
    assert result['speed_mode'] == 'SHARP_CURVE'
    assert 0. < result['target_speed_kmh'] <= 60.
    assert 0. < result['braking_constraint_distance_m'] < 5.


@pytest.mark.parametrize('height', [-1., 1.])
def test_anticipatory_turn_envelope_keeps_a_cancelling_point_spike_out_of_the_profile(height):
    points = [(i*.25, height if i == 160 else 0., 0.) for i in range(321)]
    result = speed_planner().plan(points, measured_speed_kmh=50.)
    assert result['speed_mode'] == 'NORMAL'
    assert result['target_speed_kmh'] == 60.


@pytest.mark.parametrize('curvature', [-.16, .16])
def test_curve_exit_waits_for_measured_steering_to_unwind_before_accelerating(curvature):
    points = curvature_profile_path([(0., 80., .5)])
    result = speed_planner().plan(points, measured_speed_kmh=7., measured_curvature=curvature)
    assert result['speed_mode'] == 'SHARP_CURVE'
    assert result['target_speed_kmh'] == pytest.approx(30.)
    assert speed_planner().plan(points, measured_speed_kmh=7., measured_curvature=0.)['target_speed_kmh'] == 60.
