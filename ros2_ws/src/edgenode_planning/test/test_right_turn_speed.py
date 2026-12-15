import math
import pytest

from edgenode_planning.speed_planner import (
    SpeedPlanner,
    RouteSpeedProfile,
)


def make_profile(curvature):
    planner = SpeedPlanner(
        cruise_speed_kmh=60.,
        curve_speed_kmh=25.,
        sharp_curve_speed_kmh=3.5,
        curve_curvature_threshold=0.025,
        sharp_curvature_threshold=0.07,
    )

    profile = RouteSpeedProfile.__new__(RouteSpeedProfile)
    profile.samples = [
        (20., curvature, 3.5),
    ]

    return planner, profile


@pytest.mark.parametrize('curvature', [0.07, 0.10, 0.15, 0.20])
def test_authorized_turn_physical_speed(curvature):
    planner, profile = make_profile(curvature)

    speed, _ = profile.preview(
        20., planner, turn=(10., 30.)
    )

    expected = 3.6 * math.sqrt(1.25 / curvature)

    assert speed == pytest.approx(expected)
    assert 3.5 < speed <= 20.


def test_unauthorized_turn_preserves_low_speed():
    planner, profile = make_profile(0.10)

    speed, _ = profile.preview(20., planner)

    assert speed == pytest.approx(3.5)


def test_infeasible_steering_preserves_low_speed():
    planner, profile = make_profile(0.30)

    speed, _ = profile.preview(
        20., planner, turn=(10., 30.)
    )

    assert speed == pytest.approx(3.5)


def test_turn_permission_does_not_affect_other_curve():
    planner, profile = make_profile(0.10)

    speed, _ = profile.preview(
        20., planner, turn=(30., 50.)
    )

    assert speed == pytest.approx(3.5)


def test_turn_exit_restores_cruise():
    planner, profile = make_profile(0.10)

    speed, _ = profile.preview(33., planner)

    assert speed == pytest.approx(60.)


def test_approach_speed_decreases_progressively():
    planner, profile = make_profile(0.10)

    speeds = [
        profile.preview(
            progress, planner, turn=(10., 30.)
        )[0]
        for progress in (-30., -20., -10., 0., 10., 20.)
    ]

    assert all(
        a >= b for a, b in zip(speeds, speeds[1:])
    )
    assert speeds[0] > speeds[-1]
    assert speeds[-1] == pytest.approx(
        3.6 * math.sqrt(1.25 / 0.10)
    )
