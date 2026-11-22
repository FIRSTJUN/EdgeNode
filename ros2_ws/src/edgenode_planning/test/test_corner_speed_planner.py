"""Offline dynamics tests; no ROS publishers or live driving."""
import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from edgenode_planning.corner_speed_planner import CornerSpeedPlanner, SpeedSlewLimiter
from edgenode_planning.planning_node import PlanningNode


def straight(length=200):
    return [[float(x),0.,0.] for x in range(length+1)]


def circle(radius, angle=1.5):
    return [[radius*math.sin(i*.01), radius*(1-math.cos(i*.01)),0.]
            for i in range(int(angle/.01)+1)]


def road(approach=80, radius=10):
    return straight(approach)+[[approach+p[0],p[1],0.] for p in circle(radius)[1:]]


def test_long_straight_retains_50_kmh():
    result = CornerSpeedPlanner().plan(straight(), 0., straight(20), 50.)
    assert result['target_speed_kmh'] == pytest.approx(50)


@pytest.mark.parametrize('radius', [100.,40.,10.,6.])
@pytest.mark.parametrize('sign', [-1,1])
def test_continuous_corner_limit_respects_lateral_acceleration_for_both_turns(radius,sign):
    points = [[x,sign*y,z] for x,y,z in circle(radius)]
    result = CornerSpeedPlanner().profile(points,0.,50.)
    expected = min(50.,math.sqrt(1.5*radius)*3.6)
    assert result['target_speed_kmh'] == pytest.approx(expected, rel=.03)
    speed = result['target_speed_kmh']/3.6
    assert speed*speed/radius <= 1.5*1.03


def test_corner_beyond_local_path_is_seen_before_braking_distance_runs_out():
    planner = CornerSpeedPlanner()
    points = road()
    far = planner.plan(points,0.,straight(20),50.)
    approach = planner.plan(points,30.,straight(20),50.)
    near = planner.profile(points,75.,50.)
    assert far['target_speed_kmh'] == 50
    assert near['target_speed_kmh'] < approach['target_speed_kmh'] < 50
    assert approach['limiting_distance_m'] > 20  # existing steering horizon
    reaction = 50/3.6+5+2
    allowed_sq = (approach['corner_speed_kmh']/3.6)**2+2*1.5*max(0,approach['limiting_distance_m']-reaction)
    assert (approach['target_speed_kmh']/3.6)**2 <= allowed_sq+1e-6


def test_preview_automatically_covers_full_braking_distance():
    result = CornerSpeedPlanner(preview=10).profile(straight(300),0.,50.)
    assert result['preview_distance_m'] > 80


def test_more_conservative_dynamics_start_deceleration_earlier():
    points = road(approach=60)
    gentle = CornerSpeedPlanner(decel=.7).profile(points,0.,50.)
    strong = CornerSpeedPlanner(decel=2.).profile(points,0.,50.)
    assert gentle['target_speed_kmh'] < strong['target_speed_kmh']


def test_local_geometry_also_limits_speed():
    result = CornerSpeedPlanner().plan(straight(),0.,circle(10),50.)
    assert result['target_speed_kmh'] < 15


def test_no_fixed_25_or_3point5_speed_plateaus():
    speeds = [CornerSpeedPlanner().profile(circle(r),0.,50.)['target_speed_kmh']
              for r in (10.,20.,30.)]
    assert speeds[0] < speeds[1] < speeds[2]
    assert all(not math.isclose(v,3.5) and not math.isclose(v,25) for v in speeds)


@pytest.mark.parametrize('kwargs', [dict(lateral_accel=0),dict(decel=-1),dict(preview=float('nan')),
                                    dict(response_time=-1),dict(spacing=0)])
def test_invalid_configuration_fails_closed(kwargs):
    assert CornerSpeedPlanner(**kwargs).profile(straight(),0.,50.) is None


@pytest.mark.parametrize('points', [[],[[0,0,0]]*3, [[0,0,0],[1,0,0],[float('nan'),0,0]],
                                   [[0,0,0],[1,0,0],[0,0,0]]])
def test_invalid_and_reversing_geometry_fails_closed(points):
    assert CornerSpeedPlanner().profile(points,0.,50.) is None


def test_limit_caps_both_straight_and_corner_and_inputs_are_unchanged():
    points = circle(10)
    before = [list(p) for p in points]
    assert CornerSpeedPlanner().profile(points,0.,.8)['target_speed_kmh'] == pytest.approx(.8)
    assert points == before


def test_slew_acceleration_and_smooth_normal_braking():
    limiter = SpeedSlewLimiter(acceleration=.8,deceleration=1.5)
    assert limiter.limit(50,1_000_000_000) == 0
    last = 0
    for i in range(1,101):
        speed = limiter.limit(50,1_000_000_000+i*100_000_000)
        assert 0 <= (speed-last)/3.6 <= .8*.1+1e-9
        last = speed
    for i in range(101,111):
        desired = last-1.5*.1*3.6
        speed = limiter.limit(desired,1_000_000_000+i*100_000_000)
        assert speed == pytest.approx(desired)
        assert not limiter.safety_override
        last = speed


def test_abrupt_hard_limit_stop_and_clock_gap_take_precedence_over_slew():
    limiter = SpeedSlewLimiter()
    limiter.limit(50,1_000_000_000)
    for i in range(1,101): limiter.limit(50,1_000_000_000+i*100_000_000)
    assert limiter.limit(0,11_100_000_000) == 0
    assert limiter.safety_override
    limiter.reset()
    assert limiter.limit(50,11_200_000_000) == 0
    assert limiter.limit(50,15_000_000_000) == 0


def test_node_replaces_legacy_fixed_speed_and_preserves_mode():
    params = dict(corner_lateral_accel_mps2=1.5,corner_deceleration_mps2=1.5,
        corner_preview_distance_m=100.,corner_response_time_sec=1.,corner_braking_buffer_m=5.,
        max_drive_speed_kmh=50.,cruise_speed_kmh=50.)
    node = SimpleNamespace(get_parameter=lambda name:SimpleNamespace(value=params[name]),
                           _route_result={'points':circle(10)}, _progress_arc_m=0.)
    old = dict(target_speed_kmh=3.5,speed_mode='SHARP_CURVE')
    result = PlanningNode.apply_corner_speed(node,old,circle(10))
    assert 10 < result['target_speed_kmh'] < 15
    assert result['speed_mode'] == 'SHARP_CURVE'
    assert old['target_speed_kmh'] == 3.5
    params['max_drive_speed_kmh'] = .8
    assert PlanningNode.apply_corner_speed(node,old,circle(10))['target_speed_kmh'] == pytest.approx(.8)
    assert PlanningNode.apply_corner_speed(node,None,circle(10)) is None
    assert PlanningNode.apply_corner_speed(node,dict(target_speed_kmh=0.),circle(10))['target_speed_kmh'] == 0
    for bad in (-1., float('nan'), float('inf')):
        assert PlanningNode.apply_corner_speed(node,dict(target_speed_kmh=bad),circle(10)) is None


def test_offline_envelope_following_brakes_before_corner_and_recovers_on_straight():
    # Ideal longitudinal follower tests the planned envelope, not MORAI PID tracking.
    planner = CornerSpeedPlanner()
    points = road(100,20)
    points += [[points[-1][0]+i*.1,points[-1][1]+i*2.,0.] for i in range(1,61)]
    arc, speed = 0., 50/3.6
    speeds = []
    for _ in range(1200):
        result = planner.profile(points,arc,50.)
        if result is None: break
        target = result['target_speed_kmh']/3.6
        old = speed
        speed = min(target, speed+.8*.05)
        # With initial feasible conditions, the envelope does not demand abrupt braking.
        assert old-speed <= 1.5*.05+.03
        speeds.append(speed*3.6)
        arc += speed*.05
        if arc > 155: break
    assert max(speeds) == pytest.approx(50)
    assert min(speeds) < 22


def test_two_vertex_straight_route_remains_usable_after_resampling():
    result = CornerSpeedPlanner().profile([[0.,0.,0.],[100.,0.,0.]],0.,50.)
    assert result['target_speed_kmh'] == 50


def test_extreme_finite_cap_fails_closed_instead_of_overflowing():
    assert CornerSpeedPlanner().profile(straight(),0.,1e308) is None


def test_telemetry_identifies_the_actual_limiting_path_without_altering_envelope():
    planner = CornerSpeedPlanner()
    global_points,local_points = straight(),circle(10)
    glob = planner.profile(global_points,0.,50.)
    loc = planner.profile(local_points,0.,50.)
    result = planner.plan(global_points,0.,local_points,50.)
    assert result['target_speed_kmh'] == min(glob['target_speed_kmh'],loc['target_speed_kmh'])
    assert result['limiting_source'] == 'local'
    assert result['limiting_corner_speed_kmh'] == loc['corner_speed_kmh']
    assert result['global_max_curvature'] == 0


@pytest.mark.parametrize('points', [straight(),circle(10),road()])
def test_spatial_diagnostic_fields_do_not_change_raw_braking_envelope(points):
    planner=CornerSpeedPlanner()
    glob=planner.profile(points,0.,50.)
    loc=planner.profile(points,0.,50.)
    result=planner.plan(points,0.,points,50.)
    assert result['target_speed_kmh']==min(glob['target_speed_kmh'],loc['target_speed_kmh'])
    assert result['global_max_curvature']==glob['max_curvature']
    assert result['local_max_curvature']==loc['max_curvature']
    assert result['straight_curvature_spacing_m']==3.
    assert result['straight_support_m']<=glob['preview_distance_m']
