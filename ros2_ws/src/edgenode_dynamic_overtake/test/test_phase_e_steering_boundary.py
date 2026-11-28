import math
from types import SimpleNamespace

from edgenode_dynamic_overtake.planner import DynamicPlanner
from edgenode_planning.lane_geometry import PolylineIndex
from edgenode_planning.static_obstacle_planner import AvoidanceConfig
from edgenode_planning.vehicle_geometry import sonata_geometry


def planner(tolerance_rad):
    owner=DynamicPlanner.__new__(DynamicPlanner)
    owner.config=AvoidanceConfig()
    owner.measured_steering_recovery_tolerance_rad=tolerance_rad
    owner._entry_context={}
    return owner


def curvature(owner,wheel_angle_rad):
    return math.tan(wheel_angle_rad)/owner.config.wheelbase_m


def test_d_default_keeps_exact_measured_curvature_limit():
    owner=planner(0.)
    limit=owner.config.max_wheel_angle_rad*owner.config.max_front_steer_normalized
    assert owner._actual_curvature_admissible(curvature(owner,limit))
    assert not owner._actual_curvature_admissible(curvature(owner,limit+1e-6))


def test_e_tolerance_only_admits_unmodified_near_limit_readback():
    tolerance=math.radians(.05)
    owner=planner(tolerance)
    limit=owner.config.max_wheel_angle_rad*owner.config.max_front_steer_normalized
    actual=curvature(owner,limit+tolerance*.5)
    assert owner._actual_curvature_admissible(actual)
    record=owner._entry_context['measured_steering_recovery']
    assert record['actual_curvature_m_inv']==actual
    assert record['unmodified_rollout'] is True
    assert not owner._actual_curvature_admissible(
        curvature(owner,limit+tolerance+1e-6))


def road_entry_owner(early):
    owner=DynamicPlanner.__new__(DynamicPlanner)
    owner.config=SimpleNamespace(
        entry_start_offsets_m=(0.,2.,4.),obstacle_margin_m=.25,
        transition_lengths_m=(12.,16.,20.))
    owner.body=sonata_geometry()
    owner.complete_offset_search=True
    owner.early_road_offset_entry=early
    owner._entry_onset_floor_xy=None
    owner._entry_lengths=lambda:(8.,10.,12.,14.,16.,18.,20.,22.,24.)
    owner._map_sweep_reason=lambda *args:''
    owner._body_geometry=lambda *args:None
    owner.network=SimpleNamespace(boundaries=None)
    original=tuple((float(x),0.,0.) for x in range(81))
    adjacent=tuple((float(x),3.,0.) for x in range(81))
    pair=SimpleNamespace(original=original,adjacent=adjacent,
        original_index=PolylineIndex(original),
        at=lambda station:{'adjacent_s':station})
    return owner,pair


def test_e_early_offset_order_changes_only_finite_candidate_priority():
    legacy,pair=road_entry_owner(False)
    early,_=road_entry_owner(True)
    old=legacy._road_entry_offsets(pair,0.,25.)
    new=early._road_entry_offsets(pair,0.,25.)
    assert set(old)==set(new)
    assert old==tuple(reversed(new))
    assert new[0]==0. and old[0]>new[0]


def test_e_minimum_transition_filters_candidates_without_relaxing_gates():
    owner,_=road_entry_owner(True)
    owner.minimum_road_offset_transition_m=20.
    assert owner._road_entry_lengths()==(20.,22.,24.)
