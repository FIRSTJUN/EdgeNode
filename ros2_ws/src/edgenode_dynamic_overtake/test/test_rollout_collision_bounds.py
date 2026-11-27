from copy import deepcopy
from types import SimpleNamespace
from dataclasses import replace
import math
import numpy as np
import pytest
from edgenode_planning.static_obstacle_planner import StaticObstaclePlanner,AvoidanceConfig
from edgenode_planning.vehicle_geometry import sonata_geometry
from edgenode_dynamic_overtake.rollout_collision_bounds import RolloutCollisionBounds


def planner():
    p=StaticObstaclePlanner.__new__(StaticObstaclePlanner)
    p.body=sonata_geometry();p.config=replace(AvoidanceConfig(),native_obstacle_geometry=True)
    p._obstacle_bounds={};p._min_clearance=math.inf;p._check_phase='PP_ROLLOUT';p._collision_context={}
    return p


def square(x,y,r=.2):return((x-r,y-r),(x+r,y-r),(x+r,y+r),(x-r,y+r))


def compare(obstacles,poses):
    original=planner();fast=planner();work=RolloutCollisionBounds(obstacles)
    for first,second in poses:
        a=original._obstacle_safety(first,second,obstacles)
        b=work.evaluate(fast,first,second,obstacles,None,fast._obstacle_safety)
        assert a==b
        assert original._min_clearance==fast._min_clearance
        assert original._collision_context==fast._collision_context
    return work


@pytest.mark.parametrize('seed',range(10))
def test_same_scalar_collision_order_context_and_exact_minimum(seed):
    rng=np.random.default_rng(20261123+seed)
    obstacles=tuple(square(float(x),float(y),float(r))for x,y,r in rng.uniform([-60.,-30.,.01],[60.,30.,1.],(90,3)))
    before=deepcopy(obstacles)
    poses=[((float(x),float(y),float(yaw)),(float(x+.15),float(y+.01),float(yaw+.002)))
           for x,y,yaw in rng.uniform([-3.,-2.,-.15],[3.,2.,.15],(20,3))]
    work=compare(obstacles,poses)
    assert obstacles==before
    assert work.scalar_pairs<work.original_pairs


@pytest.mark.parametrize('offset',[-1e-9,0.,1e-9])
def test_boundary_clearance_and_first_failure_after_a_far_prefix(offset):
    obstacles=(square(40.,0.),square(-30.,10.),square(4.,1.7+offset),square(0.,0.),square(0.,1.4))
    compare(obstacles,[((0.,0.,0.),(.05,0.,0.))])


def test_far_after_reference_failure_does_not_change_diagnostic_minimum():
    # Axle reference can fail before body contact; later far solids must not
    # contribute a smaller (but still safe) body lower bound to that result.
    obstacles=(square(-1.6,0.,.05),square(3.,1.9,.02),square(1.,3.,.1))
    compare(obstacles,[((0.,0.,0.),(.05,0.,0.))])


def test_empty_and_large_coordinates_take_original_path_without_new_failure():
    compare((),[((0.,0.,0.),(.1,0.,0.))])
    compare((square(1e8,0.),),[((0.,0.,0.),(.1,0.,0.))])


def test_obstacle_batch_identity_changes_cannot_reuse_previous_bounds():
    old=(square(50.,0.),);new=(square(0.,0.),);p=planner();work=RolloutCollisionBounds(old)
    result=work.evaluate(p,(0.,0.,0.),(.1,0.,0.),new,None,p._obstacle_safety)
    assert result=='BODY_COLLISION'
    assert work.calls==0


def test_mutable_nested_inputs_use_original_so_in_place_changes_cannot_go_stale():
    piece=[list(p)for p in square(50.,0.)];obstacles=(piece,)
    p=planner();work=RolloutCollisionBounds(obstacles)
    assert work.evaluate(p,(0.,0.,0.),(.1,0.,0.),obstacles,None,p._obstacle_safety)==''
    piece[:]=[list(p)for p in square(0.,0.)]
    assert work.evaluate(p,(0.,0.,0.),(.1,0.,0.),obstacles,None,p._obstacle_safety)=='BODY_COLLISION'
    assert work.calls==0


def test_large_map_coordinates_and_equal_far_bounds_keep_exact_scalar_minimum():
    origin=1e6
    obstacles=tuple(square(origin+x,origin+y)for x,y in [(15.,3.),(-15.,3.),(30.,0.),(60.,-20.)])
    compare(obstacles,[((origin,origin,0.),(origin+.1,origin,0.)),
                       ((origin+.2,origin+.001,.01),(origin+.3,origin+.002,.011))])
