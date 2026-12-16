"""A real MORAI threshold-crossing road patch must not become an obstacle."""
from dataclasses import replace
import json
import math
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree

from edgenode_perception.lidar_obstacles import (
    LidarObstacleConfig,_seeded_ground,detect_clusters,gravity_ground_heights)


def patch():
    return np.asarray(json.loads((Path(__file__).parent/'fixtures/kcity_road_threshold_patch.json').read_text())['xyz'])


def config(**kwargs):
    return LidarObstacleConfig(roi_min_x=-8.,roi_max_x=100.,roi_min_y=-40.,roi_max_y=40.,
        oriented_footprints=True,ground_plane_filter_enabled=True,**kwargs)


def test_actual_road_patch_crosses_fixed_cut_but_is_continuous_ground():
    xyz=patch();c=config();stats={}
    assert len(detect_clusters(xyz,replace(c,ground_plane_filter_enabled=False)))==1
    assert detect_clusters(xyz,c,diagnostics=stats)==[]
    assert stats['ground_seed_points']>=5 and stats['ground_clusters_rejected']==1


def test_raised_roof_and_low_obstacle_above_same_ground_are_retained():
    for height in (.2,.7,1.4):
        # Original road height is about -0.98m here. A 20cm raised surface
        # must survive even when its own returns are perfectly planar.
        solid=np.array([(x,y,-.98+height) for x in (54.,54.3,54.6)
                        for y in (-20.,-19.7,-19.4)])
        clusters=detect_clusters(np.r_[patch(),solid],config())
        assert clusters and any(c.point_count>=len(solid) for c in clusters)


def test_world_tile_removes_ground_strip_joined_to_raised_structure_only():
    # One 3-D radius component crosses several world tiles: a threshold-
    # crossing road strip is chained to a raised structure.  Component-level
    # fitting must retain the structure, while the independently tiled road
    # support is allowed to prove itself continuous with excluded ground.
    low=np.array([(x,0.,-.98) for x in np.arange(3.2,6.,.35)])
    ramp=np.array([(x,0.,-.98+(x-6.)*.16)
                   for x in np.arange(6.,9.2,.35)])
    seeds=np.array([(x,y,-1.02) for x in np.arange(3.,9.5,.25)
                    for y in (-.3,.3)])
    stats={};patches=[]
    clusters=detect_clusters(np.r_[seeds,low,ramp],config(
        footprint_tile_size_m=3.,tiled_minimum_area_bounds=True),
        diagnostics=stats,cluster_points=patches,
        footprint_tile_pose=(0.,0.,0.))
    assert clusters and stats['ground_clusters_rejected']==0
    assert stats['ground_patches_rejected']>=1
    assert any(np.max(points[:,2])>-.7 for points in patches)
    assert not any(np.max(points[:,2])<-.9 and np.max(points[:,0])<6.
                   for points in patches)


def test_no_ground_seeds_never_turn_a_flat_object_into_empty_space():
    solid=np.array([(10.+i*.1,1.+j*.1,-.5) for i in range(3) for j in range(3)])
    assert len(detect_clusters(solid,config()))==1


def test_ambiguous_plane_retains_candidate():
    xyz=patch().copy()
    selected=np.flatnonzero(xyz[:,2]>-1.)
    xyz[selected[::2],2]+=.15
    assert detect_clusters(xyz,config())


def test_actual_roll_pitch_road_patch_is_not_an_obstacle():
    data=json.loads((Path(__file__).parent/'fixtures/kcity_tilted_road_patch.json').read_text())
    raw=np.asarray(data['xyz']);leveled=gravity_ground_heights(raw,data['roll_rad'],data['pitch_rad'])
    assert len(detect_clusters(raw,config()))==3
    assert detect_clusters(leveled,config())==[]
    np.testing.assert_array_equal(raw[:,:2],leveled[:,:2])
    # An elevated object remains present in this same tilted sensor frame.
    import math
    r,p=data['roll_rad'],data['pitch_rad']
    object_points=np.array([(x,y,(-.4+math.sin(p)*x-math.cos(p)*math.sin(r)*y)/(math.cos(p)*math.cos(r)))
        for x in (54.,54.3,54.6) for y in (-20.,-19.7,-19.4)])
    assert detect_clusters(gravity_ground_heights(np.r_[raw,object_points],r,p),config())


def _reference_seeded_ground(selected,ground,c):
    distances=cKDTree(selected[:,:2]).query(ground[:,:2],k=1,
        distance_upper_bound=np.nextafter(c.ground_plane_neighbor_m,math.inf))[0]
    near=np.flatnonzero(distances<=c.ground_plane_neighbor_m)
    if len(near)<c.ground_plane_min_seed_points:return False
    seeds=ground[near];combined=np.concatenate((selected,seeds))
    weights=np.r_[np.full(len(selected),1/math.sqrt(len(selected))),
                  np.full(len(seeds),1/math.sqrt(len(seeds)))]
    design=np.c_[combined[:,:2],np.ones(len(combined))]
    coefficient,_,rank,_=np.linalg.lstsq(
        design*weights[:,None],combined[:,2]*weights,rcond=None)
    if rank<3 or np.linalg.norm(coefficient[:2])>c.ground_plane_max_slope:return False
    return bool(np.max(np.abs(combined[:,2]-design@coefficient))
                <=c.ground_plane_tolerance_m)


def test_seeded_ground_prefilter_is_identical_to_full_ground_query():
    rng=np.random.default_rng(5370);c=config()
    for selected_count in (1,3,40,64,65,80,500):
        ground=np.c_[rng.uniform((-10.,-8.),(70.,8.),(600,2)),
                     rng.normal(-1.02,.01,600)]
        center=rng.uniform((0.,-5.),(60.,5.))
        selected=np.c_[center+rng.normal(0.,.4,(selected_count,2)),
                       rng.normal(-.98,.04,selected_count)]
        assert _seeded_ground(selected,ground,cKDTree(ground[:,:2]),c) == \
            _reference_seeded_ground(selected,ground,c)


def test_actual_overhead_structure_is_outside_vehicle_height_but_car_remains():
    data=json.loads((Path(__file__).parent/'fixtures/kcity_overhead_patch.json').read_text())
    level=gravity_ground_heights(np.asarray(data['xyz']),data['roll_rad'],data['pitch_rad'])
    assert any(c.center_xyz[2]>5. for c in detect_clusters(level,config()))
    c=replace(config(),obstacle_height_filter_enabled=True)
    assert not detect_clusters(level,c)
    vehicle=np.array([(20.+i*.1,0.+j*.1,z) for i in range(3) for j in range(3) for z in (-.6,.2,.6)])
    assert detect_clusters(np.r_[level,vehicle],c)
