"""원래 inclusive 반경의 seed 집합·순서와 전체 검출 결과 보존."""
import dataclasses
import math
import subprocess
import sys
import numpy as np
import pytest
from scipy.spatial import cKDTree
from edgenode_perception.lidar_obstacles import LidarObstacleConfig,_seeded_ground
from edgenode_dynamic_overtake.ground_neighbors import (
    bounded_ground_indices,seed_indices,seeded_ground,detector_variant)
from edgenode_dynamic_overtake.throughput_roof import detect_clusters


def original_indices(selected,ground,radius):
    d=cKDTree(selected[:,:2]).query(ground[:,:2],k=1,distance_upper_bound=np.nextafter(radius,math.inf))[0]
    return np.flatnonzero(d<=radius)


@pytest.mark.parametrize('radius',[.1,.8,1.5])
@pytest.mark.parametrize('offset',[-60.,0.,60.])
def test_full_seed_membership_and_original_row_order_match_nearest_search(radius,offset):
    rng=np.random.default_rng(97)
    selected=np.c_[rng.uniform(-5,5,(1000,2))+offset,np.zeros(1000)]
    ground=np.c_[rng.uniform(-10,10,(2000,2))+offset,np.zeros(2000)]
    assert np.array_equal(seed_indices(selected,ground,radius),original_indices(selected,ground,radius))


@pytest.mark.parametrize('offset',[-100.,0.,100.])
def test_rounding_and_exact_radius_boundary_use_original_predicate(offset):
    radius=.8;selected=np.array([[offset,offset,0.],[offset,offset,1.]])
    values=[np.nextafter(radius,-math.inf),radius,np.nextafter(radius,math.inf),radius+1e-8]
    ground=np.array([[offset+v,offset,0.]for v in values]+[[offset,offset-v,0.]for v in values])
    assert np.array_equal(seed_indices(selected,ground,radius),original_indices(selected,ground,radius))


def test_no_seeds_and_unusual_supported_by_original_fallback():
    selected=np.array([[0.,0.,0.]])
    assert len(seed_indices(selected,np.empty((0,3)),.8))==0
    ground=np.array([[0.,0.,0.],[1e-7,0.,0.]])
    assert np.array_equal(seed_indices(selected,ground,1e-8),original_indices(selected,ground,1e-8))


def test_bounded_ground_index_matches_full_scan_and_restores_row_order():
    rng=np.random.default_rng(981)
    ground=np.c_[rng.uniform(-60,10,27039),rng.uniform(-15,15,27039),
                 rng.uniform(-2,-1,27039)]
    for _ in range(50):
        low=rng.uniform((-61,-16),(-5,5))
        high=low+rng.uniform((.01,.01),(20.,8.))
        expected=np.flatnonzero(np.all(
            (ground[:,:2]>=low)&(ground[:,:2]<=high),axis=1))
        actual=bounded_ground_indices(ground,low,high)
        assert np.array_equal(actual,expected)


def test_bounded_ground_index_rebuilds_for_each_new_frame():
    first=np.array([[2.,0.,0.],[0.,0.,0.],[1.,0.,0.]])
    second=np.array([[5.,0.,0.],[-2.,0.,0.],[4.,0.,0.]])
    low=np.array((-.5,-1.));high=np.array((2.5,1.))
    assert np.array_equal(bounded_ground_indices(first,low,high),[0,1,2])
    assert np.array_equal(bounded_ground_indices(second,low,high),[])


@pytest.mark.parametrize('elevation',[0.,.2])
def test_equal_plane_weights_rank_and_all_point_residuals_are_unchanged(elevation):
    rng=np.random.default_rng(98);config=LidarObstacleConfig(ground_plane_filter_enabled=True)
    for _ in range(20):
        selected=np.c_[rng.uniform(-1,1,(30,2)),np.full(30,elevation)]
        ground=np.c_[rng.uniform(-3,3,(500,2)),np.zeros(500)]
        assert seeded_ground(selected,ground,None,config)==_seeded_ground(selected,ground,None,config)


@pytest.mark.parametrize('elevation',[-.8,-1.4])
def test_complete_detector_preserves_clusters_points_bounds_and_statistics(elevation):
    rng=np.random.default_rng(99)
    config=LidarObstacleConfig(native_geometry=True,ground_plane_filter_enabled=True,
        oriented_footprints=True,clipped_footprints=True,footprint_tile_size_m=3.,
        tiled_minimum_area_bounds=True,min_cluster_points=5)
    points=np.r_[rng.uniform((-4.,-2.,elevation),(4.,2.,elevation+.05),(3000,3)),
                 rng.uniform((-30.,-10.,-1.5),(30.,10.,-1.4),(8000,3))]
    a={};b={};old=detect_clusters(points,config,diagnostics=a,footprint_tile_pose=(202.,1490.,.3))
    new=detector_variant(detect_clusters)(points,config,diagnostics=b,footprint_tile_pose=(202.,1490.,.3))
    assert [dataclasses.asdict(v)for v in old]==[dataclasses.asdict(v)for v in new]
    assert a==b


@pytest.mark.parametrize('selected',[False,True])
def test_real_ros_detector_declares_option_once_and_keeps_original_source_gates(selected):
    script=f'''import rclpy
from edgenode_dynamic_overtake.throughput_roof_node import ThroughputRoofPerceptionNode
rclpy.init(args=['--ros-args','-r','__node:=rear_lidar_obstacle_node','--params-file',
 '/workspace/config/s4_d/perception_rear.yaml','-p','d_native_ground_neighbors:={str(selected).lower()}'],domain_id=119)
n=ThroughputRoofPerceptionNode()
try:
 assert n.get_parameter('d_native_ground_neighbors').value is {selected!r}
 assert n.get_parameter('d_ground_neighbors_backend').value=={('ALL_ORIGINAL_GROUND_SEEDS_EXACT_RADIUS_V1'if selected else'ORIGINAL')!r}
 assert n._poses.max_gap_ns==250000000 and n._source_pair_wait_ns==250000000
 assert n.get_parameter('sensor_max_source_age_sec').value==.6
 assert n.count_publishers('/ctrl_cmd')==0
finally:n.destroy_node();rclpy.shutdown()
'''
    subprocess.run([sys.executable,'-c',script],check=True,capture_output=True,text=True)
