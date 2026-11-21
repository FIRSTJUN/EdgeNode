"""Every return and the preserved winning box/footprint floors must survive."""
import math
import subprocess
import sys
import numpy as np
import pytest
from shapely.geometry import Polygon,MultiPoint
from edgenode_perception import lidar_obstacles as original
from edgenode_dynamic_overtake import native_support_bounds as fast


def fixtures():
    rng=np.random.default_rng(20261122)
    return [np.array([[0.,0.]]),np.array([[0.,0.],[.00001,0.]]),
        np.c_[np.linspace(-2.,2.,51),np.zeros(51)],
        np.array([[-2.,-1.],[2.,-1.],[2.,1.],[-2.,1.]]),
        rng.normal(size=(400,2)),np.r_[rng.normal(size=(99,2))*.05,[[4.1,.03]]]]


@pytest.mark.parametrize('index',range(6))
@pytest.mark.parametrize('angle',[0.,.001,math.pi/4,1.37])
def test_original_hull_angle_ties_and_all_returns_keep_the_exact_winning_box(index,angle):
    xy=fixtures()[index];axes=np.array([[math.cos(angle),-math.sin(angle)],[math.sin(angle),math.cos(angle)]])
    xy=xy@axes+np.array([202.3,1476.8]);saved=xy.copy()
    old=original.oriented_bounds(xy,.05,native_geometry=True)
    new=fast.oriented_bounds(xy,.05,native_geometry=True)
    assert np.array_equal(new,old)
    assert np.array_equal(xy,saved)
    a=original.clipped_bounds(xy,old,.05);b=fast.clipped_bounds(xy,new,.05)
    assert len(a)==len(b)==8
    assert Polygon(a).hausdorff_distance(Polygon(b))<=1e-10
    assert Polygon(b).buffer(1e-10).covers(MultiPoint(xy))


def test_non_native_selection_and_input_validation_remain_explicit():
    xy=fixtures()[4]
    assert fast.oriented_bounds(xy,native_geometry=False)==original.oriented_bounds(xy,native_geometry=False)
    for invalid in [np.empty((0,2)),np.ones((3,3)),np.array([[float('nan'),0.]])]:
        with pytest.raises(ValueError):fast.oriented_bounds(invalid,native_geometry=True)
    with pytest.raises(ValueError):fast._bounds_native.ranges(np.ones((2,2),dtype=np.float32),np.eye(2))
    with pytest.raises(ValueError):fast._bounds_native.clip(np.ones((2,2)),np.ones((3,2)),.05)
    with pytest.raises(ValueError):fast.clipped_bounds(xy,original.oriented_bounds(xy),0.)


def test_full_detector_keeps_every_component_point_count_and_safety_footprint():
    rng=np.random.default_rng(94)
    first=np.c_[rng.uniform(4.,6.,400),rng.uniform(-.25,.25,400),rng.uniform(-.7,-.4,400)]
    second=np.c_[rng.uniform(12.,12.01,80),rng.uniform(2.,2.01,80),rng.uniform(-.8,-.7,80)]
    points=np.r_[first,second];cfg=original.LidarObstacleConfig(roi_max_x=20.,oriented_footprints=True,
        clipped_footprints=True,tiled_minimum_area_bounds=True,native_geometry=True,footprint_tile_size_m=3.)
    before=points.copy();new=fast.detector_variant(original.detect_clusters)
    a=original.detect_clusters(points,cfg,footprint_tile_pose=(202.,1476.,.17))
    b=new(points,cfg,footprint_tile_pose=(202.,1476.,.17))
    assert len(a)==len(b)>1 and np.array_equal(points,before)
    for x,y in zip(a,b):
        assert (x.center_xyz,x.point_count,x.component_id,x.min_xy,x.max_xy)==(y.center_xyz,y.point_count,y.component_id,y.min_xy,y.max_xy)
        assert Polygon(x.footprint_xy()).hausdorff_distance(Polygon(y.footprint_xy()))<=1e-10


def test_selected_detector_changes_only_its_own_process_and_keeps_original_pose_gate():
    script='''import rclpy
from edgenode_perception import lidar_obstacle_node as original
from edgenode_dynamic_overtake.throughput_roof_node import ThroughputRoofPerceptionNode
old=original.detect_clusters
rclpy.init(args=['--ros-args','-r','__node:=rear_lidar_obstacle_node','--params-file','/workspace/config/s4_d/perception_rear.yaml','-p','d_native_support_bounds:=true'],domain_id=118)
n=ThroughputRoofPerceptionNode()
try:
 assert original.detect_clusters is not old
 assert n.get_parameter('d_support_bounds_backend').value=='ALL_ORIGINAL_POINT_SUPPORTS_NATIVE_V1'
 assert n._poses.max_gap_ns==250000000 and n._source_pair_wait_ns==250000000
 assert n.get_parameter('sensor_max_source_age_sec').value==.6
 assert n.count_publishers('/ctrl_cmd')==0
finally:n.destroy_node();rclpy.shutdown()
'''
    subprocess.run([sys.executable,'-c',script],check=True,capture_output=True,text=True)
