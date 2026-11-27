from dataclasses import replace
import numpy as np
import pytest
from edgenode_perception.lidar_obstacles import LidarObstacleConfig,filter_points as reference
from edgenode_dynamic_overtake.exact_point_filter import filter_points,detector_variant


@pytest.mark.parametrize('keep_ground',[False,True])
@pytest.mark.parametrize('height_filter',[False,True])
@pytest.mark.parametrize('dtype',[np.float32,np.float64])
def test_exact_points_order_boundary_and_nonfinite_oracle(keep_ground,height_filter,dtype):
    cfg=replace(LidarObstacleConfig(),obstacle_height_filter_enabled=height_filter)
    rng=np.random.default_rng(2026112206)
    xyz=rng.uniform([-70.,-40.,-4.],[100.,40.,6.],size=(10000,3)).astype(dtype)
    boundaries=np.array([[cfg.roi_min_x,0.,1.],[cfg.roi_max_x,0.,1.],
        [5.,cfg.roi_min_y,1.],[5.,cfg.roi_max_y,1.],
        [5.,0.,cfg.ground_z_threshold],[5.,0.,cfg.obstacle_max_z_m],
        [cfg.self_mask_min_x,0.,1.],[cfg.self_mask_max_x,0.,1.],
        [0.,cfg.self_mask_half_width_y,1.],[cfg.near_origin_radius_m,0.,1.],
        [np.nan,0.,1.],[0.,np.inf,1.],[0.,0.,-np.inf]],dtype=dtype)
    xyz=np.concatenate([xyz,boundaries]);before=xyz.copy()
    expected=reference(xyz,cfg,keep_ground=keep_ground)
    actual=filter_points(xyz,cfg,keep_ground=keep_ground)
    assert actual.dtype==expected.dtype
    assert actual.tobytes()==expected.tobytes()
    np.testing.assert_array_equal(xyz,before)


@pytest.mark.parametrize('points',[[],np.empty((0,4)),[[1.,2.]],np.ones(3)])
def test_empty_and_invalid_shape_same_as_reference(points):
    cfg=LidarObstacleConfig()
    if np.asarray(points).size:
        with pytest.raises(ValueError):reference(points,cfg)
        with pytest.raises(ValueError):filter_points(points,cfg)
    else:np.testing.assert_array_equal(filter_points(points,cfg),reference(points,cfg))


def test_variant_does_not_mutate_reference_namespace():
    def detector(points,config):return filter_points(points,config)
    before=detector.__globals__.copy();variant=detector_variant(detector)
    assert detector.__globals__==before
    assert variant is not detector
