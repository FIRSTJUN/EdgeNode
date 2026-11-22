"""Synthetic independent motion geometry, never real qualification."""
import math
from types import SimpleNamespace as S
import numpy as np
import pytest
from edgenode_perception.occupancy_tracking import CompensatedTracker,aligned_pose
from edgenode_perception.lidar_visibility import in_sensor_view


def model():
    return dict(range_error_bound_m=.001,localization_xy_error_bound_m=.001,
        localization_yaw_error_bound_rad=.00001,size_error_bound_m=.01,velocity_error_bound_mps=.001)


def observation(world,ego):
    c,s=math.cos(ego[2]),math.sin(ego[2]);r=np.array([[c,-s],[s,c]])
    xy=(np.asarray(world)-ego[:2])@r
    return dict(center=[*xy,1.],size=[1.,1.,1.],radius=.71)


def test_translating_rotating_ego_does_not_make_static_target_move():
    t=CompensatedTracker()
    for i in range(30):
        ego=np.array([i*.02,0.,i*.005]);r=t.update([observation([10.,5.],ego)],ego,100+i*.1,model())[0]
    assert r['motion_classification']=='STATIC_VERIFIED'
    np.testing.assert_allclose(r['map_velocity_mps'],[0,0],atol=1e-9)
    assert np.linalg.norm(r['relative_velocity_base_mps'])>.1
    assert r['measurement_uncertainty_valid'] and r['uncertainty_m']>0
    assert r['size_error_bound_m']>0 and r['surface_distance_lower_m']<r['range_m']


def test_real_motion_is_not_removed_with_ego_motion():
    t=CompensatedTracker()
    for i in range(30):
        ego=np.array([i*.02,0.,0.]);r=t.update([observation([10+i*.1,5.],ego)],ego,100+i*.1,model())[0]
    assert r['motion_classification']=='MOVING'
    assert r['motion_candidate']['speed_lower_mps']>.9


def test_short_history_ambiguity_and_loss_remain_unknown():
    t=CompensatedTracker();ego=np.array([0.,0.,0.])
    r=t.update([observation([10.,0.],ego)],ego,100.,model())[0]
    assert r['motion_classification']=='UNKNOWN'
    results=t.update([observation([10.05,0.],ego),observation([10.1,0.],ego)],ego,100.1,model())
    assert any(r['association_reason']=='AMBIGUOUS_ASSOCIATION' for r in results)
    assert all(r['motion_classification']=='UNKNOWN' for r in t.update([],ego,100.2,model()))


def odom(t,x,yaw=0.):
    return S(header=S(stamp=S(sec=int(t),nanosec=int((t-int(t))*1e9)),frame_id='map'),child_frame_id='base_link',
        pose=S(pose=S(position=S(x=x,y=0.),orientation=S(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2)))),
        twist=S(twist=S(linear=S(x=0.,y=0.),angular=S(z=0.))))


def test_pose_interpolation_requires_brackets_and_handles_yaw_wrap():
    pose,_,proof=aligned_pose([(odom(100,0,3.13),1.),(odom(100.08,8,-3.13),1.)],100.04)
    assert abs(pose[0]-4)<1e-5 and abs(abs(pose[2])-math.pi)<.001
    with pytest.raises(ValueError,match='BRACKET_MISSING'):aligned_pose([(odom(100,0),1.)],100.01)


def test_configured_field_of_view_and_range_exclude_unobserved_cells():
    e=dict(base_from_lidar=np.eye(4).tolist(),range_error_bound_m=.01,
        lidar_model=dict(horizontal_fov_deg=[-30,30],vertical_fov_deg=[-89,89],min_range_m=1,max_effective_range_m=10))
    cells=np.array([[4,0],[30,0],[4,10],[-5,0]])
    assert in_sensor_view(cells,e,dict(normal=[0,0,1],offset_m=1)).tolist()==[True,False,False,False]


def test_optional_cluster_range_and_actual_self_mask_preserve_legacy_defaults():
    from edgenode_perception.pedestrian_logic import clusters
    assert clusters([[50,0,1]],minimum=1)==[]
    assert clusters([[50,0,1]],minimum=1,max_range=60)
    assert clusters([[2.5,0,1]],minimum=1)==[]
    assert clusters([[2.5,0,1]],minimum=1,self_bounds=(-2.4,2.3,-.95,.95))
