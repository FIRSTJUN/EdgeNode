import copy,importlib.util
from pathlib import Path
import numpy as np
import pytest
from edgenode_perception.lane_occupancy import simple_observed_cells
spec=importlib.util.spec_from_file_location('cell_audit',Path(__file__).with_name('audit_lidar_occlusion.py'))
a=importlib.util.module_from_spec(spec);spec.loader.exec_module(a)


def ground_cell(x,y,n=4):return np.array([[x+.03*i+.05,y+.05,0.] for i in range(n)])

def test_empty_road_keeps_measured_support_but_has_no_clearance_certificate():
    g=ground_cell(8.,0.)
    trace=simple_observed_cells(g,[],return_audit=True)
    assert trace['observed_cells']==[[16,0]]
    assert trace['observed_cells']==simple_observed_cells(g,[])
    assert trace['scope']=='MODEL_SUPPORT_TRACE_NOT_FREE_SPACE_CERTIFICATION'


@pytest.mark.parametrize('center,expected',[([3.05,0.,.65],[]),([5.,10.,.65],[[16,0]])])
def test_central_and_offpath_objects_are_distinguished(center,expected):
    obj=dict(center=center,size=[.15,1.24,.06],radius=.625)
    g=ground_cell(8.,0.);trace=simple_observed_cells(g,[obj],return_audit=True)
    assert trace['observed_cells']==expected
    assert trace['observed_cells']==simple_observed_cells(g,[obj])
    assert trace['obstacle_wedges'][0]['physical_occlusion_verified'] is False
    assert trace['shadow_model']=='2D_INFLATED_DISK_WITHOUT_HEIGHT_TEST'


def test_sparse_far_returns_do_not_fill_unobserved_cells():
    g=np.r_[ground_cell(8.,0.,4),ground_cell(30.,0.,3)]
    trace=simple_observed_cells(g,[],return_audit=True)
    assert trace['support_cells']==[[16,0]]
    assert trace['observed_cells']==[[16,0]]


def test_qualified_model_boundaries_are_recorded_without_calling_gaps_clear():
    model=dict(base_from_lidar=np.eye(4).tolist(),range_error_bound_m=.01,
        lidar_model=dict(min_range_m=3.,max_effective_range_m=20.,horizontal_fov_deg=[-20,20],vertical_fov_deg=[-89,89]))
    model['base_from_lidar'][2][3]=1.
    ground=np.r_[ground_cell(1.,0.),ground_cell(10.,0.),ground_cell(30.,0.),ground_cell(10.,10.)]
    trace=simple_observed_cells(ground,[],model,dict(normal=[0.,0.,1.],offset_m=0.),return_audit=True)
    assert trace['sensor_view_applied']
    assert trace['observed_cells']==[[20,0]]
    assert set(map(tuple,trace['fov_rejected_cells']))=={(2,0),(60,0),(20,20)}


def test_height_separates_observed_box_ray_candidate_from_planar_shadow():
    origin=[0.,0.,1.5];end=[[15.,0.,0.]]
    assert not a.segment_box_hits(origin,end,[2.9,-.5,.5],[3.1,.5,.7])[0]
    assert a.segment_box_hits(origin,end,[2.9,-.5,1.15],[3.1,.5,1.25])[0]
    assert not a.segment_box_hits(origin,[[15.,5.,0.]],[2.9,-.1,1.15],[3.1,.1,1.25])[0]


@pytest.mark.parametrize('failure',['tf','expired'])
def test_per_cell_time_or_tf_failures_do_not_become_physical_occlusion(failure):
    g=ground_cell(8.,0.);packet=dict(matrix_base_from_lidar=np.eye(4).tolist(),ground_plane=dict(normal=[0.,0.,1.],offset_m=0.),
        objects_base=[],stamp_s=100.,tf_status='EXACT_STAMP',simple_observed_cells_base=simple_observed_cells(g,[]))
    source=dict(ego_map=[0.,0.,0.],local_points_xyz=[[0.,0.,0.],[20.,0.,0.]],spatial_occupied_voxels=[],spatial_context_aligned=True,
        tf=[dict(requested_stamp_s=100.)]*2,inputs={k:dict(stamp_s=100.,receipt_monotonic_s=100.) for k in ('lidar','global','local')})
    capture=dict(source=source,packet=packet,captured_ros_s=100.05,captured_monotonic_s=100.05,raw_metadata=dict(raw_sha256='test'))
    if failure=='tf':source['tf']=[]
    if failure=='expired':capture['captured_ros_s']=capture['captured_monotonic_s']=100.6
    before=copy.deepcopy(capture)
    result=a.audit(capture,g,dict(front_m=2.9,rear_m=2.9,left_m=1.4,right_m=1.4))
    assert set(result['reason_counts'])=={'TF_INVALID' if failure=='tf' else 'SOURCE_TIME_INVALID'}
    assert not result['clearance_qualified']
    assert capture==before


def test_visualizer_preserves_every_xyz_return_and_marks_history_not_safety():
    import publish_lidar_observation_audit as view
    c=dict(packet=dict(stamp_s=100.,matrix_base_from_lidar=np.eye(4).tolist()),
        raw_metadata=dict(raw_sha256='hash'),source=dict(spatial_occupancy=dict(voxel_size_m=.35)))
    raw=np.array([[0.,0.,0.],[3.,0.,.65]])
    result=dict(source_stamp_s=100.,raw_sha256='hash',cells=[dict(primary_reason='MODEL_SHADOW_CANDIDATE',center_base_xy_m=[8.25,.25])],
        original_occupied_voxels=[[8,0,1]],footprints_base=[],path_base_xy=[[0.,0.],[20.,0.]],
        required_cell_count=1,support_required_count=1,retained_required_count=0)
    cloud,markers=view.build(c,raw,result)
    assert cloud.header.frame_id=='base_link'
    assert cloud.header.stamp.sec==100
    assert cloud.width==2
    assert np.array_equal(np.frombuffer(cloud.data,dtype='<f4').reshape(-1,3),raw.astype('<f4'))
    text=markers.markers[-1].text
    assert 'NOT LIVE SAFETY' in text
    assert 'PATH_UNKNOWN' in text
    assert len(next(m for m in markers.markers if m.ns=='near_four_UNKNOWN_identity_retained').points)==1
    assert view.TOPIC.startswith('/diagnostics/')
