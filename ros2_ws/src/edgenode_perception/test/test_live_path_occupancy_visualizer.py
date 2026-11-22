"""Read-only renderer uses fresh source metadata, never creates safety evidence."""
import importlib.util
from pathlib import Path

spec=importlib.util.spec_from_file_location('live_occupancy_visualizer',
    Path(__file__).resolve().parents[4]/'tools/perception/live_path_occupancy_visualizer.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


def source():
    return dict(spatial_occupancy=dict(stamp_s=100., frame_id='base_link', tf_status='EXACT_STAMP',voxel_size_m=.35),
        spatial_occupied_voxels=[[8,0,1]], local_points_xyz=[[0.,0.,0.],[20.,0.,0.]],
        ego_map=[0.,0.,0.], ego_speed_kmh=0., spatial_context_aligned=True,
        inputs={k:dict(stamp_s=100.,receipt_monotonic_s=100.) for k in ('lidar','global','local')})


BODY=dict(front_m=2.9,rear_m=2.9,left_m=1.4,right_m=1.4)


def test_visualizer_retains_near_voxel_without_producing_clear_or_control_evidence():
    result, rendered=module.snapshot(source(),100.05,100.05,BODY)
    assert result['status']=='PATH_BLOCKED'
    assert result['intersecting_voxels']==[[8,0,1]]
    assert result['safety_producer'] is False
    assert result['clearance_qualified'] is False
    assert 'control_evidence' not in result
    assert rendered['driving_path_safety']==result


def test_stale_path_or_scan_clears_geometry_and_reports_unknown():
    for clock in ('stamp_s','receipt_monotonic_s'):
        s=source();s['inputs']['local'][clock]=99.
        result, rendered=module.snapshot(s,100.05,100.05,BODY)
        assert result['status']=='PATH_UNKNOWN'
        assert rendered=={}
    result, rendered=module.snapshot(source(),100.6,100.6,BODY)
    assert result['status']=='PATH_UNKNOWN'
    assert rendered=={}


def test_no_context_or_empty_returns_cannot_qualify_clear():
    for s in ({},source()):
        if s:s['spatial_occupied_voxels']=[]
        result,_=module.snapshot(s,100.05,100.05,BODY)
        assert result['status']=='PATH_UNKNOWN'
        assert result['clearance_qualified'] is False
