from edgenode_perception.driving_path_markers import markers
from visualization_msgs.msg import Marker


def test_pending_removes_previous_markers_instead_of_reusing_clear_image():
    result = markers({'reason': ['PROCESSING_PENDING']})
    assert len(result.markers) == 1
    assert result.markers[0].action == Marker.DELETEALL


def test_rviz_uses_original_scan_frame_stamp_and_bounded_lifetime():
    result = markers(dict(driving_path_safety=dict(status='PATH_BLOCKED', stamp_s=100.125,
        intersecting_voxels=[[8, 0, 1]], footprints_base_m=[[[0., 1.], [2., 1.], [2., -1.], [0., -1.]]]),
        local_points_xyz=[[0., 0., 0.], [20., 0., 0.]], ego_map=[0., 0., 0.],
        spatial_occupancy=dict(voxel_size_m=.35), spatial_occupied_voxels=[[8, 0, 1]]))
    for marker in result.markers[1:]:
        assert marker.header.frame_id == 'base_link'
        assert marker.header.stamp.sec == 100
        assert marker.header.stamp.nanosec == 125000000
        assert marker.lifetime.nanosec == 500000000
    text = result.markers[-1].text
    assert 'PATH_BLOCKED' in text
    assert 'EXECUTION_NOT_AUTHORIZED' in text
