import numpy as np

from edgenode_recognition.obstacle_fusion import associate, is_ego_hood, project


def test_match_preserves_unmatched_objects_and_relative_position():
    groups = [
        np.array([[10., 0., .5], [10.1, .23, .8], [10.2, -.23, 1.], [10.1, 0., .8]]),
        np.array([[12., 4., .5], [12.1, 4.2, .8], [12.2, 3.8, 1.]]),
    ]
    detections = [
        dict(label='person', confidence=.85, box=[310, 237, 330, 260]),
        dict(label='truck', confidence=.9, box=[420, 280, 480, 360]),
    ]
    pixels = [project(group, [0., 0., 1.], 0., [320., 320., 320., 240.])
              for group in groups]
    matched, lidar_only, camera_only = associate(detections, groups, pixels)
    assert matched['agreement'] == 'matched'
    assert matched['label'] == 'person'
    assert matched['range_m'] == 10.
    np.testing.assert_allclose(matched['position_m'], [10.1, 0., .75])
    assert lidar_only['agreement'] == 'lidar_only'
    assert camera_only['agreement'] == 'camera_only'
    assert camera_only['range_m'] is None

    no_projection = associate(detections, groups, [])
    assert [row['agreement'] for row in no_projection] == [
        'lidar_only', 'lidar_only', 'camera_only', 'camera_only',
    ]


def test_morai_hood_box_does_not_mask_normal_external_objects():
    hood = dict(label='car', box=[2, 275, 638, 480])
    assert is_ego_hood(hood, (640, 480))
    assert not is_ego_hood(dict(hood, box=[280, 185, 392, 234]), (640, 480))
    assert not is_ego_hood(dict(hood, label='truck'), (640, 480))


def test_competing_lidar_clusters_leave_camera_distance_unknown():
    shape = np.array([[10., -.3, .5], [10., .3, .5], [10., -.3, 1.], [10., .3, 1.]])
    pixels = np.array([[310., 240.], [330., 240.], [310., 260.], [330., 260.]])
    detection = dict(label='car', confidence=.8, box=[306., 238., 334., 262.])
    rows = associate([detection], [shape, shape + [8., 0., 0.]], [pixels, pixels])
    assert [row['agreement'] for row in rows] == ['lidar_only', 'lidar_only', 'camera_only']
    assert rows[-1]['range_m'] is None
