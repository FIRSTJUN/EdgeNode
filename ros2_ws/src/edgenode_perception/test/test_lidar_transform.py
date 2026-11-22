import math
from unittest.mock import Mock
import numpy as np
import pytest
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Header
from sensor_msgs_py import point_cloud2
from edgenode_perception.lidar_transform import canonical_frame, transform_matrix, validate_cloud, rigid_points


def transform():
    t = TransformStamped()
    t.header.frame_id = '/base_link'
    t.child_frame_id = '/lidar'
    t.transform.translation.x = 1.19
    t.transform.translation.z = 1.11
    t.transform.rotation.w = 1.
    return t


def test_mount_transform_from_tf_not_from_configuration():
    matrix = transform_matrix(transform(), 'base_link', 'lidar')
    source, base = rigid_points([[0., 0., 0.], [5., 2., -1.11]], matrix)
    np.testing.assert_allclose(base, [[1.19, 0., 1.11], [6.19, 2., 0.]])
    np.testing.assert_allclose((base-matrix[:3, 3]) @ matrix[:3, :3], source)


def test_rotation_and_inverse():
    t = transform()
    t.transform.rotation.z = math.sin(math.pi/4)
    t.transform.rotation.w = math.cos(math.pi/4)
    matrix = transform_matrix(t, 'base_link', 'lidar')
    _, result = rigid_points([[1., 0., 0.]], matrix)
    np.testing.assert_allclose(result, [[1.19, 1., 1.11]], atol=1e-10)


@pytest.mark.parametrize('name', ['', '/', 'bad frame', 'base//link', 'base/'])
def test_invalid_frames(name):
    with pytest.raises(ValueError):
        canonical_frame(name)


def test_leading_slash_only_is_canonicalized():
    assert canonical_frame('/lidar') == 'lidar'
    assert canonical_frame('base_link') == 'base_link'


def test_wrong_frame_or_quaternion_rejected():
    t = transform()
    with pytest.raises(ValueError, match='TF_FRAME_MISMATCH'):
        transform_matrix(t, 'map', 'lidar')
    t.transform.rotation.w = 0.
    with pytest.raises(ValueError, match='INVALID_TF_GEOMETRY'):
        transform_matrix(t, 'base_link', 'lidar')


def test_nonfinite_points_filtered_but_all_bad_rejected():
    _, base = rigid_points([[1., 2., 3.], [math.nan, 0., 0.]], np.eye(4))
    assert base.shape == (1, 3)
    with pytest.raises(ValueError):
        rigid_points([[math.nan, 0., 0.]], np.eye(4))


def test_malformed_pointcloud_layout_and_fields():
    cloud = point_cloud2.create_cloud_xyz32(Header(), [[1., 2., 3.]])
    validate_cloud(cloud)
    cloud.row_step += 1
    with pytest.raises(ValueError, match='INVALID_CLOUD_LAYOUT'):
        validate_cloud(cloud)
    cloud.row_step -= 1
    cloud.fields[1].name = 'x'
    with pytest.raises(ValueError, match='DUPLICATE_POINT_FIELD'):
        validate_cloud(cloud)
