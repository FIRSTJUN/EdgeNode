import numpy as np

from review_optical_candidates import project


def test_candidate_projection_rejects_behind_and_offscreen_points():
    intrinsic = np.array([[320., 0., 320.], [0., 320., 240.], [0., 0., 1.]])
    points = np.array([[0., 0., 10.], [0., 0., -10.], [20., 0., 1.], [0., 20., 1.]])
    uv, visible, depth, front = project(points, intrinsic, np.eye(3), 640, 480)
    np.testing.assert_allclose(uv[0], [320., 240.])
    assert visible.tolist() == [True, False, False, False]
    assert front.tolist() == [True, False, True, True]
    assert np.isnan(uv[1]).all()
