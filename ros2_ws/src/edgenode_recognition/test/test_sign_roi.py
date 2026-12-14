from edgenode_recognition.sign_roi import camera_box


def test_native_roi_maps_to_legacy_full_field():
    assert camera_box([0, 0, 640, 480]) == [160, 36, 480, 276]
    assert camera_box([50, 80, 100, 200]) == [185, 76, 210, 136]


def test_crop_clipping_rejects_zero_area():
    assert camera_box([-10, -8, 6, 600]) == [160, 36, 163, 276]
    assert camera_box([640, 0, 650, 100]) is None
