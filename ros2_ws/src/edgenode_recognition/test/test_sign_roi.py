from edgenode_recognition.sign_roi import full_frame_box


def test_native_crop_box_maps_to_source_pixels_without_camera_id_rewrite():
    assert full_frame_box([0, 0, 640, 480]) == [320, 72, 960, 552]
    assert full_frame_box([-20, -20, 20, 20]) == [320.0, 72.0, 340, 92]


def test_empty_clipped_box_is_rejected():
    assert full_frame_box([-20, -20, -1, -1]) is None
