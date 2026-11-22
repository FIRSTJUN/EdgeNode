import copy
import json
from pathlib import Path
import pytest
from audit_lane_calibration_inputs import compare
from test_estimate_morai_camera import settings


def candidate():
    return json.loads((Path(__file__).resolve().parents[2]/'ros2_ws/src/edgenode_perception/config/lane_maneuver_camera.example.json').read_text())


def test_matching_saved_settings_are_never_promoted():
    c=candidate();r=compare(settings(),c,dict(camera_messages=2,camera_samples=[dict(shape=[480,640,3])]))
    assert all(r['checks'][x] for x in ('saved_resolution_matches_candidate','saved_focal_matches_candidate','saved_principal_matches_candidate'))
    assert not r['calibration_verified'] and not r['metric_output_approved']
    assert r['ground_control_error_m'] is None and r['independent_control_count']==0
    assert c==candidate()


def test_mismatch_does_not_silently_replace_existing_intrinsics():
    c=candidate();s=settings();s['cameraList'][0]['cc']['focalLengthpixel']=240
    r=compare(s,c,{})
    assert not r['checks']['saved_focal_matches_candidate']
    assert r['candidate_intrinsic']==c['intrinsic']
    assert r['checks']['actual_image_resolution_matches'] is None


def test_invalid_existing_axis_candidate_is_rejected():
    c=copy.deepcopy(candidate());c['optical_from_camera']=[[0,0,0]]*3
    with pytest.raises(ValueError,match='AXIS'):compare(settings(),c,{})
