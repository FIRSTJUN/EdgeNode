import numpy as np
import pytest
from estimate_morai_camera import estimate,residuals


def settings():
    return dict(cameraList=[dict(pos=dict(x='0',y='0',z='1.5'),rot=dict(roll='0',pitch='0',yaw='0'),
        cc=dict(cameraResWidth=640,cameraResHeight=480,focalLengthpixel=320,cameraFOV=90,
            principalPoint=dict(x=320,y=240),lensDistortion=[0,0,0]))])


def test_settings_are_estimates_never_approved():
    c=estimate(settings()); h=c['hypotheses']['horizontal_fov_square_pixels']
    assert np.isclose(h['K'][0][0],320)
    assert np.isclose(h['vertical_fov_deg'],73.73979529168804)
    assert c['verified'] is False and c['metric_output_approved'] is False
    assert c['distortion_model']=='UNKNOWN' and c['ground_height_m'] is None


def test_independent_control_residuals_do_not_promote_candidate():
    c=estimate(settings())
    xyz=np.array([[x,y,0.] for x in (3.,6.,10.) for y in (-1.,1.)])
    uv=np.column_stack((320-320*xyz[:,1]/xyz[:,0],240+320*1.5/xyz[:,0]))
    controls=dict(independent_measurement=True,evidence_id='SYNTHETIC_ONLY',ground_control_base_m=xyz.tolist(),
        image_control_px=uv.tolist(),plane_origin_base_m=[0,0,0],plane_normal_base=[0,0,1])
    r=residuals(c,controls)['stored_focal_square_pixels']
    assert r['max_reprojection_px']<1e-10 and r['max_ground_error_m']<1e-10
    assert c['verified'] is False
    controls['independent_measurement']=False
    with pytest.raises(ValueError,match='INDEPENDENT'):residuals(c,controls)
