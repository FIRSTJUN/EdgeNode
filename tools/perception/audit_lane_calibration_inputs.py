#!/usr/bin/env python3
"""Compare current sensor evidence to the EXISTING candidate; never creates K/D."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np


def compare(settings,candidate,evidence):
    cam=settings['cameraList'][0]; saved=cam['cc']; k=np.asarray(candidate['intrinsic'],float)
    tf=evidence.get('tf',{}).get('Camera-1',{})
    checks=dict(saved_resolution_matches_candidate=[saved['cameraResWidth'],saved['cameraResHeight']]==[candidate['image_width'],candidate['image_height']],
        saved_focal_matches_candidate=bool(np.allclose([k[0,0],k[1,1]],saved['focalLengthpixel'],atol=1e-9,rtol=0)),
        saved_principal_matches_candidate=bool(np.allclose([k[0,2],k[1,2]],[saved['principalPoint']['x'],saved['principalPoint']['y']],atol=1e-9,rtol=0)),
        actual_image_resolution_matches=all(x.get('shape')==[candidate['image_height'],candidate['image_width'],3] for x in evidence.get('camera_samples',[])) if evidence.get('camera_messages') else None)
    if 'translation_m' in tf:
        x,y,z,w=tf['quaternion_xyzw']
        t=np.eye(4);t[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
            [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
            [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
        t[:3,3]=tf['translation_m']
        checks['observed_body_tf_matches_existing_candidate']=bool(np.allclose(t,candidate['base_from_camera'],atol=1e-6,rtol=0))
    else:checks['observed_body_tf_matches_existing_candidate']=None
    optical=np.asarray(candidate['optical_from_camera'],float)
    if optical.shape!=(3,3) or not np.allclose(optical.T@optical,np.eye(3)) or not np.isclose(np.linalg.det(optical),1):
        raise ValueError('INVALID_EXISTING_AXIS_CANDIDATE')
    # Re-express the existing template's two transforms; not a new assumption.
    camera_from_optical=np.eye(4);camera_from_optical[:3,:3]=optical.T
    composed=np.asarray(candidate['base_from_camera'])@camera_from_optical
    return dict(calibration_verified=False,metric_output_approved=False,checks=checks,
        saved_camera_fov_deg=saved['cameraFOV'],active_renderer_fov_axis='UNKNOWN',
        candidate_intrinsic=candidate['intrinsic'],candidate_verified=candidate.get('verified'),
        distortion_model='UNKNOWN',saved_distortion=saved['lensDistortion'],
        existing_axis_candidate_optical_from_body=candidate['optical_from_camera'],
        composed_existing_candidate_T_base_optical=composed.tolist(),
        axis_mapping='optical(right,down,forward)=(-body_y,-body_z,body_x); candidate only',
        independent_control_count=0,ground_control_error_m=None,reprojection_error_px=None,
        missing=['ACTIVE_RENDERER_INTRINSIC_AND_DISTORTION_VERIFICATION','VERIFIED_OPTICAL_TRANSFORM',
            'INDEPENDENT_GROUND_PLANE_AND_CAMERA_HEIGHT','IDENTIFIED_IMAGE_TO_GROUND_CONTROL_CORRESPONDENCES'],
        local_path_available=evidence.get('path_messages',0)>0,
        map_base_queries_available=evidence.get('map_base_tf_at_image_available',0),
        full_offset_error_m=None)


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--settings',required=True);ap.add_argument('--candidate',required=True)
    ap.add_argument('--evidence',required=True);ap.add_argument('--output',required=True);a=ap.parse_args()
    data={name:Path(getattr(a,name)).read_bytes() for name in ('settings','candidate','evidence')}
    result=compare(*(json.loads(data[name]) for name in ('settings','candidate','evidence')))
    result['source_sha256']={name:hashlib.sha256(value).hexdigest() for name,value in data.items()}
    Path(a.output).write_text(json.dumps(result,indent=2,allow_nan=False));print(json.dumps(result,indent=2))


if __name__=='__main__':main()
