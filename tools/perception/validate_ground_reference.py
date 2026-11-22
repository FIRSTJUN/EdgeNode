#!/usr/bin/env python3
"""Evaluate independently reviewed controls using the existing gated GroundBEV.

No calibration promotion, lane-width truth generation, or local-path generation.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from edgenode_perception.lane_bev import GroundBEV


def evaluate(controls,bundle,projector):
    result=dict(status='UNKNOWN',calibration_approval_changed=False,missing=[],
        reprojection_error_px=None,ground_error_m=None,by_distance=None,
        optical_alignment_status='UNKNOWN_NO_INDEPENDENT_OPTICAL_AXIS_WITNESS',
        lane_width_error_m=None,lane_width_error_reason='NO_INDEPENDENT_SAME_SECTION_LANE_EDGE_MEASUREMENTS',
        operational_valid_distance_m=None,total_transform_uncertainty_m=None,
        local_path_offset_m=None,actuation_enabled=False)
    if controls.get('eligible_for_calibration_validation') is not True:
        result['missing'].append('INDEPENDENT_REVIEWED_MAP_IMAGE_CONTROLS')
    if controls.get('reference_image_sha256')!=bundle['reference_image_sha256'] or controls.get('reference_stamp_ns')!=bundle['reference_stamp_ns']:
        result['missing'].append('MATCHING_REFERENCE_IMAGE_AND_TIME')
    state=projector.status(bundle['image_size'],bundle['image_frame'])
    result['calibration_state']=state['status'];result['calibration_reason']=state['reason']
    if state['status']!='VALID':result['missing'].append('VERIFIED_CAMERA_CALIBRATION')
    if result['missing']:return result
    witness=bundle.get('T_base_optical_at_image')
    if bundle.get('optical_transform_verified') is True and witness is not None:
        witness=np.asarray(witness,float)
        if witness.shape!=(4,4) or not np.all(np.isfinite(witness)) or not np.allclose(witness,projector.T,atol=1e-5,rtol=0):
            result['missing'].append('OPTICAL_POSE_MISMATCH_AT_REFERENCE_TIME');return result
        result['optical_alignment_status']='MATCHES_VERIFIED_IMAGE_TIME_OPTICAL_TF'
    xyz=np.asarray(controls['ground_control_base_m'],float);uv=np.asarray(controls['image_control_px'],float)
    if xyz.ndim!=2 or xyz.shape[1]!=3 or len(xyz)<6 or uv.shape!=(len(xyz),2) or not all(np.all(np.isfinite(x)) for x in (xyz,uv)):
        raise ValueError('INVALID_MEASURED_CONTROL_ARRAYS')
    projected,a=projector.ground_to_image(xyz,bundle['image_size'],bundle['image_frame'])
    restored,b=projector.image_to_ground(uv,bundle['image_size'],bundle['image_frame'])
    if not np.all(a&b):
        result['missing'].append('CONTROLS_OUTSIDE_VERIFIED_PROJECTION_DOMAIN');return result
    px=np.linalg.norm(projected-uv,axis=1);error=np.linalg.norm(restored-xyz,axis=1)
    distance=np.linalg.norm(xyz[:,:2],axis=1)
    groups=[]
    for name,index in zip(('near_half','far_half'),np.array_split(np.argsort(distance),2)):
        groups.append(dict(group=name,control_indices=index.tolist(),max_error_m=float(error[index].max()),
            rms_error_m=float(np.sqrt(np.mean(error[index]**2)))))
    result.update(status='MEASURED_CONTROL_RESIDUALS_REQUIRING_REVIEW',calibration_scope=projector.calibration['scope'],
        reprojection_error_px=px.tolist(),ground_error_m=error.tolist(),restored_control_base_m=restored.tolist(),
        measured_reference_ranges_m=distance.tolist(),max_reprojection_px=float(px.max()),max_ground_error_m=float(error.max()),
        by_distance=groups,reference_range_extent_m=[float(distance.min()),float(distance.max())])
    return result


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--controls',required=True);ap.add_argument('--bundle',required=True)
    ap.add_argument('--calibration');ap.add_argument('--output',required=True);a=ap.parse_args()
    result=evaluate(json.loads(Path(a.controls).read_text()),json.loads(Path(a.bundle).read_text()),GroundBEV(a.calibration))
    with Path(a.output).open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
