#!/usr/bin/env python3
"""Saved-settings hypotheses and optional independent ground-control residuals.

Never creates an approved GroundBEV artifact or publishes CameraInfo/TF.
"""
import argparse
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np


def estimate(settings):
    cam=settings['cameraList'][0]; c=cam['cc']; w=c['cameraResWidth']; h=c['cameraResHeight']
    focal=c['focalLengthpixel']; fov=c['cameraFOV']; cx=c['principalPoint']['x']; cy=c['principalPoint']['y']
    radians=np.deg2rad(fov)
    rx,ry,rz=np.deg2rad([float(cam['rot'][x]) for x in ('roll','pitch','yaw')])
    r_x=np.array([[1,0,0],[0,np.cos(rx),-np.sin(rx)],[0,np.sin(rx),np.cos(rx)]])
    r_y=np.array([[np.cos(ry),0,np.sin(ry)],[0,1,0],[-np.sin(ry),0,np.cos(ry)]])
    r_z=np.array([[np.cos(rz),-np.sin(rz),0],[np.sin(rz),np.cos(rz),0],[0,0,1]])
    t=np.eye(4); t[:3,:3]=r_z@r_y@r_x@np.array([[0,0,1],[-1,0,0],[0,-1,0]])
    t[:3,3]=[float(cam['pos'][x]) for x in ('x','y','z')]
    hypotheses={}
    for name,f in [('stored_focal_square_pixels',focal),('horizontal_fov_square_pixels',w/(2*np.tan(radians/2))),('vertical_fov_square_pixels',h/(2*np.tan(radians/2)))]:
        hypotheses[name]=dict(K=[[f,0,cx],[0,f,cy],[0,0,1]],
            horizontal_fov_deg=float(np.rad2deg(2*np.arctan(w/(2*f)))),
            vertical_fov_deg=float(np.rad2deg(2*np.arctan(h/(2*f)))))
    return dict(verified=False,status='SETTINGS_ESTIMATE_ONLY',image_size=[w,h],hypotheses=hypotheses,
        saved_fov_axis='UNVERIFIED',saved_camera_fov_deg=fov,saved_lens_distortion=c['lensDistortion'],
        distortion_model='UNKNOWN',T_base_optical_candidate=t.tolist(),
        assumptions=['SQUARE_PIXELS','PINHOLE','BODY_RPY_RZ_RY_RX','OPTICAL_X_RIGHT_Y_DOWN_Z_FORWARD'],
        ground_height_m=None,validation_status='NO_INDEPENDENT_GROUND_CONTROLS',metric_output_approved=False)


def residuals(candidate,controls):
    if controls.get('independent_measurement') is not True or not controls.get('evidence_id'):
        raise ValueError('INDEPENDENT_MEASUREMENT_REQUIRED')
    xyz=np.asarray(controls['ground_control_base_m'],float); uv=np.asarray(controls['image_control_px'],float)
    origin=np.asarray(controls['plane_origin_base_m'],float); n=np.asarray(controls['plane_normal_base'],float)
    if xyz.ndim!=2 or xyz.shape[1]!=3 or len(xyz)<6 or uv.shape!=(len(xyz),2) or origin.shape!=(3,) or n.shape!=(3,):
        raise ValueError('INVALID_CONTROL_SHAPES')
    if not all(np.all(np.isfinite(a)) for a in (xyz,uv,origin,n)) or not np.isclose(np.linalg.norm(n),1):raise ValueError('INVALID_CONTROLS')
    if np.max(np.abs((xyz-origin)@n))>.005 or np.linalg.matrix_rank(xyz-xyz.mean(axis=0),tol=.01)<2:
        raise ValueError('DEGENERATE_OR_NONPLANAR_CONTROLS')
    if np.any(uv<0) or np.any(uv>=candidate['image_size']) or np.ptp(uv[:,0])<candidate['image_size'][0]*.15 or np.ptp(uv[:,1])<candidate['image_size'][1]*.05:
        raise ValueError('INSUFFICIENT_CONTROL_COVERAGE')
    t=np.asarray(candidate['T_base_optical_candidate']); camera=(xyz-t[:3,3])@t[:3,:3]
    if np.any(camera[:,2]<=0):raise ValueError('CONTROLS_BEHIND_CAMERA')
    results={}
    for name,hypothesis in candidate['hypotheses'].items():
        k=np.asarray(hypothesis['K'],float)
        # Zero distortion is an explicit additional hypothesis, not recovered D.
        projected=cv2.projectPoints(camera,np.zeros(3),np.zeros(3),k,np.zeros(5))[0].reshape(-1,2)
        rays=np.column_stack(((uv[:,0]-k[0,2])/k[0,0],(uv[:,1]-k[1,2])/k[1,1],np.ones(len(uv))))@t[:3,:3].T
        denom=rays@n
        if np.any(np.abs(denom)<1e-9):raise ValueError('CONTROL_RAY_PARALLEL_TO_PLANE')
        scale=((origin-t[:3,3])@n)/denom
        if np.any(scale<=0):raise ValueError('INVALID_CONTROL_RAY_DIRECTION')
        recovered=t[:3,3]+scale[:,None]*rays
        px=np.linalg.norm(projected-uv,axis=1); meters=np.linalg.norm(recovered-xyz,axis=1)
        results[name]=dict(reprojection_error_px=px.tolist(),ground_error_m=meters.tolist(),
            max_reprojection_px=float(px.max()),max_ground_error_m=float(meters.max()),
            additional_assumption='ZERO_OPENCV_DISTORTION_UNVERIFIED',evidence_id=controls['evidence_id'])
    return results


def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--settings',required=True); ap.add_argument('--controls'); ap.add_argument('--output',required=True); a=ap.parse_args()
    source=Path(a.settings).read_bytes(); result=estimate(json.loads(source))
    result['source_sha256']=hashlib.sha256(source).hexdigest()
    if a.controls:
        data=Path(a.controls).read_bytes(); result['independent_residuals']=residuals(result,json.loads(data))
        result['controls_sha256']=hashlib.sha256(data).hexdigest(); result['validation_status']='RESIDUALS_ONLY_REVIEW_REQUIRED'
    Path(a.output).write_text(json.dumps(result,indent=2,allow_nan=False))
    print(json.dumps(result,indent=2,allow_nan=False))


if __name__=='__main__':main()
