#!/usr/bin/env python3
"""Offline candidate projections. Candidate pixel support never qualifies calibration."""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


def matrix(message):
    data=message['transform']
    result=np.eye(4)
    result[:3,:3]=Rotation.from_quat([data['rotation'][k] for k in 'xyzw']).as_matrix()
    result[:3,3]=[data['translation'][k] for k in 'xyz']
    return result


def read_cloud(directory, pair):
    layout=pair['lidar_layout']
    dtype=np.dtype(dict(names=[f['name'] for f in layout['fields']],
        formats=[('>' if layout['is_bigendian'] else '<')+'f4' for f in layout['fields']],
        offsets=[f['offset'] for f in layout['fields']],itemsize=layout['point_step']))
    assert all(f['datatype']==7 and f['count']==1 for f in layout['fields'])
    raw=np.load(directory/(str(pair['lidar_stamp_ns'])+'.npz'),allow_pickle=False)['data']
    if hashlib.sha256(raw.tobytes()).hexdigest()!=layout['sha256']:
        raise ValueError('RAW_HASH_MISMATCH')
    values=np.ndarray((layout['height'],layout['width']),dtype=dtype,buffer=raw,
                      strides=(layout['row_step'],layout['point_step'])).reshape(-1)
    return np.column_stack([values[k] for k in 'xyz'])


def project(points, intrinsic, optical, width, height):
    camera=points@optical.T
    front=np.isfinite(camera).all(axis=1)&(camera[:,2]>.1)
    pixels=np.full((len(points),2),np.nan)
    projected=camera[front]@intrinsic.T
    pixels[front]=projected[:,:2]/projected[:,2,None]
    visible=front & (pixels[:,0]>=0)&(pixels[:,0]<width)&(pixels[:,1]>=0)&(pixels[:,1]<height)
    return pixels, visible, camera[:,2], front


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--capture',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--labels',type=Path)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    manifest=json.loads((args.capture/'manifest.json').read_text())
    candidates=dict(
        body_forward_to_optical=np.array([[0.,-1,0],[0,0,-1],[1,0,0]]),
        inverse_axis_rotation=np.array([[0.,0,1],[-1,0,0],[0,-1,0]]),
        body_axes_as_optical=np.eye(3))
    intrinsic=np.array([[320.,0,320],[0,320,240],[0,0,1]])
    cells=np.array([[8,0,1],[8,-1,1],[8,-2,1],[8,1,1],[128,2,1],[126,2,1]])
    records=[]
    labels=json.loads(args.labels.read_text()) if args.labels else []
    views=[]
    for number,pair in enumerate(p for p in manifest['pairs'] if p['paired']):
        raw=read_cloud(args.capture,pair)
        base_from_lidar=matrix(pair['tf']['base_link__lidar'])
        camera_from_base=np.linalg.inv(matrix(pair['tf']['base_link__Camera-1']))
        base=raw@base_from_lidar[:3,:3].T+base_from_lidar[:3,3]
        camera=base@camera_from_base[:3,:3].T+camera_from_base[:3,3]
        bins=np.floor(base/.35)
        image=cv2.imread(str(args.capture/(str(pair['lidar_stamp_ns'])+'.jpg')))
        h,w=image.shape[:2]
        detail=dict(lidar_stamp_ns=pair['lidar_stamp_ns'],image_stamp_ns=pair['inputs']['image']['stamp_ns'],
            skew_ms=pair['inputs']['image']['skew_ns']/1e6,
            pose_compensation='FROZEN_BASE_HYPOTHESIS_IMAGE_TIME_MAP_POSE_NOT_RECORDED',
            candidates={})
        rendered=[]
        for name, optical in candidates.items():
            uv, visible, depth, front=project(camera,intrinsic,optical,w,h)
            selected=[]
            for cell in cells:
                mask=np.all(bins==cell,axis=1)
                p=uv[mask]
                finite=p[np.isfinite(p).all(axis=1)]
                selected.append(dict(cell=cell.tolist(),raw_points=int(mask.sum()),
                    in_image=int((mask&visible).sum()),pixels_min=finite.min(axis=0).tolist() if len(finite) else None,
                    pixels_max=finite.max(axis=0).tolist() if len(finite) else None))
            residuals=[]
            for label in labels:
                if label.get('independently_verified') is not True or label.get('lidar_stamp_ns')!=pair['lidar_stamp_ns']:
                    continue
                point=np.asarray(label['point_lidar_m'],dtype=float).reshape(1,3)
                value=point@base_from_lidar[:3,:3].T+base_from_lidar[:3,3]
                value=value@camera_from_base[:3,:3].T+camera_from_base[:3,3]
                predicted,valid,_,_=project(value,intrinsic,optical,w,h)
                if valid[0]:residuals.append(float(np.linalg.norm(predicted[0]-label['pixel_uv'])))
            detail['candidates'][name]=dict(front_points=int(front.sum()),in_image=int(visible.sum()),
                independent_reference_count=len(residuals),
                reprojection_rmse_px=float(np.sqrt(np.mean(np.square(residuals)))) if residuals else None,
                risk_voxels=selected,calibration_verified=False)
            canvas=image.copy()
            for index in np.flatnonzero(visible):
                u,v=np.rint(uv[index]).astype(int)
                color=(int(min(255,depth[index]*6)),int(max(0,255-depth[index]*5)),255)
                cv2.circle(canvas,(u,v),1,color,-1)
            for cell in cells:
                for index in np.flatnonzero(np.all(bins==cell,axis=1)&visible):
                    u,v=np.rint(uv[index]).astype(int)
                    cv2.circle(canvas,(u,v),4,(0,255,255),1)
                    cv2.putText(canvas,str(cell.tolist()),(u+4,v-4),cv2.FONT_HERSHEY_SIMPLEX,.3,(0,255,255),1)
            cv2.rectangle(canvas,(0,0),(w,58),(0,0,0),-1)
            cv2.putText(canvas,'UNVERIFIED CALIBRATION CANDIDATE',(5,16),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,0,255),1)
            cv2.putText(canvas,name,(5,34),cv2.FONT_HERSHEY_SIMPLEX,.4,(255,255,255),1)
            cv2.putText(canvas,f"scan {pair['lidar_stamp_ns']} | delta {detail['skew_ms']:.1f}ms",(5,51),cv2.FONT_HERSHEY_SIMPLEX,.35,(255,255,255),1)
            cv2.imwrite(str(args.output/f'{number:02d}_{name}.jpg'),canvas)
            rendered.append(canvas)
        if number in (0,8,17):views.append(np.hstack(rendered))
        records.append(detail)
    cv2.imwrite(str(args.output/'candidate_comparison.jpg'),np.vstack(views))
    report=dict(intrinsic_candidate=intrinsic.tolist(),distortion_candidate=[0,0,0],
        optical_candidates={k:v.tolist() for k,v in candidates.items()},
        calibration_verified=False,independent_ground_control_points=labels,
        measurement_status='UNKNOWN_NO_INDEPENDENT_3D_PIXEL_LABELS' if not labels else 'REVIEW_LABEL_QUALIFICATION',
        execution_status='EXECUTION_NOT_AUTHORIZED',records=records)
    (args.output/'projection_report.json').write_text(json.dumps(report,indent=2))


if __name__=='__main__':
    main()
