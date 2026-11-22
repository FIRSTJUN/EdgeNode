#!/usr/bin/env python3
"""Human review sheet: source survey vertices beside the ORIGINAL camera image.

Existing planning XY offsets position the viewport only. No camera projection,
automatic correspondence, or approved MORAI coordinate conversion is performed.
"""
import argparse
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--catalogue',required=True);ap.add_argument('--bundle',required=True)
    ap.add_argument('--output',required=True);ap.add_argument('--radius',type=float,default=60.);a=ap.parse_args()
    if not np.isfinite(a.radius) or not 1<=a.radius<=500:raise ValueError('INVALID_REVIEW_VIEWPORT')
    out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
    cat=json.loads(Path(a.catalogue).read_text());bundle=json.loads(Path(a.bundle).read_text())
    source=Path(a.bundle).parent/bundle['reference_image'];data=source.read_bytes()
    if hashlib.sha256(data).hexdigest()!=bundle['reference_image_sha256']:raise ValueError('REFERENCE_IMAGE_HASH_MISMATCH')
    image=cv2.imdecode(np.frombuffer(data,np.uint8),1)
    origin=np.asarray(cat['existing_planning_origin'][:2]);pose=np.asarray(bundle['T_map_base_at_image'])
    center=origin+pose[:2,3];size=800;scale=(size-100)/(2*a.radius)
    def pixel(point):
        q=np.asarray(point)[:2]-center
        return tuple(np.rint([size/2+q[0]*scale,size/2-q[1]*scale]).astype(int))
    panel=np.full((size,size,3),25,np.uint8);near=[]
    for feature in cat['features']:
        best=None
        for pi,part in enumerate(feature['parts']):
            points=np.asarray(part);dist=np.linalg.norm(points[:,:2]-center,axis=1);vi=int(np.argmin(dist))
            if best is None or dist[vi]<best[0]:best=(float(dist[vi]),pi,vi,points[vi].tolist())
            if np.min(dist)<=a.radius:
                color=(150,150,150) if feature['layer']=='B2_SURFACELINEMARK' else (0,190,230)
                cv2.polylines(panel,[np.array([pixel(p) for p in points],np.int32)],False,color,1)
        if best is not None and best[0]<=a.radius:
            distance,pi,vi,point=best
            near.append(dict(landmark_id=f"{feature['layer']}/{feature['source_id']}/{pi}/{vi}",
                source_utm52n_m=point,source_attributes=feature['attributes'],
                viewport_distance_under_unverified_offset_m=distance,
                physical_meaning=None,image_px=None,pixel_uncertainty_px=None,source_point_uncertainty_m=None,
                verified_correspondence=False))
    near.sort(key=lambda p:p['viewport_distance_under_unverified_offset_m'])
    for i,point in enumerate(near[:25]):
        uv=pixel(point['source_utm52n_m']);cv2.circle(panel,uv,3,(180,0,255),-1)
        cv2.putText(panel,str(i),uv,cv2.FONT_HERSHEY_SIMPLEX,.4,(230,150,255),1)
        point['review_sheet_label']=i
    cv2.rectangle(panel,(0,0),(size-1,70),(0,0,0),-1)
    for i,text in enumerate(('SOURCE MAP VERTICES - NOT MORAI GROUND TRUTH',
        'Viewport: existing planning XY offset (UNVERIFIED)',
        'Numbers identify source vertices only; no pixel matches')):
        cv2.putText(panel,text,(8,20+20*i),cv2.FONT_HERSHEY_SIMPLEX,.43,(0,170,255),1)
    left_width=max(640,image.shape[1]);canvas=np.zeros((max(size,80+image.shape[0]),left_width+size,3),np.uint8)
    canvas[80:80+image.shape[0],:image.shape[1]]=image
    cv2.putText(canvas,'ORIGINAL RECORDED IMAGE - no inferred landmarks',(6,28),cv2.FONT_HERSHEY_SIMPLEX,.45,(255,255,255),1)
    cv2.putText(canvas,'Enter physical meaning and uncertainty manually',(6,58),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,170,255),1)
    canvas[:size,left_width:]=panel;cv2.imwrite(str(out/'review_sheet.jpg'),canvas)
    (out/'candidates.json').write_text(json.dumps(dict(reference_image_sha256=bundle['reference_image_sha256'],
        reference_stamp_ns=bundle['reference_stamp_ns'],status='MANUAL_IDENTITY_AND_MAP_REGISTRATION_REQUIRED',
        viewport_radius_m=a.radius,candidates=near),indent=2,ensure_ascii=False))
    print(json.dumps(dict(nearby_source_features=len(near),automatic_pixel_correspondences=0,calibration_verified=False)))


if __name__=='__main__':main()
